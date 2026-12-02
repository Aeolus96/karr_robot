#!/usr/bin/env python3
"""Course manager (sim only): spawn a course (scenario) on the site terrain, keep it in sync with its YAML file, move
pedestrians, reset on request.

    ros2 run karr_gazebo course_manager.py --ros-args -p course:=igvc2026_full -p world:=igvc_ou

Parameters
  course   name in karr_gazebo/courses or courses/local (without .yaml), or a full path. Settable at run time:
           ros2 param set /course_manager course func_stop_sign   (or: course_tool.py load func_stop_sign)
  world    Gazebo world name (the <world name="...">)
  robot    Gazebo model name of the robot (for pedestrian triggers)
  seed     random placement seed (-1: the course file's `seed`, or a new one each start if it has none)
Live editing: the course file is watched (1 s). Save it and only the objects that changed are moved, added or removed
(tracks too). Edit it by hand or with course_tool.py (add / move / remove / save poses dragged in the Gazebo GUI).
Services
  /course/reset    (std_srvs/Trigger)  remove and respawn every object at the same spots, restart pedestrians
  /course/shuffle  (std_srvs/Trigger)  new random spots for objects with `zone` / `choices`, then respawn
  /course/start    (std_srvs/Trigger)  start every object whose trigger is {manual: true}
Moving objects (`motion`, e.g. a pedestrian stepping into the lane when the robot gets close) hold still until their
trigger fires, so they can be dragged in the GUI while setting up. /course/trigger (std_msgs/String, an object name or
`all`) fires manual triggers one by one: course_tool.py go NAME.

Talks to Gazebo directly through gz-transport (no bridge config needed). Course file format: courses/README.md.
Shipped courses (karr_gazebo/courses) are copied to courses/local/<name>.yaml (git-ignored) on load and the copy is
the one watched and edited, so tracked files never change. The active course path is written to ~/.ros/karr_courses/active.yaml.
"""
import math
import os
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

MODELS = {'ramp': 'igvc_ramp', 'barrel': 'igvc_barrel', 'tire': 'igvc_tire', 'pothole': 'igvc_pothole', 'stop_sign': 'igvc_stop_sign',
          'fake_sign_text': 'igvc_fake_sign_text', 'fake_sign_blue': 'igvc_fake_sign_blue',
          'mannequin': 'igvc_mannequin'}
RATE = 30.0


class Terrain:
    """Ground height lookup from the site's terrain_height.npz (written by tools/build_site.py)."""
    def __init__(self, site):
        path = os.path.join(get_package_share_directory('karr_gazebo'), 'models', site, 'terrain_height.npz')
        d = np.load(path)
        self.z, self.e0, self.n1, self.res = d['z'], float(d['e0']), float(d['n1']), float(d['res'])

    def __call__(self, e, n):
        j = np.clip((e - self.e0) / self.res - 0.5, 0, self.z.shape[1] - 1.001)
        i = np.clip((self.n1 - n) / self.res - 0.5, 0, self.z.shape[0] - 1.001)
        i0, j0 = int(i), int(j)
        fi, fj = i - i0, j - j0
        z = self.z
        return float((z[i0, j0] * (1 - fj) + z[i0, j0 + 1] * fj) * (1 - fi)
                     + (z[i0 + 1, j0] * (1 - fj) + z[i0 + 1, j0 + 1] * fj) * fi)


def yaw_quat(msg, yaw):
    msg.orientation.z, msg.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)


def movable(o):
    """Objects course_manager drives: anything with a `motion` block, and every mannequin (held in place)."""
    return 'motion' in o or o['type'] == 'mannequin'


class Mover:
    """Object sliding along a 2D path (offsets from its start) once its trigger fires.
    Triggers: {time: s} after spawn, {robot_within: m} of the object, {robot_at: [e, n, r]} robot inside a circle,
    {manual: true} (/course/start, or /course/trigger with the object's name: course_tool.py go NAME).
    Optional delay: s between the trigger and the start. Mannequins are held by the manager the whole time (no
    gravity); other objects are held only while they move, then physics takes over again (they can be knocked over)."""
    def __init__(self, obj):
        m = obj.get('motion') or {}
        self.name, self.e, self.n, self.yaw = obj['name'], obj['e'], obj['n'], math.radians(obj.get('yaw_deg', 0))
        self.held = obj['type'] == 'mannequin'
        self.path = np.array([[0.0, 0.0]] + [list(p) for p in m.get('path', [])])
        self.speed = float(m.get('speed', 1.0))
        self.pause = float(m.get('pause', 1.0))
        self.delay = float(m.get('delay', 0.0))
        self.mode = m.get('mode', 'once')            # once | back_and_forth | loop
        self.trigger = m.get('trigger', {'time': 0.0})
        self.reset()

    def reset(self):
        self.started, self.t0, self.s, self.done = False, None, 0.0, False

    def length(self):
        return float(np.linalg.norm(np.diff(self.path, axis=0), axis=1).sum())

    def fired(self, now, sim_t0, robot_xy):
        tr = self.trigger
        if 'time' in tr and now - sim_t0 >= tr['time']:
            return True
        if robot_xy is None:
            return False
        if 'robot_within' in tr and math.hypot(robot_xy[0] - self.e, robot_xy[1] - self.n) <= tr['robot_within']:
            return True
        if 'robot_at' in tr:
            e, n, r = tr['robot_at']
            return math.hypot(robot_xy[0] - e, robot_xy[1] - n) <= r
        return False

    def adopt(self, xy):
        """Start the motion from where the mannequin stands now (if someone moved it while it was waiting)."""
        if xy is not None and math.hypot(xy[0] - self.e, xy[1] - self.n) > 0.05:
            self.e, self.n = xy

    def offset(self, t):
        """Position along the path after t seconds of motion."""
        seg = np.linalg.norm(np.diff(self.path, axis=0), axis=1)
        L = seg.sum()
        if L == 0:
            return self.path[0]
        travel = self.speed * t
        if self.mode == 'once':
            d = min(travel, L)
        else:
            cycle = 2 * L + 2 * self.pause * self.speed if self.mode == 'back_and_forth' else L + self.pause * self.speed
            c = travel % cycle
            if self.mode == 'back_and_forth':
                p = self.pause * self.speed
                d = min(c, L) if c < L + p else max(L - (c - L - p), 0)
            else:
                d = min(c, L)
        k = int(np.searchsorted(np.cumsum(seg), d))
        k = min(k, len(seg) - 1)
        d0 = np.cumsum(seg)[k] - seg[k]
        a = (d - d0) / max(seg[k], 1e-9)
        return self.path[k] + a * (self.path[k + 1] - self.path[k])


STATE_DIR = os.path.join(os.path.expanduser('~'), '.ros', 'karr_courses')   # active.yaml, track meshes


def shipped_dir():
    return os.path.join(get_package_share_directory('karr_gazebo'), 'courses')


def user_dir():
    """Your courses and working copies: karr_gazebo/courses/local/ in the source tree (git-ignored, editable from the
    host, survives container restarts). Found through the --symlink-install links; ~/.ros/karr_courses otherwise."""
    d = shipped_dir()
    for f in sorted(os.listdir(d)):
        p = os.path.join(d, f)
        if f.endswith('.yaml') and os.path.islink(p):
            return os.path.join(os.path.dirname(os.path.realpath(p)), 'local')
    return STATE_DIR


def course_path(course):
    """Course name or path -> absolute path. Names: karr_gazebo/courses/<name>.yaml (shipped), else
    courses/local/<name>.yaml (yours, e.g. made with course_tool.py new)."""
    if os.path.isabs(course) or course.endswith('.yaml'):
        return os.path.abspath(os.path.expanduser(course))
    shipped = os.path.join(shipped_dir(), course + '.yaml')
    mine = os.path.join(user_dir(), course + '.yaml')
    return shipped if os.path.exists(shipped) or not os.path.exists(mine) else mine


def is_shipped(path):
    """A course file that belongs to the repo (installed copy, or the source file the install links to)."""
    d = shipped_dir()
    real = os.path.realpath(path)
    return os.path.dirname(os.path.abspath(path)) == d or any(
        os.path.realpath(os.path.join(d, f)) == real for f in os.listdir(d) if f.endswith('.yaml'))


def working_copy(path):
    """Shipped courses are never edited in place (live edits and course_tool would change tracked files): copy to
    courses/local/<name>.yaml and work on that. A previous copy that differs is kept as <name>.prev.yaml."""
    if not is_shipped(path):
        return path
    d = user_dir()
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, os.path.basename(path))
    text = open(path).read()
    if os.path.exists(dst) and open(dst).read() != text:
        os.replace(dst, dst[:-5] + '.prev.yaml')
    with open(dst + '.tmp', 'w') as f:
        f.write(text)
    os.replace(dst + '.tmp', dst)
    return dst


def templates_of(course):
    out = {}
    for k, o in enumerate(course.get('objects') or []):
        o = dict(o)
        o.setdefault('name', f"{o['type']}_{k}")
        out[o['name']] = o
    return out


class CourseManager(Node):
    def __init__(self):
        super().__init__('course_manager')
        self.declare_parameter('course', 'igvc2026_full')
        self.declare_parameter('world', 'igvc_ou')
        self.declare_parameter('robot', 'karr')
        self.declare_parameter('seed', -1)
        self.world = self.get_parameter('world').value
        self.robot = self.get_parameter('robot').value
        self.gz = GzNode()
        self.robot_xy, self.pose_of = None, {}
        self.sim_now = 0.0       # sim time (s) from the pose stamps: motion follows the sim even when RTF < 1
        self.gz.subscribe(Pose_V, f'/world/{self.world}/dynamic_pose/info', self.on_poses)
        self.course, self.templates, self.objects, self.peds, self.tracks = {}, {}, {}, [], []
        self.path, self.mtime, self.terrain, self.rng = None, None, None, None
        self.spawned = False
        self.load(self.get_parameter('course').value)
        self.add_on_set_parameters_callback(self.on_params)
        self.create_service(Trigger, '/course/reset', self.srv_reset)
        self.create_service(Trigger, '/course/start', self.srv_start)
        self.create_service(Trigger, '/course/shuffle', self.srv_shuffle)
        self.create_subscription(String, '/course/trigger', self.on_trigger, 10)
        self.sim_t0 = self.sim_now
        self.create_timer(1.0 / RATE, self.tick)
        self.create_timer(1.0, self.watch)

    # ---- course file ----
    def load(self, course):
        """Switch to a course file (at start, or when the `course` parameter changes)."""
        src = course_path(course)
        path = working_copy(src)
        data = yaml.safe_load(open(path)) or {}
        if self.spawned:                                       # leave nothing of the old course behind
            for name in list(self.objects) + [n for n, _ in self.tracks]:
                self.remove(name)
            self.objects, self.templates, self.tracks = {}, {}, []
        self.path, self.mtime = path, os.path.getmtime(path)
        self.terrain = Terrain(data.get('site', self.world))
        seed = self.get_parameter('seed').value
        self.rng = np.random.default_rng(None if seed < 0 and 'seed' not in data
                                         else (seed if seed >= 0 else data['seed']))
        self.course = data
        self.templates = templates_of(data)
        self.objects = {}
        self.place(list(self.templates))
        self.tracks = self.build_tracks()
        self.peds = [Mover(o) for o in self.objects.values() if movable(o)]
        os.makedirs(STATE_DIR, exist_ok=True)
        with open(os.path.join(STATE_DIR, 'active.yaml'), 'w') as f:
            yaml.safe_dump({'course': path, 'source': src, 'world': self.world}, f)
        self.get_logger().info(f'course file {path} (watching for edits)' +
                               (f', a copy of {src}' if path != src else ''))
        if self.spawned:
            self.spawn(list(self.objects), self.tracks)

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'course' and self.path is not None:
                try:
                    self.load(p.value)
                except Exception as e:                     # noqa: BLE001 (bad name/file: refuse the change)
                    return SetParametersResult(successful=False, reason=str(e))
        return SetParametersResult(successful=True)

    def watch(self):
        """Apply edits to the course file: move / add / remove only what changed."""
        try:
            m = os.path.getmtime(self.path)
        except OSError:
            return
        if m == self.mtime:
            return
        self.mtime = m
        try:
            data = yaml.safe_load(open(self.path)) or {}
            new = templates_of(data)
        except Exception as e:                             # noqa: BLE001 (half-saved file: wait for the next save)
            self.get_logger().warn(f'course file not applied: {e}')
            return
        old = self.templates
        gone = [n for n in old if n not in new]
        changed = [n for n in new if old.get(n) != new[n]]
        for n in gone:
            if self.spawned:
                self.remove(n)
            self.objects.pop(n, None)
        for n in changed:
            if n in self.objects:
                if self.spawned:
                    self.remove(n)
                del self.objects[n]
        self.course, self.templates = data, new
        self.objects = {n: self.objects[n] for n in new if n in self.objects}      # keep file order
        self.place(changed)
        self.objects = {n: self.objects[n] for n in new}
        tracks_changed = data.get('tracks') != getattr(self, '_tracks_src', None)
        if tracks_changed:
            for name, _ in self.tracks if self.spawned else []:
                self.remove(name)
            self.tracks = self.build_tracks()
        keep = {p.name: p for p in self.peds if p.name not in changed}
        self.peds = [keep.get(o['name']) or Mover(o) for o in self.objects.values() if movable(o)]
        if (changed or tracks_changed) and self.spawned:
            time.sleep(0.2)
            self.spawn(changed, self.tracks if tracks_changed else [])
        if gone or changed or tracks_changed:
            self.get_logger().info(f'course file applied: {len(changed)} changed/new, {len(gone)} removed'
                                   + (', tracks rebuilt' if tracks_changed else ''))

    # ---- placement ----
    def place(self, names):
        """Resolve objects `names`: fixed e/n, or random `choices` (one of [e, n(, yaw)]) / `zone` (polygon), keeping
        `min_gap` (default 1.5 m) from every object already placed."""
        from shapely.geometry import Point, Polygon
        for name in names:
            o = dict(self.templates[name])
            placed = [(p['e'], p['n']) for p in self.objects.values()]
            gap = o.get('min_gap', 1.5)
            for _ in range(200):
                if 'choices' in o:
                    c = o['choices'][self.rng.integers(len(o['choices']))]
                    o['e'], o['n'] = c[0], c[1]
                    if len(c) > 2:
                        o['yaw_deg'] = c[2]
                elif 'zone' in o:
                    poly = Polygon(o['zone'])
                    x0, y0, x1, y1 = poly.bounds
                    e, n = self.rng.uniform(x0, x1), self.rng.uniform(y0, y1)
                    if not poly.contains(Point(e, n)):
                        continue
                    o['e'], o['n'] = float(e), float(n)
                    if o.get('random_yaw'):
                        o['yaw_deg'] = float(self.rng.uniform(0, 360))
                else:
                    break
                if all(math.hypot(o['e'] - e, o['n'] - n) >= gap for e, n in placed):
                    break
            self.objects[name] = o

    def build_tracks(self):
        """Taped track lines (AutoNav): course `tracks` -> one OBJ per track under ~/.ros/karr_courses, spawned as
        static visual models. Each track: centerline [[e, n], ...], width, line_width, optional dashed / gaps
        sections [[s0, s1], ...] in metres along the centerline (gaps = no lines, e.g. No Man's Land)."""
        from shapely.geometry import LineString
        from shapely.ops import substring
        out = []
        self._tracks_src = self.course.get('tracks')
        cache = os.path.join(os.path.expanduser('~'), '.ros', 'karr_courses')
        os.makedirs(cache, exist_ok=True)
        for k, tr in enumerate(self.course.get('tracks') or []):
            c = LineString(tr['centerline'])
            L = c.length
            lw = tr.get('line_width', 0.1)
            dash_len, dash_gap = tr.get('dash', [3.0, 3.0])
            pieces = []
            P = np.asarray(c.segmentize(0.25).coords)
            tang = np.gradient(P, axis=0)
            tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
            nrm = np.c_[-tang[:, 1], tang[:, 0]]
            for side in (-1, 1):
                b = LineString(P + side * tr['width'] / 2 * nrm)     # vertex-normal offset: always one line
                Lb = b.length
                cuts = [(0.0, L)]
                for g0, g1 in tr.get('gaps') or []:
                    cuts = [(a, z) for a0, z0 in cuts for a, z in ((a0, min(z0, g0)), (max(a0, g1), z0)) if z - a > 0.05]
                for a, z in cuts:
                    dashed = any(d0 <= a and z <= d1 for d0, d1 in tr.get('dashed') or [])
                    s = a
                    while s < z - 0.05:
                        e_ = min(z, s + dash_len) if dashed else z
                        seg = substring(b, s / L * Lb, e_ / L * Lb)
                        if seg.length > 0.05:
                            pieces.append(seg.buffer(lw / 2, cap_style='flat'))
                        s = e_ + (dash_gap if dashed else 0)
            name = f"{self.course.get('name', 'course')}_track{k}"
            path = os.path.join(cache, name + '.obj')
            self.write_track_obj(path, pieces)
            out.append((name, path))
        return out

    def write_track_obj(self, path, polys):
        from scipy.spatial import Delaunay
        import shapely
        V, F, base = [], [], 0
        for g in polys:
            for p in getattr(g, 'geoms', [g]):
                q = p.segmentize(0.25)
                pts = np.vstack([np.asarray(r.coords)[:-1] for r in [q.exterior] + list(q.interiors)])
                if len(pts) < 3:
                    continue
                t = Delaunay(pts).simplices
                c = pts[t].mean(1)
                t = t[shapely.contains_xy(p, c[:, 0], c[:, 1])]
                z = np.array([self.terrain(x, y) for x, y in pts]) + 0.007
                V.append(np.c_[pts, z]); F.append(t + base); base += len(pts)
        with open(path, 'w') as f:
            f.write('# generated by course_manager.py\nmtllib tape.mtl\nusemtl tape\n')
            if V:
                np.savetxt(f, np.vstack(V), fmt='v %.3f %.3f %.3f')
                np.savetxt(f, np.tile([0, 0, 1.0], (base, 1)), fmt='vn %.1f %.1f %.1f')
                np.savetxt(f, np.repeat(np.vstack(F) + 1, 2, axis=1)[:, [0, 1, 2, 3, 4, 5]], fmt='f %d//%d %d//%d %d//%d')
        with open(os.path.join(os.path.dirname(path), 'tape.mtl'), 'w') as f:
            f.write('newmtl tape\nKa 0.957 0.965 0.965\nKd 0.957 0.965 0.965\nKs 0.05 0.05 0.05\nNs 8\n')

    # ---- gazebo helpers ----
    def call(self, srv, req, rep_type, timeout=3000):
        ok, rep = self.gz.request(f'/world/{self.world}/{srv}', req, type(req), rep_type, timeout)
        return ok and getattr(rep, 'data', True)

    def factory(self, o, req):
        req.sdf_filename = f"model://{MODELS[o['type']]}"
        req.name = o['name']
        req.allow_renaming = False
        req.pose.position.x, req.pose.position.y = o['e'], o['n']
        req.pose.position.z = self.terrain(o['e'], o['n']) + 0.01
        yaw_quat(req.pose, math.radians(o.get('yaw_deg', 0.0)))

    def remove(self, name):
        req = Entity()
        req.name, req.type = name, Entity.MODEL
        return self.call('remove', req, Boolean)

    def spawn(self, names, tracks):
        """One create_multiple request (Gazebo can be slow to answer while loading). Never resent: a late answer
        would mean duplicates."""
        req = EntityFactory_V()
        for n in names:
            self.factory(self.objects[n], req.data.add())
        for name, path in tracks:
            f = req.data.add()
            f.name, f.allow_renaming = name, False
            f.sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static><link name="l"><visual name="v">'
                     f'<geometry><mesh><uri>file://{path}</uri></mesh></geometry></visual></link></model></sdf>')
        if not len(req.data):
            return True
        ok = self.call('create_multiple', req, Boolean, timeout=30000)
        if not ok:
            self.get_logger().warn(f"course '{self.course.get('name')}': no answer to create_multiple for "
                                   f'{len(req.data)} models (they usually appear anyway)')
        return True

    def spawn_all(self):
        ok = self.spawn(list(self.objects), self.tracks)
        self.get_logger().info(f"course '{self.course.get('name')}': {len(self.objects)} objects")
        return ok

    # ---- callbacks ----
    def on_poses(self, msg):
        self.sim_now = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name == self.robot:
                self.robot_xy = (p.position.x, p.position.y)
            elif p.name in self.objects:
                self.pose_of[p.name] = (p.position.x, p.position.y)

    def srv_reset(self, req, res):
        for n in self.objects:
            self.remove(n)
        time.sleep(0.2)
        res.success = self.spawn(list(self.objects), [])
        self.peds = [Mover(o) for o in self.objects.values() if movable(o)]
        self.sim_t0 = self.sim_now
        res.message = 'course reset'
        return res

    def srv_shuffle(self, req, res):
        for n in self.objects:
            self.remove(n)
        time.sleep(0.2)
        self.objects = {}
        self.place(list(self.templates))
        self.peds = [Mover(o) for o in self.objects.values() if movable(o)]
        res.success = self.spawn(list(self.objects), [])
        self.sim_t0 = self.sim_now
        res.message = 'course shuffled: ' + ', '.join(f"{n}=({o['e']:.1f},{o['n']:.1f})" for n, o in self.objects.items()
                                                       if 'zone' in o or 'choices' in o)
        return res

    def srv_start(self, req, res):
        res.message = self.fire_manual('all')
        res.success = True
        return res

    def fire_manual(self, which):
        hit = []
        for p in self.peds:
            if p.trigger.get('manual') and not p.started and which in ('all', p.name):
                p.started, p.t0 = True, self.sim_now + p.delay
                p.adopt(self.pose_of.get(p.name))
                hit.append(p.name)
        return ('started: ' + ', '.join(hit)) if hit else 'nothing to start'

    def on_trigger(self, msg):
        self.get_logger().info(f'/course/trigger {msg.data}: {self.fire_manual(msg.data.strip())}')

    def tick(self):
        if not self.spawned:
            if self.gz.service_info(f'/world/{self.world}/create_multiple'):
                self.spawned = self.spawn_all()
                self.sim_t0 = self.sim_now
            return
        if not self.peds:
            return
        now = self.sim_now
        msg = Pose_V()
        for p in self.peds:
            if not p.started:
                if not p.fired(now, self.sim_t0, self.robot_xy):
                    continue                                 # hold still (draggable) until the trigger fires
                p.started, p.t0 = True, now + p.delay
                p.adopt(self.pose_of.get(p.name))            # it may have been dragged in the GUI while waiting
                self.get_logger().info(f'{p.name}: triggered')
            if p.done or now < p.t0:
                continue
            t = now - p.t0
            if p.mode == 'once' and t * p.speed >= p.length() + 0.05 and not p.held:
                p.done = True                                # finished: let physics have it again
            de, dn = p.offset(t)
            e, n = p.e + de, p.n + dn
            q = msg.pose.add()
            q.name = p.name
            q.position.x, q.position.y, q.position.z = e, n, self.terrain(e, n) + 0.005
            yaw_quat(q, p.yaw)
        if len(msg.pose):
            self.gz.request(f'/world/{self.world}/set_pose_vector', msg, Pose_V, Boolean, 200)


def main():
    from rclpy.executors import ExternalShutdownException
    rclpy.init()
    try:
        rclpy.spin(CourseManager())
    except (KeyboardInterrupt, ExternalShutdownException):    # Ctrl+C: quiet exit
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
