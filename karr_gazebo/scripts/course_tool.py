#!/usr/bin/env python3
"""Edit the running course (scenario) quickly. Works on the course file course_manager.py is using; course_manager
applies every change to the sim within about a second (it watches the file). For a shipped course (karr_gazebo/courses)
that file is your copy in karr_gazebo/courses/local/<name>.yaml (git-ignored), so tracked files never change. Loading the shipped course
again starts a fresh copy (the old one is kept as <name>.prev.yaml); to keep a setup, `new my_name --from active`.

    ros2 run karr_gazebo course_tool.py list                      # objects: file position, live position, moved?
    ros2 run karr_gazebo course_tool.py add barrel 12.5 -3.0      # new object (optional yaw_deg, --name)
    ros2 run karr_gazebo course_tool.py move barrel_3 12.5 -2.0 90
    ros2 run karr_gazebo course_tool.py remove barrel_3
    ros2 run karr_gazebo course_tool.py save                      # write positions dragged in the Gazebo GUI to the file
    ros2 run karr_gazebo course_tool.py save all                  # ... and fix random-spot objects where they are now
    ros2 run karr_gazebo course_tool.py save ped                  # only these (needed for objects with motion)
    ros2 run karr_gazebo course_tool.py go ped_cross               # fire an object's manual trigger now (or `go all`)
    ros2 run karr_gazebo course_tool.py load func_stop_sign       # switch the running sim to another course
    ros2 run karr_gazebo course_tool.py new my_test [--from func_stop_sign | --from active]
                                          # new course in courses/local (--repo: in courses/, to commit)
    ros2 run karr_gazebo course_tool.py types

Positions: local ENU metres (e = east, n = north) from the site datum, the same as Gazebo's world x/y. yaw_deg: 0 =
facing east, 90 = north. Writing the file keeps the comment block at its top; comments inside the object list are
dropped (objects are written one per line).
"""
import argparse
import math
import os
import subprocess
import sys
import time

import yaml

ACTIVE = os.path.join(os.path.expanduser('~'), '.ros', 'karr_courses', 'active.yaml')
TYPES = {'barrel': 'construction drum, 39.7 x 23.5 in', 'tire': 'sedan tire lying flat',
         'pothole': '2 ft white disc (visual only)', 'stop_sign': 'real STOP sign on a stand (yaw = face direction)',
         'fake_sign_text': 'red octagon, random letters', 'fake_sign_blue': 'blue octagon with STOP',
         'mannequin': 'pedestrian (optional motion: see courses/README.md)', 'ramp': 'AutoNav ramp, 15 %'}


def active():
    if not os.path.exists(ACTIVE):
        sys.exit('no running course: start the sim (igvc.launch.py) first, or pass --file')
    return yaml.safe_load(open(ACTIVE))


def read(path):
    text = open(path).read()
    header = []
    for line in text.splitlines():
        if line.startswith('#') or not line.strip():
            header.append(line)
        else:
            break
    return header, yaml.safe_load(text) or {}


def rnd(v):
    if isinstance(v, float):
        return round(v, 2)
    if isinstance(v, list):
        return [rnd(x) for x in v]
    if isinstance(v, dict):
        return {k: rnd(x) for k, x in v.items()}
    return v


def write(path, header, data):
    """Header comments + top-level keys, then objects one per line (flow style)."""
    data = rnd(dict(data))
    objs = data.pop('objects', []) or []
    body = yaml.safe_dump(data, sort_keys=False, default_flow_style=None, width=140) if data else ''
    lines = '\n'.join(header).rstrip() + ('\n' if header else '') + body + 'objects:\n'
    for o in objs:
        lines += '  - ' + yaml.safe_dump(o, sort_keys=False, default_flow_style=True, width=10000).strip() + '\n'
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write(lines)
    os.replace(tmp, path)                       # atomic: course_manager never reads a half-written file


def names(objs):
    return [o.get('name', f"{o['type']}_{k}") for k, o in enumerate(objs)]


def live_poses(world, wanted, timeout=4.0):
    """Current model poses from Gazebo (x, y, yaw_deg) for the wanted model names."""
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node
    got = {}

    def cb(msg):
        for p in msg.pose:
            if p.name in wanted:
                q = p.orientation
                yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
                got[p.name] = (p.position.x, p.position.y, yaw)
    n = Node()
    n.subscribe(Pose_V, f'/world/{world}/pose/info', cb)
    t = time.time()
    while time.time() - t < timeout and len(got) < len(wanted):
        time.sleep(0.1)
    return got


def source_courses_dir():
    """Writable courses/ folder in the source tree (installed files are symlinks into it with --symlink-install)."""
    from ament_index_python.packages import get_package_share_directory
    share = os.path.join(get_package_share_directory('karr_gazebo'), 'courses')
    for f in sorted(os.listdir(share)):
        real = os.path.realpath(os.path.join(share, f))
        if real != os.path.join(share, f):
            return os.path.dirname(real)
    return share


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['list', 'add', 'move', 'remove', 'save', 'go', 'load', 'new', 'types'])
    ap.add_argument('args', nargs='*')
    ap.add_argument('--name', help='add: object name (default <type>_<n>)')
    ap.add_argument('--from', dest='src', help='new: copy this course (name, path, or `active` = the running one)')
    ap.add_argument('--repo', action='store_true', help='new: write into karr_gazebo/courses (tracked, to commit) instead of courses/local')
    ap.add_argument('--file', help='course file to edit (default: the one the running sim uses)')
    a, extra = ap.parse_known_args()
    a.args += [x for x in extra if not x.startswith('--')]          # negative numbers like -3.0

    if a.cmd == 'types':
        for k, v in TYPES.items():
            print(f'{k:16s} {v}')
        return
    if a.cmd == 'go':
        which = a.args[0] if a.args else 'all'
        sys.exit(subprocess.call(['ros2', 'topic', 'pub', '--once', '-w', '1', '/course/trigger', 'std_msgs/msg/String',
                                  f'{{data: {which}}}']))
    if a.cmd == 'load':
        if not a.args:
            sys.exit('load <course name or path>')
        sys.exit(subprocess.call(['ros2', 'param', 'set', '/course_manager', 'course', a.args[0]]))
    if a.cmd == 'new':
        if not a.args:
            sys.exit('new <name> [--from course]')
        from course_manager import course_path, user_dir
        dst = os.path.join(source_courses_dir() if a.repo else user_dir(), a.args[0] + '.yaml')
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        if os.path.exists(dst):
            sys.exit(f'{dst} exists')
        if a.src:
            header, data = read(active()['course'] if a.src == 'active' else course_path(a.src))
            header = [f'# {a.args[0]}: copied from {a.src}. Format: courses/README.md.']
        else:
            header, data = [f'# {a.args[0]}: describe the test here. Format: courses/README.md.'], {}
            data = {'site': 'igvc_ou', 'start': {'e': -1.7, 'n': -20.0, 'yaw_deg': 93.7}, 'objects': []}
        data['name'] = a.args[0]
        data = {'name': data.pop('name'), **data}
        write(dst, header, data)
        print(f'{dst}\nrun it:  ros2 launch karr_gazebo igvc.launch.py course:={a.args[0]}\n'
              f'or in a running sim:  ros2 run karr_gazebo course_tool.py load {a.args[0]}' +
              ('\n(colcon build once so the installed package has it)' if a.repo else ''))
        return

    act = active() if not a.file else {'course': os.path.abspath(a.file), 'world': 'igvc_ou'}
    path = os.path.realpath(act['course'])
    header, data = read(path)
    objs = data.get('objects') or []
    nm = names(objs)

    if a.cmd == 'list':
        live = live_poses(act['world'], set(nm))
        print(f"course file: {path}\n{'name':18s} {'type':15s} {'file e, n, yaw':>22s}   {'live e, n, yaw':>22s}")
        for k, o in zip(nm, objs):
            f = (f"{o['e']:7.2f} {o['n']:7.2f} {o.get('yaw_deg', 0):5.0f}" if 'e' in o and 'choices' not in o
                 and 'zone' not in o else '   (random spot)')
            lv = live.get(k)
            ls = f'{lv[0]:7.2f} {lv[1]:7.2f} {lv[2]:5.0f}' if lv else '        (not in sim)'
            moved = ' <- moved (save to keep)' if lv and 'e' in o and 'choices' not in o and 'zone' not in o and (
                math.hypot(lv[0] - o['e'], lv[1] - o['n']) > 0.05) else ''
            print(f"{k:18s} {o['type']:15s} {f:>22s}   {ls:>22s}{moved}")
        return
    if a.cmd == 'add':
        if len(a.args) < 3 or a.args[0] not in TYPES:
            sys.exit(f'add <type> <e> <n> [yaw_deg]   types: {", ".join(TYPES)}')
        t = a.args[0]
        name = a.name or next(f'{t}_{k}' for k in range(len(objs) + 100) if f'{t}_{k}' not in nm)
        if name in nm:
            sys.exit(f'{name} exists')
        o = {'type': t, 'name': name, 'e': float(a.args[1]), 'n': float(a.args[2])}
        if len(a.args) > 3:
            o['yaw_deg'] = float(a.args[3])
        objs.append(o)
        print(f'added {name}')
    elif a.cmd == 'move':
        if len(a.args) < 3 or a.args[0] not in nm:
            sys.exit(f'move <name> <e> <n> [yaw_deg]   names: {", ".join(nm)}')
        o = objs[nm.index(a.args[0])]
        o.setdefault('name', a.args[0])
        for k in ('choices', 'zone', 'random_yaw'):
            o.pop(k, None)
        o['e'], o['n'] = float(a.args[1]), float(a.args[2])
        if len(a.args) > 3:
            o['yaw_deg'] = float(a.args[3])
        print(f'moved {a.args[0]}')
    elif a.cmd == 'remove':
        if not a.args or a.args[0] not in nm:
            sys.exit(f'remove <name>   names: {", ".join(nm)}')
        del objs[nm.index(a.args[0])]
        print(f'removed {a.args[0]}')
    elif a.cmd == 'save':
        live = live_poses(act['world'], set(nm))
        n_saved = 0
        for k, o in zip(nm, objs):
            lv = live.get(k)
            if not lv:
                continue
            fixed = 'e' in o and 'choices' not in o and 'zone' not in o
            if a.args and a.args != ['all']:
                if k not in a.args:                # save NAME...: exactly these
                    continue
            elif 'motion' in o or (not fixed and a.args != ['all']):
                continue                           # moving objects only by name; random ones only with `save all`
            if fixed and math.hypot(lv[0] - o['e'], lv[1] - o['n']) <= 0.03 and \
                    abs((lv[2] - o.get('yaw_deg', 0) + 180) % 360 - 180) <= 2:
                continue
            o.setdefault('name', k)
            for key in ('choices', 'zone', 'random_yaw'):
                o.pop(key, None)
            o['e'], o['n'], o['yaw_deg'] = lv[0], lv[1], lv[2]
            n_saved += 1
            print(f'saved {k}: e {lv[0]:.2f} n {lv[1]:.2f} yaw {lv[2]:.0f}')
        if not n_saved:
            print('nothing moved (objects with motion are saved only by name; `save all` also fixes random ones)')
            return
    data['objects'] = objs
    write(path, header, data)


if __name__ == '__main__':
    main()
