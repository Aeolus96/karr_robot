# Courses (scenarios)

A course is a YAML file that puts movable objects on a site world: barrels, tires, potholes, signs, pedestrians, ramps
and taped lines. Trees, light poles, curbs and paint belong to the site and stay where they are. `scripts/course_manager.py`
spawns the objects on the terrain (z comes from the site's height map), watches the file, and moves objects that have a
`motion` when their trigger fires.

```bash
ros2 launch karr_gazebo igvc.launch.py course:=func_stop_sign            # start with a scenario
ros2 launch karr_gazebo igvc.launch.py course:=/path/to/my_test.yaml time:=20:40
```

| File | What |
|---|---|
| `igvc2026_full.yaml` | 2026 Self-Drive full course as set up on 2026-06-01 (from the drone photo) |
| `igvc_selfdrive_random.yaml` | Same obstacles in the same rule order, each at a random spot along its lane |
| `func_pedestrian_static.yaml` | Function test V.1: pedestrian standing in the lane |
| `func_pedestrian_dynamic.yaml` | V.2: pedestrian hidden behind a barrel steps into the lane when the robot is 9 m away |
| `func_stop_sign.yaml` | II.1: real stop sign, then a fake one |
| `func_obstacle_lane_change.yaml` | V.4: barrel in the lane at one of three spots (random each start) |
| `func_tire_pothole.yaml` | I.2 + VII.1: pothole, then a tire at a random angle |
| `demo_events.yaml` | Everything that can move during a run: robot-zone trigger, manual trigger, timed pacing |
| `autonav_example.yaml` | Generic AutoNav course (`tools/make_autonav.py`): serpentine taped track, ramp, barrels, potholes, No Man's Land |
| `empty.yaml` | No obstacles |

The function-test files use the west road's northbound lane (right lane centre e = -1.7, left lane e = -4.7) with the
robot starting at its south end, so they work with the default start.

## Set up a test quickly

Everything works while the sim runs. course_manager applies each change within about a second, moving only what
changed.

**Your edits never change tracked files.** When a shipped course (this folder) is loaded, course_manager copies it to
`courses/local/<name>.yaml` (git-ignored) and watches that copy; the YAML editing and `course_tool.py` below change the
copy.
`course_tool.py list` prints its path. Loading the shipped course again starts a fresh copy (the previous one is kept
as `<name>.prev.yaml`), so give a setup you want to keep its own name (step 4).

1. **Start** the sim with any course (or `course:=empty`), with the Gazebo window (`gui:=true`; it is off by default).
2. **Place objects** in any of these ways:
   - **Edit the YAML** (the copy in `karr_gazebo/courses/local/`) in your editor and save. Objects move, appear or
     disappear.
   - **Command line** (`ros2 run karr_gazebo course_tool.py ...`): `add barrel 12.5 -3.0`, `move barrel_0 12.5 -2.0 90`,
     `remove barrel_0`, `list`. These edit the same file for you.
   - **Drag in Gazebo:** select an object and press `T` (translate) or `R` (rotate), then drag. The Component Inspector shows
     its exact pose and takes typed values. Then `course_tool.py save` writes the new spots into the file.
3. **Find coordinates:** `course_tool.py list` prints every object's file and live position, and flags moved ones. In
   Gazebo, drop or drag an object where you want something and read its pose. Positions are local metres: e = east =
   Gazebo x, n = north = Gazebo y. yaw_deg 0 = facing east, 90 = north.
4. **Keep it:** `course_tool.py new my_test --from active` saves the running setup as
   `courses/local/my_test.yaml` (or `--from func_stop_sign` to start from a shipped course), then
   `course_tool.py load my_test` switches the running sim to it, and `igvc.launch.py course:=my_test` starts with it.
   Shipped names win over yours, so pick a new name. To share a course with the team, `new ... --repo` writes it into
   `karr_gazebo/courses/` (or move the file there) and commit it.
5. **Reset:** `ros2 service call /course/reset std_srvs/srv/Trigger` puts everything back (knocked-over barrels,
   pedestrians), and `/course/shuffle` re-rolls the random spots.

`save` only writes objects that were moved. Objects with a `motion` are saved only when named (`save ped`), because
their live pose is somewhere along their path. Random-spot objects stay random unless `save all`. When the tool writes
a file, it keeps the comment block at the top and writes objects one per line. Comments between objects are lost, so
put notes in the top comment.

## Objects that move during a run

Any object can have a `motion`: a path of offsets from its spot, walked at `speed` once its trigger fires. Use it for a
pedestrian stepping into the lane as the robot comes close, a barrel sliding in, or a sign that is pulled out. Objects
wait still (and can be dragged) until the trigger fires. Mannequins are then held on their path. Other objects are held
only while they move, then physics takes over, so the robot can still knock them over.

| Trigger | Fires when |
|---|---|
| `{robot_within: 9}` | the robot is within 9 m of the object |
| `{robot_at: [e, n, r]}` | the robot enters a circle (put it wherever the robot should be when it happens) |
| `{time: 5}` | 5 s after the course was spawned |
| `{manual: true}` | `course_tool.py go NAME` (or `go all`, or `ros2 service call /course/start std_srvs/srv/Trigger`) |

Add `delay: s` to wait after the trigger. Use `mode: once | back_and_forth | loop`, plus `pause` for the stop at each end.
`/course/reset` puts movers back at their start and re-arms their triggers.

## Format

```yaml
name: my_test
site: igvc_ou                      # world/site name
start: {e: -1.7, n: -20.0, yaw_deg: 93.7}   # robot spawn (yaw: 0 = east, 90 = north)
objects:
  - {type: barrel, e: 6.5, n: 0.1}               # name is optional (default <type>_<index>)
  - type: barrel                                 # random: one of these spots ([e, n] or [e, n, yaw_deg]) ...
    choices: [[6.5, -3.0], [6.5, 0.0], [6.5, 3.0]]
    min_gap: 1.5                                 # ... at least this far from objects placed before it
  - {type: tire, zone: [[0, 0], [10, 0], [10, 3], [0, 3]], random_yaw: true}   # ... or anywhere in a polygon
  - {type: stop_sign, e: 17.0, n: 10.4, yaw_deg: -90}   # yaw: direction the sign face points
  - type: mannequin
    name: ped1
    e: 9.0
    n: -10.9
    yaw_deg: 0                     # direction the mannequin faces
    motion:                        # any object type can have one
      path: [[2.6, 0.0]]           # offsets (m) from (e, n), visited in order
      speed: 0.8                   # m/s
      mode: back_and_forth         # once | back_and_forth | loop
      pause: 2.0                   # s at each end
      delay: 0.0                   # s between the trigger and the start
      trigger: {robot_within: 10}  # or {robot_at: [e, n, r]}, {time: 5}, {manual: true}
```

Optional top-level keys: `seed` (repeatable random layout; the `seed` parameter overrides it), `tracks` (taped lines
spawned on the terrain: `centerline`, `width`, `line_width`, `dashed` / `gaps` sections in metres along the
centerline, `dash: [length, gap]`) and `waypoints` (notes for the team, e.g. the No Man's Land pair).

Positions are local ENU metres from the site datum (`site/<site>/site.yaml`), the same frame as the Gazebo world.

Types: `barrel`, `tire`, `pothole`, `stop_sign`, `fake_sign_text` (red, random letters), `fake_sign_blue`
(blue octagon with STOP), `mannequin` (pedestrian in an orange construction vest; moves on two
axes, no leg motion), `ramp` (AutoNav incline, 15 %).
Sizes and masses follow the IGVC 2027 rules (Table 4): see `tools/make_obstacles.py`.
