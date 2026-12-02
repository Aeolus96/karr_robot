# karr_gazebo

Gazebo Harmonic simulation of K.A.R.R.

![IGVC site island, seen from the north](docs/igvc_site_aerial.jpg)

```bash
ros2 launch karr_gazebo sim.launch.py                                    # everything
ros2 launch karr_gazebo sim.launch.py steering_mode:=four_wheel gps_mode:=single cameras:=false
ros2 launch karr_gazebo igvc.launch.py                                   # IGVC Self-Drive site + 2026 course
ros2 launch karr_gazebo igvc.launch.py course:=empty cameras:=false
```

`sim.launch.py` includes the pieces below; each also runs on its own, so other launch files can reuse them.

| Launch file | What | Arguments |
|---|---|---|
| `igvc.launch.py` | `sim.launch.py` on the IGVC site, robot at the course start, `course_manager.py` | `course` (name in `courses/` or path), `time` (HH:MM), plus the `sim.launch.py` arguments |
| `sim.launch.py` | All of the below + rviz + teleop | all below, plus `rviz`, `teleop`, `steering_mode` |
| `world.launch.py` | Gazebo with a world | `world` (name in `worlds/` or path), `gui`, `verbosity` |
| `spawn.launch.py` | robot_state_publisher (sim xacro), spawn, bridges | `gps_mode`, `cameras`, `lidar`, `name`, `x`, `y`, `z`, `yaw` |
| `scripts/course_manager.py` (node) | Spawns a course (scenario) on the terrain, applies edits to its file live, runs triggered motion, `/course/reset`, `/course/shuffle`, `/course/trigger` | `course` (settable at run time), `world`, `robot`, `seed` |
| `scripts/course_tool.py` | Edit the running scenario: `list`, `add`, `move`, `remove`, `save` (GUI drags), `go`, `load`, `new` | see [courses/README.md](courses/README.md) |
| `scripts/set_time.py` | Time of day in a running site world: sun, moon, pole lights; sweeps | `HH:MM`, `--to HH:MM --minutes N`, `--info` |
| `karr_control/control.launch.py` | Controllers + `karr_drive` | `steering_mode`, `use_sim_time` |

## How the robot gets into Gazebo

`urdf/karr_sim.urdf.xacro` includes the generated `karr_description/urdf/karr.urdf` unchanged and adds:
- the `<ros2_control>` block from `karr_control` with the `gz_ros2_control/GazeboSimSystem` plugin,
- wheel friction,
- the sensors from `urdf/sensors.xacro`, switched by the xacro args `gps_mode`, `cameras`, `lidar`.

The real robot never loads this file.

## Sensors

Gazebo's own sensors stand in for the real ones, and one `ros_gz_bridge` process (config merged at launch from
`config/bridge_*.yaml` for the enabled sensors) brings them into ROS under
**the same topic names and frame_ids the real drivers use**. Code written against the sim should run on the robot
unchanged. **No vendor packages are needed for the sim** (no Livox SDK, ZED SDK/CUDA or u-blox driver); those are only
installed on the robot.

| Sensor | Real driver | Sim topic(s) | frame_id | Sim model |
|---|---|---|---|---|
| Livox Mid-360 | `livox_ros_driver2` (`xfer_format: 0`) | `/livox/lidar` (PointCloud2), `/livox/imu` | `livox_frame` | `gpu_lidar` 720 × 32 rays, −7…+52° (mounted upside down), 0.1–40 m, 10 Hz; IMU 200 Hz |
| 3 × ZED X One S (wide) | `zed-ros2-wrapper` | `/<cam>/rgb/image_rect_color`, `/<cam>/rgb/camera_info` | `<cam>_camera_frame_optical` | 110° HFOV, 960 × 600, 10 Hz. `<cam>` = `left_zed`, `center_zed`, `right_zed` |
| u-blox ZED-F9P × 2 | u-blox driver | `/gps/left/fix`, `/gps/right/fix` (NavSatFix) | `left_gps_link`, `right_gps_link` | `navsat`, 10 Hz, 20 cm horizontal / 40 cm vertical noise (spotty RTK) |

- **Lidar:** the real Mid-360 has a non-repetitive scan pattern; the sim uses a regular grid with the same field of view.
  Mounted upside down, it sees part of the robot's own body, as the real one will. Filter those points downstream.
- **Cameras:** the zed wrapper publishes `<cam>_camera_frame_optical` on the robot; the sim xacro adds that frame itself.
  Topic names follow the 4.x wrapper; check them against the wrapper version used on the robot.
- **GNSS:** `gps_mode:=dual` (default) simulates both antennas, `single` the left one only. Dual-antenna heading (moving
  base / RELPOSNED) is not simulated yet; the two fixes are independent. The world origin's latitude/longitude is set in `worlds/basic.sdf`.

## Worlds

| World | Contents |
|---|---|
| `basic.sdf` | Flat ground, 3 in curb 4 m ahead, 15° ramp to the left, boxes and barrels |
| `igvc_ou.sdf` | IGVC site: the whole competition parking lot as a 340 × 110 m island (generated, see below) |

## IGVC site (`igvc_ou`)

![Self-Drive course at the east end of the lot](docs/igvc_course_aerial.jpg)

The whole competition parking lot (about 340 × 110 m) as an island: the Self-Drive course at the east end, open lot to
the west for AutoNav, and everything around it the robot can see: curbs, sidewalks and paths, the north road and
roundabout, the east road, the spruce row, the tall south tree line with its shrubs, and 13 light poles. Flat matte
colours like the README renders, measured geometry, and the real latitude/longitude so `/gps/*/fix` reads like the F9P.

| What | Source | How good |
|---|---|---|
| Course tape, stall paint (east end) | Drone still "Empty Course" (2026-06-01, 77 m, 1.4 cm/px), rectified with its own GPS, gimbal yaw and altitude, traced into vector outlines | Lane width 6.0–6.2 m vs 6.10 m in the rules (~1 %); north checked against the robot's GPS tracks (1.6° fix). Sharp tape edges at any distance |
| Lot outline, roads, roundabout, islands, sidewalks, curbs | Hand-traced in `site/igvc_ou/trace.yaml` from a georeferenced Google Earth view (4 control points, <1 m), checked against NAIP 2022. Straight edges and arcs, curb corners rounded (3 m) | ~0.5–1 m |
| Stall rows west of the course, west light poles | Generated on the 18.7 m stall module / 56 m pole grid seen in NAIP | ~0.5 m |
| Terrain | East end: Google Earth 1 m contours (current, after the 2018 rebuild) in `site/igvc_ou/contours.yaml`, filled between the lines (harmonic fill, no overshoot). Elsewhere USGS 3DEP 2016 lidar, smoothed over the lot | Course lanes ~1 m of relief (269 contour across the east loop, 270 along the south edge); finer bumps need a survey (`survey.csv`) |
| Trees | Crowns from the photo / NAIP, heights from 2016 lidar + 1.5 m growth; shrub line generated along wooded edges; a dead snag from the 360 video | South trees up to ~20 m: their shadows reach the south lane's yellow line in the afternoon |
| Pavement colour, lighting | Sim camera tuned to the robot's 360 camera (lot ~RGB 164,159,158 in sun). Sun + sky: every material uses gz-rendering's sky box as environment map, so the pavement keeps its brightness with distance and shaded sides are lit by the sky | Light grey, so white tape contrast is as low as on site |
| Position on Earth | Photo GPS | ~1–2 m. Fix on site with one datum change (below) |

Files: `site/igvc_ou/` holds the small inputs (committed). `tools/build_site.py` turns them into meshes and the world
during `colcon build` (~25 s; meshes are git-ignored). Each surface, paint and foliage colour is its own mesh + SDF PBR
material (an OBJ `.mtl` can't carry the environment map). New site files need `colcon build --cmake-force-configure`
once (CMake globs the inputs).

| Change | Edit | Then |
|---|---|---|
| Datum, east poles, colours, curb height, default date/time, extra trees | `site/igvc_ou/site.yaml` | `colcon build` |
| Lot outline, roads, roundabout, islands, sidewalks, road markings, west poles, stall rows | `site/igvc_ou/trace.yaml` (format in its header) | `colcon build` |
| Lot heights | `site/igvc_ou/contours.yaml` (lines + value), or add `site/igvc_ou/survey.csv` (`e,n,z` or `lat,lon,alt`; wins over contours) | `colcon build` |
| New drone photo, new imagery | `tools/prepare_site.py <DNG>` on a laptop (needs rawpy, pyproj, laspy, lazrs, scikit-image, shapely) | review, `colcon build` |
| Obstacle models | `tools/make_obstacles.py` (sizes from the IGVC 2027 rules) | commit `models/igvc_*` |
| Courses | `courses/*.yaml` ([format](courses/README.md)), AutoNav: `tools/make_autonav.py` | rebuild only for new files |

**Time of day** (date fixed to June 1, the competition week; times are local EDT). `daylight.py` computes the sun
(NOAA), sunrise 05:59, sunset 21:03, and when the lot's light poles are on: 17 min after sunset (21:20) until 17 min
before sunrise.

```bash
ros2 launch karr_gazebo igvc.launch.py time:=20:40            # golden hour: low warm sun, long shadows, lens flare
ros2 launch karr_gazebo igvc.launch.py time:=21:50            # night: poles on, faint moon
ros2 run karr_gazebo set_time.py 20:30 --to 21:30 --minutes 5 # while running: sun sets, poles come on
ros2 run karr_gazebo set_time.py --info
```

| Phase | Sun elevation | What changes |
|---|---|---|
| day | > 10° | white sun, daylight sky |
| golden hour | 0–10° | warm, weaker sun, sky dimmed and warm, low sun flares the cameras |
| twilight | 0 to -6° | no sun, dim purple-blue sky, plain dark background |
| night | < -6° | faint cool moon; 20 lamp heads as spot lights (~4000 K) with glowing faces |

The sky box is also the light every surface gets from the sky (environment map), and Gazebo can't change it while it
runs. So `time:=` picks the sky at start (a recoloured copy in `~/.ros/karr_sky`), and `set_time.py` moves only the
sun, moon and poles. It says so when the sky no longer matches. Gazebo 8 always draws its stock daylight sky box as the
background, so after sunset the background is a flat dark colour instead. Light levels live in the light colours,
because gz treats `<intensity>` as on/off. Tune them in `daylight.py` (`POLE_LEVEL`, `MOON_LEVEL`, phase table). The
three ZED cameras have Gazebo's lens-flare plugin (`urdf/sensors.xacro`).

**Field calibration.** Positions inside the site are local metres from the datum and stay right relative to each other.
When the team surveys the course with RTK, compare a few surveyed points (light-pole bases, stop bars) with the same
points in the sim and change only `datum.lat` / `datum.lon` (and `heading_deg` if the whole site is rotated). Courses
keep working because they use local metres.

## Physics, and why the wheels slipped

Gazebo moves the robot with the **collision shapes** from the URDF (a box for the body, a cylinder per wheel), not the
visual meshes. See "Which geometry is used where" in [karr_description](../karr_description/README.md).

Each simulation step (2 ms):
1. ros2_control sets each wheel joint's target speed (from `karr_drive`).
2. The **collision detector** finds where each wheel cylinder touches the ground and how far it sinks in.
3. The **physics solver** (DART) pushes back on those contacts, and **friction** (μ = 1 for rubber on ground) limits how
   much sideways and forward force each contact can carry. That friction force is what moves the robot.

**What went wrong:** with DART's default collision detector, a cylinder lying on a plane often gets only one contact
point that flickers from step to step. The wheels spun at the commanded speed but kept losing grip: driving 1 m by
odometry moved the robot about 0.4 m. **The fix** was switching to the Bullet collision detector, which keeps steady
contacts on cylinders:

```xml
<physics name="2ms" type="dart">
  <max_step_size>0.002</max_step_size>
  <dart><collision_detector>bullet</collision_detector></dart>
</physics>
```

Now odometry and ground truth agree within ~10 % (the rest is real scrub while steering). **Every new world needs this
`<dart>` block and the 2 ms step.** Gazebo publishes `/clock` once per step, and every node with `use_sim_time` handles
each one: at 1 ms an empty Python node used 29 % of a core doing nothing, at 2 ms 15 %. Odometry accuracy is the same
(straight and 1 m-radius turns within 1 % of ground truth on a student laptop).

How to spot slip yourself: compare `/odom` (what the wheels think happened) with the GPS fix or Gazebo's model pose
(what really happened). If odometry runs far ahead, the wheels are slipping. Wheel friction (μ = 1) and sensor noise
values are first guesses.

## Sim on another PC (GPU box), ROS on your laptop

Run Gazebo headless on a machine with a GPU and work from your laptop's dev container. Both sides use `rmw_zenoh`:
one TCP connection to a zenoh router, so it works through an ssh tunnel, Tailscale, campus Wi-Fi and Docker Desktop's
VM, where DDS discovery (multicast) does not. Zenoh only forwards topics someone subscribes to, so raw camera images
only cross the network if you ask for them.

```bash
# GPU box (Linux or WSL2 with Docker): router + sim. Windows/WSL: KARR_GUI=vnc KARR_GPU=wsl (the GPU needs an X
# display; a headless box has no WSLg); Linux: KARR_GPU=nvidia
KARR_GUI=vnc KARR_GPU=wsl KARR_ZENOH=router ./dev.sh up
docker compose -f docker/compose.yaml exec -d ros ws-env bash -c "ros2 run rmw_zenoh_cpp rmw_zenohd"
docker compose -f docker/compose.yaml exec ros ws-env bash -c \
  "colcon build --symlink-install && ros2 launch karr_gazebo igvc.launch.py rviz:=false teleop:=false"

# laptop: tunnel the router port over ssh (nothing to open on the GPU box), then a zenoh client container
ssh -N -L 7448:localhost:7447 -L 6081:localhost:6080 <user>@<gpu-box> &   # 6081: the box's Gazebo GUI in a browser
KARR_ZENOH=client ./dev.sh up        # zenoh client of host.docker.internal:7448
./dev.sh shell                       # ros2 topic list, rviz2, teleop, your stack
```

Tested on the lab RTX 5090 (WSL2) with an M-series Mac over Tailscale. On the box: cameras at 10 Hz, real-time factor
1.0. On the Mac: every topic is listed; /clock, /odom (84 Hz), GPS (9 Hz) and IMU arrive fine. Raw images and point
clouds need far more bandwidth than the lab PC's Wi-Fi gives (~0.7 MB/s), and they slow everything else down. Keep
the perception nodes on the GPU box, or subscribe to compressed images (`image_transport` republish) from the laptop.

Both sides must use the same RMW. A laptop container without `KARR_ZENOH` speaks DDS and sees nothing. Restart a
container (`./dev.sh down`, then `up` with the new variables) to switch.


## Performance

Real-time factor (RTF) = sim seconds per wall second; below 1.0 every sensor publishes proportionally slower in wall
time. `ros2 topic echo /clock` or the Gazebo window's bottom bar shows it.

| Machine | World | Setup | RTF | Notes |
|---|---|---|---|---|
| Windows laptop, i7 + RTX 3070 Ti 8 GB, 32 GB | `basic.sdf` | GPU, no Gazebo window, 2 ms step (≈ today's defaults) | 1.00 | ~2.4 CPU cores, ~1.1 GB in the container, all sensors at full rate |
| same | `basic.sdf` | GPU, Gazebo window, 1 ms step (old defaults) | 0.95–1.00 | ~5.5 cores, 1.4 GB |
| same | `basic.sdf` | software rendering, everything on | ~0.5 | ~10.7 cores, sensors at half rate |
| same | `basic.sdf` | headless (no windows) | 1.00 | ~2 cores, 0.9 GB |
| same | `igvc_ou.sdf` | headless, Mesa 26 | 1.00 | ready 11–16 s after launch, ~1.2 GB Gazebo server, memory flat |
| same | `igvc_ou.sdf` | Gazebo window + rviz + teleop | 0.97–1.00 | ~2.6 GB in the container |
| same | `igvc_ou.sdf` | software rendering (no NVIDIA GPU) | ~0.1 | cameras and lidar ~1 Hz |
| Lab RTX 5090 (WSL2, `KARR_GUI=vnc KARR_GPU=wsl`) | `igvc_ou.sdf` | everything on | 1.00 | cameras at 10 Hz, ~16 % GPU |
| M-series MacBook (software rendering, no GPU possible) | `basic.sdf` | browser GUI | ~0.25 (~0.30 without cameras) | |
| same | `igvc_ou.sdf` | headless | 0.4–0.8, cameras ~1 Hz | 0.55–0.75 without cameras |

GPU utilisation of 15–25 % is expected: the sim is latency-bound (render, read back, publish), not GPU-bound. Without a
GPU the three cameras are the slowest part; `cameras:=false` helps a lot. **Laptops without an NVIDIA GPU** can't run
the IGVC site with cameras in real time: use `cameras:=false`, `basic.sdf`, or run the sim on a GPU PC and connect over
zenoh ("Sim on another PC" above; `$env:KARR_ZENOH='client'` in PowerShell).

**Memory leak on Windows with Ubuntu's Mesa.** Gazebo's ogre2 sensor rendering through Mesa 25.2's D3D12 driver grows
50–280 MB/min (IGVC ≫ basic) and runs a 16 GB laptop out of memory in ~25 min. The image built by `dev.ps1` has Mesa 26
(no growth); rebuild an older image once. Not seen with software rendering or on other drivers.

**Measure rates with a C++ subscriber.** Python (rclpy) subscribers can't keep up with several 960 × 600 image streams:
one Python node subscribed to all three cameras and the lidar got 3–6 Hz per camera while the sim published 10 Hz, and
`ros2 topic hz` (also Python) shows ~5 Hz for one camera. Check rates with `ros2 bag record -d 10 <topics>` and
`ros2 bag info`. Nodes that process sensor data first-hand (images, point clouds, IMU) belong in C++; Python is fine
for slow work on already reduced data (a model on a cropped, downsampled image, scripts, tools). If a Python node must
take images, subscribe only to the cameras it needs, with `qos_profile_sensor_data`.

**Startup warnings you can ignore:** `XML Element[gz_frame_id] ... not defined in SDF` (two per sensor; Gazebo still
uses it), `IMU sensor 'livox_imu' not found in hardware_info` (gz_ros2_control only drives joints here; the IMU comes
through the bridge), `Desired controller update period (0.01 s) is slower than the gazebo simulation period`,
`Executor is not available during hardware component initialization`, and on Windows
`QStandardPaths: wrong permissions on runtime directory`.

Wheel slip on the IGVC terrain mesh: driving 6 m, odometry and ground truth agree to 2 %.
