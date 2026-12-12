# K.A.R.R. architecture

One-page map of the whole system: hardware, buses, ROS graph, packages, sim vs real, safety, workspaces.
Detail lives in the linked READMEs; this file says where things are and who owns what.
State as of 2026-12-11. Items marked **(planned)** or **(open)** are not done yet.

## Signal path

```
                      autonomy (students' ~/ros2_ws overlay)  /  teleop (karr_control teleop.launch.py)
                                              │
                                    /cmd_vel  geometry_msgs/Twist          <── sim / real split point
                                              │
                ┌─────────────────────────────▼──────────────────────────────┐
                │ karr_drive  (karr_control/drive_node.cpp, 50 Hz)           │
                │ limits → Ackermann kinematics (front | four_wheel)          │──> /odom, TF odom→base_footprint
                │ cmd_timeout 0.5 s → ramp to stop (not an e-stop)            │──> /cmd_vel_limited (debug)
                └───────┬──────────────────────────────────────┬─────────────┘
     /steering_controller/commands                    /wheel_controller/commands
     (JointGroupPosition, rad)                        (JointGroupVelocity, rad/s)
                        │      controller_manager 100 Hz       │
        ┌───────────────┴──────────────┐       ┌───────────────┴───────────────┐
  SIM   │ gz_ros2_control (Gazebo)     │  REAL │ ros2_control_node + karr_hardware│
        │ karr_gazebo sim.launch.py    │       │ karr_bringup robot.launch.py   │
        └──────────────────────────────┘       └───────┬───────────────┬────────┘
                                                RobstrideSystem   ODriveSystem
                                                        └──── SocketCAN can_karr, 1 Mbit/s ────┐
                                                                                              │
              CANable2 (candleLight fw, in-tree gs_usb driver, udev name can_karr) ───────────┘
                       │ CAN bus
       ┌───────────────┼──────────────────────────────┐
  RobStride 02 ×2 (steer, MIT pos)        ODrive S1 ×4 (drive, CANSimple vel, fw 0.6.12)
    11 = FR   14 = FL                       1 = FR  2 = BR  3 = BL  4 = FL
                                                   │ 46 V PSU bus

  joint_state_broadcaster → /hw/joint_states ─┐
  joint_state_publisher (rear steer = 0) ─────┴─> /joint_states → robot_state_publisher → TF

  Safety (relays never commanded from ROS):
  TGY-i6S ─RF─> iA6B ─i-BUS─> ESP32-S3 relay board (karr-safety-core) ──relays (ch6 = e-stop, local)
                                     └─ Ethernet end0, micro-ROS UDP 8888 (publish only) ─> /rc/joy, /relay_board/*
                                                 /relay_board/{estop,heartbeat} ─> karr_safety (lifecycle)
                                                 ─> /karr_safety/drive_enable 20 Hz ─> karr_drive (zero speed if stale)
  karr_safety + karr_drive run as components in one container, `karr_core`.
```

## Hardware

| Part | Bus / port | Notes |
|---|---|---|
| Jetson AGX Orin 64 GB, host `karr` | Wi-Fi 192.168.1.133 (DHCP), `ssh karr` | L4T R39.2.2 (kernel 6.8.12-1029), Ubuntu 24.04, Jazzy, CycloneDDS (`~/cyclonedds.xml`). eMMC only. `end0` static 192.168.0.4/24 (robot LAN). Post-apt-upgrade fixes: `~/POST_UPGRADE.md` |
| 4 × ODrive S1 + Segway hub motors (350 W) | CAN, node ids 1 FR, 2 BR, 3 BL, 4 FL | fw 0.6.12, velocity control. Configured + calibrated over CAN (`odrive_tool.py`, `config/odrive_s1.json`, [odrive_setup](karr_hardware/docs/odrive_setup.md)): halls, Kt 0.394, gains 2.0/2.0, watchdog 0.2 s, no reverse current into the PSUs. FL is the only reversed wheel. Rears drag ~1.2 Nm on their disc brakes: 1 Nm `friction_torque` feed-forward |
| 2 × RobStride 02 (front steering) | CAN, ids 11 FR, 14 FL; host id 253 | Private protocol, MIT mode, position target slewed in the driver. Gear 1:1 to the steering axle, + = left on both. Output encoder absolute over one turn (zero persists, whole turns lost): driver wraps to ±180° while disabled. Zero set with `robstride_tool.py center`. kp 150 / kd 5 (bench sweep), soft limits ±135° (hard stops ±161°). Runtime trim: `steering_trim.py` → `karr_drive` params. Rear steering motors next year |
| CANable2 "RH02 Pro" (candleLight firmware) | USB, `gs_usb` → `can_karr` | udev rule + systemd-networkd (1 Mbit/s) from `karr_bringup/system/` |
| Orin onboard mttcan `can0`, `can1` | 40-pin header, needs transceiver | Present, down, unused. Candidate replacement for the CANable2 |
| Waveshare ESP32-S3-POE-ETH-8DI-8RO-C relay board | Ethernet (W5500) for micro-ROS; USB `/dev/ttyACM1` = flashing + serial log | Board 192.168.0.24, agent hardcoded 192.168.0.4:8888 |
| Turnigy TGY-i6S + iA6B | i-BUS into the relay board | ch6 = wireless e-stop |
| Livox Mid-360 (upside down) | Ethernet | `livox_ros_driver2` **(not on Orin yet)** |
| ZED quad link + 5 × ZED X One S (3 powered/used) | GMSL2 | ZED SDK 5.5, ZED Link driver 1.5.1 for L4T 39.2.2 (reinstall after kernel updates, see `~/POST_UPGRADE.md`). 3 cameras detected |
| 2 × u-blox ZED-F9P | USB | Dual antenna, 0.61 m baseline. Driver not set up |
| Power | 46 V PSU bus | Real battery TBD |

## Packages and ownership

| Where | Owns | Sim | Robot |
|---|---|---|---|
| `urdf_prep/` (COLCON_IGNORE) | SolidWorks export → generated `karr_description` files (`convert_sw_export.py` CONFIG section is the source of truth) | laptop | — |
| `karr_description` | URDF, meshes, Nav2 footprint, frames. Generated: never hand-edit | ✓ | ✓ |
| `karr_control` | `karr_drive` (limits + kinematics + odom, gtested), `controllers.yaml`, `drive.yaml`, teleop, sim ros2_control xacro | ✓ | ✓ |
| `karr_gazebo` | Gazebo Harmonic worlds, sensors, merged `ros_gz_bridge`, IGVC site, courses | ✓ | — |
| `karr_hardware` | ros2_control plugins `ODriveSystem`, `RobstrideSystem`, SocketCAN, protocol gtests, `robstride_tool.py` (info, center, powertest, jog, findstop...), `odrive_tool.py` (config, calibrate, spin), sweep + plot tools ([docs/tuning](karr_hardware/docs/tuning/README.md)), `fake_can_devices.py` | — | ✓ |
| `karr_safety` | `karr_safety` lifecycle node/component: relay board e-stop + heartbeat → `/karr_safety/drive_enable`, latched, reset service, `/diagnostics`; gtests | — | ✓ |
| `karr_bringup` | `robot.launch.py`, robot xacro (description + CAN blocks), robot overrides `controllers_robot.yaml`, `drive_robot.yaml`, Orin setup/build scripts, udev + networkd files, `karr_ws.repos` (micro-ROS agent) | — | ✓ |
| `karr-safety-core` (separate repo, PlatformIO) | ESP32 relay firmware: RC decode, e-stop, relays, micro-ROS telemetry | — | ✓ |
| `media/`, `docs/` | Renders, design system (`docs/visual-style/notes.md`, `docs/design/README.md`) | — | — |

Rule of thumb: anything above `/cmd_vel` is shared and must not know whether it runs in sim. Robot-only differences go in
`karr_bringup` overrides, never as `if sim` branches in shared code.

## ROS interfaces

| Topic | Type | Publisher | Notes |
|---|---|---|---|
| `/cmd_vel` | Twist (TwistStamped if `use_stamped`) | autonomy / teleop | Only input to the drive |
| `/cmd_vel_limited` | Twist | karr_drive | After limits |
| `/steering_controller/commands` | Float64MultiArray | karr_drive | Order = `steered_modules` (robot: fl, fr) |
| `/wheel_controller/commands` | Float64MultiArray | karr_drive | Order fl, fr, bl, br |
| `/joint_states` | JointState | jsb (sim) / jsb → `/hw/joint_states` + joint_state_publisher (robot) | Robot fills rear steering at 0 |
| `/dynamic_joint_states` | | jsb | ODrive `axis_error`, `axis_state` |
| `/odom`, TF `odom→base_footprint` | Odometry | karr_drive | Turn off `publish_tf` once robot_localization runs |
| `/livox/lidar`, `/livox/imu` | PointCloud2, Imu | livox driver / sim | `livox_frame` |
| `/<cam>/rgb/image_rect_color`, `/camera_info` | Image | zed wrapper / sim | `<cam>` = left_zed, center_zed, right_zed |
| `/gps/left/fix`, `/gps/right/fix` | NavSatFix | u-blox / sim | `*_gps_link` |
| `/rc/joy` | Joy, ~50 Hz | relay board | 10 i-BUS channels |
| `/rc/link`, `/relay_board/{heartbeat,relay_state,inputs,estop}` | 1 Hz | relay board | `estop` = receiver-local inhibit, not "relays off" |
| `/karr_safety/drive_enable` | Bool, 20 Hz, reliable | karr_safety | karr_drive holds zero speed without a fresh `true` (robot: `require_drive_enable`) |
| `/diagnostics` | DiagnosticArray, 1 Hz | karr_safety | "karr_safety: drive": state + every active stop reason |
| `/karr_safety/reset` (service) | std_srvs/Trigger | karr_safety | Re-arm after a stop once reasons cleared |

Frames (REP-103/105): `map → odom → base_footprint → base_link → {fl,fr,bl,br}_steering_link → *_wheel_link`, plus
sensor frames. Full table: `karr_description/README.md`.

Joints: `{fl,fr,bl,br}_steering` (position, ±1.5708 rad command) and `{fl,fr,bl,br}_wheel` (velocity, ±21.9 rad/s =
6 mph). Same names and interfaces in sim and on the robot, so `controllers.yaml` and `karr_drive` are identical.

## Sim vs real

| | Sim (`karr_gazebo`) | Real (`karr_bringup`) |
|---|---|---|
| Controller manager host | gz_ros2_control in Gazebo | `ros2_control_node` |
| ros2_control blocks | `karr_control/urdf/karr_ros2_control.xacro` | `karr_hardware/urdf/karr_hardware.ros2_control.xacro` |
| Steered modules | 4 (`front` or `four_wheel`) | 2 (fl, fr); `four_wheel` refuses to start |
| Time | `/clock`, 2 ms physics step | wall time |
| Sensors | Gazebo sensors via one `ros_gz_bridge`, real driver topic names/frames | vendor drivers |
| Bring-up | `ros2 launch karr_gazebo sim.launch.py` | `ros2 launch karr_bringup robot.launch.py [activate:=false] [wheels:=false] [relay_board:=false]` |
| Where it runs | dev container (`./dev.sh`), Zenoh for cross-host | Orin, native |

Sim passing is not proof. Steering verified on the robot 2026-12-09 (directions, zero, power cycle, cmd_vel turns).
Bench-checked 2026-12-11 (lifted): directions, gains, `/cmd_vel` → all six motors. Next: ground test of gains and steering trim.

## Safety chain

Layers, outermost first. Only the first is a real e-stop.

1. **Relay board (karr-safety-core)**: ch6 switch, RC loss, receiver failsafe and (default) micro-ROS agent loss drive
   RC-dependent relays to all-off, on the ESP32, within ~100 ms. ROS can read but never command relays.
   **(open)** Which relay physically cuts the 46 V motor bus or ODrive/RobStride enable is not wired/documented yet.
   Until it is, the e-stop does not stop the motors.
2. **Motor-side timeouts**: RobStride `can_timeout_ms` 200 (actuator stops without frames). ODrive: driver idles all
   axes on deactivate/error and if heartbeat or encoder is older than 200 ms; ODrive's own CAN watchdog (0.2 s) is fed by every
   `Set_Input_Vel`.
3. **karr_safety → karr_drive**: no relay board heartbeat/e-stop state, or e-stop engaged → drive_enable false,
   latched until `/karr_safety/reset`; karr_drive commands zero speed if the enable is false or older than 0.5 s.
   Lags a real stop by up to ~1 s (board publishes at 1 Hz).
4. **karr_drive**: speed/accel/turn limits; 0.5 s without `/cmd_vel` → ramp to stop at `max_decel`.
5. **Bring-up**: `activate:=false` keeps both hardware components inactive (feedback only, motors disabled);
   `wheels:=false` enables steering only.

Ask before running anything that enables or moves motors, or touches the robot network.

## Workspaces and deployment

```
Orin
  /opt/ros/jazzy
  ~/karr_ws        underlay, owned by us: this repo (src/karr_robot), micro-ROS agent (karr_ws.repos),
                   later sensor drivers (livox_ros_driver2, zed-ros2-wrapper, u-blox).
                   Set up with karr_bringup/scripts/setup_orin_sudo.sh + build_karr_ws.sh
  ~/ros2_ws        overlay for students: autonomy only, publishes /cmd_vel. Currently holds the ZED wrapper
Mac / laptops
  dev container (docker/compose.yaml), repo mounted at ~/ros2_ws/src/karr_robot
```

Students build only their overlay; the underlay changes rarely.

## Open items

- [x] Native SocketCAN (CANable2 on candleLight, gs_usb, `can_karr` up at boot via networkd).
- [ ] systemd unit for bring-up (CAN is up at boot; micro-ROS agent runs from robot.launch.py).
- [ ] Relay board ↔ Orin: `end0` is 192.168.0.4/24; router/switch being wired. Test e-stop → drive stop end to end.
- [ ] Wire and document the e-stop relay to motor power / enable.
- [x] ODrive: encoder calibration, torque constant, CAN watchdog, wheel directions, gains (bench). Still: ground test.
- [x] RobStride: zero, direction, gear 1:1, power-cycle behaviour, gains, end stops. Still: steering trim on the ground.
- [ ] karr-safety-core exists in three places at the same commit (45d068b): `Git/karr-safety-core`,
      `Git/uros_esp32_projects/karr-safety-core` (uncommitted edits in `src/`) and `~/karr-safety-core` on the
      Orin (uncommitted edits in docs/diagrams). Pick one, commit the edits there.
- [ ] Sensor drivers in ~/karr_ws: livox_ros_driver2, u-blox, ZED wrapper (cameras work at SDK level).
- [ ] Robot mass, wheel torque, steering speed (`urdf_prep/NOTES.md`).
- [ ] robot_localization (EKF: wheel odom + IMU + dual GPS) and Nav2: not started.
