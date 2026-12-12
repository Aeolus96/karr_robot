# karr_hardware

ros2_control hardware components for the real K.A.R.R. They expose the same joints and interfaces as the Gazebo
plugin, so `controllers.yaml`, `karr_drive`, odometry and everything above `/cmd_vel` are identical in sim and on the
robot. The sim/real split is the hardware plugin, not `/cmd_vel`.

```
/cmd_vel ─► karr_drive ─► /wheel_controller/commands ───► wheel_controller ────┐
                     └──► /steering_controller/commands ► steering_controller ─┤ controller_manager (100 Hz)
                                                                               ├► karr_drive_hw     ODriveSystem     ─┐
/joint_states ◄─ joint_state_publisher ◄─ /hw/joint_states ◄─ joint_state_broadcaster                              ├► can_karr
   (adds bl/br_steering = 0)                                                   └► karr_steering_hw  RobstrideSystem  ─┘  1 Mbit/s
```

| Component | Plugin | Devices | Command | State |
|---|---|---|---|---|
| `karr_drive_hw` | `karr_hardware/ODriveSystem` | ODrive S1 fw 0.6.12, CANSimple nodes 1-4 | `velocity` rad/s | `position`, `velocity`, `effort`, `axis_error`, `axis_state` |
| `karr_steering_hw` | `karr_hardware/RobstrideSystem` | RobStride 02, private protocol ids 11, 14 | `position` rad | `position`, `velocity`, `effort`, `fault`, `mode`, `temperature` |

The extra state interfaces (errors, temperature) show up in `/dynamic_joint_states`.

Robot description and launch: `karr_bringup` (`ros2 launch karr_bringup robot.launch.py`).
Joint parameters: [urdf/karr_hardware.ros2_control.xacro](urdf/karr_hardware.ros2_control.xacro).

## Behaviour

**ODriveSystem.** Configure: opens the socket and waits 0.5 s for a heartbeat and encoder message from every node
(fails if one is missing). Activate: clear errors, `VELOCITY_CONTROL` + `PASSTHROUGH` (karr_drive already limits
acceleration), `CLOSED_LOOP_CONTROL`, waits up to 2 s for all four. Every cycle sends `Set_Input_Vel`, which also
feeds the ODrive watchdog. Any axis error, an axis leaving closed loop, or 200 ms without heartbeat/encoder returns
an error: controller_manager deactivates the component and all axes go to `IDLE`. Units: turns × 2π, times
`direction` (FL is the only wheel whose +turns/s drives backwards). The Segway hub motors drive the wheels directly
(ratio 1). Optional per-wheel `friction_torque` (Nm) goes out as the `Set_Input_Vel` torque feed-forward in the
commanded direction (off below `friction_deadband` rad/s); the rears use 1 Nm against disc-brake drag.

**RobstrideSystem.** Configure: pings every actuator with a stop frame (harmless; it answers with its position).
While inactive it keeps pinging at 20 Hz so TF shows the wheel angles with the motors disabled. Activate: clear
faults, refuse if a wheel reads outside the command range (zero not set), `run_mode = 0` (MIT), CAN watchdog
`can_timeout_ms`, enable, start from the current angle. Every cycle sends an MIT frame with the target slewed at
`max_velocity` plus a velocity feed-forward. Fault bits, leaving run mode, or 200 ms without feedback return an error
and the actuators are disabled.

Both share one interface; each opens its own raw socket and ignores the other's frames (ODrive uses 11-bit ids,
RobStride 29-bit).

## CAN interface

Both components need SocketCAN on `can_karr` (1 Mbit/s). The adapter is a CANable2 (RH02 Pro) on **candleLight
firmware**, driven by the kernel's in-tree `gs_usb` (survives apt upgrades). A udev rule names it `can_karr` and
systemd-networkd brings it up at 1 Mbit/s with bus-off restart (`karr_bringup/system/`, installed by
`setup_orin_sudo.sh`). Check: `ip -br link show can_karr` (UP), `candump can_karr`.

Reflashing (only if ever needed): boot DIP switch on, plug in (only the power LED lights),
`sudo dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D canable2_fw-ba6b1dd.bin`
(from canable.io/builds/canable2/candlelight/), switch off, replug.

Later option: the Orin's onboard `mttcan` (can0/can1) with a 3.3 V transceiver. No USB, two buses (could split
ODrives and RobStrides). Pass `can_interface:=can0`.

## Bring-up order (first time on the robot)

1. `setup_orin_sudo.sh` (root), `build_karr_ws.sh` (user).
2. `candump can_karr` shows ODrive heartbeats on 0x701, 0x721, 0x741, 0x761 (nodes 1-4, cmd 0x01).
3. RobStride zero, direction and gearing: [docs/robstride_setup.md](docs/robstride_setup.md). Fill in the xacro.
4. ODrive config + calibration over CAN, one node at a time, wheels lifted: [docs/odrive_setup.md](docs/odrive_setup.md).
   Then check `direction` per wheel with the robot on blocks.
5. Motors disabled, feedback only: `ros2 launch karr_bringup robot.launch.py activate:=false`.
   `ros2 topic echo /joint_states`, rviz: wheels and steering follow hand movement.
6. Robot on blocks, e-stop in hand: `ros2 launch karr_bringup robot.launch.py`, then teleop at low speed.
7. Steering trim on the ground: `ros2 run karr_control steering_trim.py` while driving straight (see karr_control).

## Testing without the robot

`tools/fake_can_devices.py` emulates the four ODrives and two RobStrides on a `vcan`. Needs a Linux kernel with CAN
(the Orin, a Linux laptop; not Docker Desktop on macOS, whose VM has no CAN support):

```bash
sudo modprobe vcan && sudo ip link add can_test type vcan && sudo ip link set can_test up
ros2 run karr_hardware fake_can_devices.py --interface can_test
ros2 launch karr_bringup robot.launch.py can_interface:=can_test
```

Protocol encoding is unit tested (`colcon test --packages-select karr_hardware`).

## Tools

| Tool | What |
|---|---|
| `tools/robstride_tool.py` | RobStride info, watch, read/write params, steering centring (`center`), zero, save, jog (`--back --log`), end-stop search (`findstop`) (see docs/robstride_setup.md) |
| `tools/robstride_sweep.py` | Steering kp × kd sweep (ramp out and back, scores lag / roughness / holding error) |
| `tools/odrive_tool.py` | ODrive status, dump, apply config, calibrate, spin test over CAN (see docs/odrive_setup.md) |
| `tools/odrive_sweep.py` | Wheel velocity-loop gain sweep |
| `tools/plot_sweep.py`, `tools/plot_steer_sweep.py` | Plots for the two sweeps ([docs/tuning](docs/tuning/README.md)) |
| `tools/fake_can_devices.py` | Fake ODrives + RobStrides for testing on a vcan |
