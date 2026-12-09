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
`direction` (left and right wheels are mirrored). The Segway hub motors drive the wheels directly (ratio 1).

**RobstrideSystem.** Configure: pings every actuator with a stop frame (harmless; it answers with its position).
While inactive it keeps pinging at 20 Hz so TF shows the wheel angles with the motors disabled. Activate: clear
faults, refuse if a wheel reads outside the command range (zero not set), `run_mode = 0` (MIT), CAN watchdog
`can_timeout_ms`, enable, start from the current angle. Every cycle sends an MIT frame with the target slewed at
`max_velocity` plus a velocity feed-forward. Fault bits, leaving run mode, or 200 ms without feedback return an error
and the actuators are disabled.

Both share one interface; each opens its own raw socket and ignores the other's frames (ODrive uses 11-bit ids,
RobStride 29-bit).

## CAN interface

Both components need SocketCAN. The CANable2 runs slcan firmware and the Orin kernel (6.8.12-1021-tegra) has neither
`slcan` nor `gs_usb`, so there are three ways to get `can_karr`:

| Option | Work | Notes |
|---|---|---|
| **A. Bridge (now)** | `sudo bash karr_bringup/scripts/setup_orin_sudo.sh`, then `sudo systemctl enable --now karr-can-bridge` | `tools/slcan_vcan_bridge.py` copies frames between the CANable2 and a `vcan`. No reboot, no reflash. Extra latency of a Python hop; sends never fail even if the bus is down (feedback timeouts still catch it). Fine for bring-up. |
| **B. candleLight + gs_usb** | Flash the CANable2 with candleLight firmware (DFU, boot jumper), boot the pending 6.8.12-1029 kernel | That kernel (installed by today's `apt upgrade`, not booted yet) ships `gs_usb.ko`. Check the ZED Link driver first: Stereolabs modules exist only for 1021. |
| **C. Onboard mttcan** | 3.3 V CAN transceiver (e.g. SN65HVD230) on the Orin's CAN0 pins, `ip link set can0 type can bitrate 1000000` | Native, no USB, two buses available (could split ODrives and RobStrides). Best long term. Pin mux check needed. |

Whatever the option, name it `can_karr` (or pass `can_interface:=can0`).

## Bring-up order (first time on the robot)

1. `setup_orin_sudo.sh` (root) and `build_karr_ws.sh` (user). Start the CAN bridge.
2. `candump can_karr` shows ODrive heartbeats on 0x701, 0x721, 0x741, 0x761 (nodes 1-4, cmd 0x01).
3. RobStride zero, direction and gearing: [docs/robstride_setup.md](docs/robstride_setup.md). Fill in the xacro.
4. ODrive motor calibration (separate step, motors attached): set `torque_constant = 8.27 / Kv` and run
   `FULL_CALIBRATION_SEQUENCE` per ODrive. Then check `direction` per wheel with the robot on blocks.
5. Motors disabled, feedback only: `ros2 launch karr_bringup robot.launch.py activate:=false`.
   `ros2 topic echo /joint_states`, rviz: wheels and steering follow hand movement.
6. Robot on blocks, e-stop in hand: `ros2 launch karr_bringup robot.launch.py`, then teleop at low speed.
7. Lower the ODrive `watchdog_timeout` from 2.0 s to about 0.2 s once this runs reliably.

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
| `tools/robstride_tool.py` | RobStride info, watch, read/write params, zero, save, jog (see docs/robstride_setup.md) |
| `tools/slcan_vcan_bridge.py` | Interim CANable2 (slcan) to vcan bridge |
| `tools/fake_can_devices.py` | Fake ODrives + RobStrides for testing on a vcan |
