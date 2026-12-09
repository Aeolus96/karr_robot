# karr_bringup

Starts the real K.A.R.R. drive on the Orin: description with the CAN hardware (`karr_hardware`), `ros2_control_node`,
controllers and `karr_drive`. Same graph as the sim above `/cmd_vel` and `/joint_states`.

```bash
ros2 launch karr_bringup robot.launch.py                  # motors enabled (hold still until cmd_vel arrives)
ros2 launch karr_bringup robot.launch.py activate:=false  # motors disabled, joint_states / TF / odometry live
ros2 launch karr_bringup robot.launch.py can_interface:=can0 steering_mode:=front
```

| File | What |
|---|---|
| `urdf/karr_robot.urdf.xacro` | `karr.urdf` + `karr_hardware_ros2_control` (front steering only this year) |
| `config/controllers_robot.yaml` | Loaded after `karr_control/config/controllers.yaml`: steering joints `fl, fr` |
| `config/drive_robot.yaml` | Loaded after `karr_control/config/drive.yaml`: `steered_modules: [fl, fr]` |
| `launch/robot.launch.py` | robot_state_publisher, ros2_control_node, spawners, joint_state_publisher (rear steering = 0), karr_drive |
| `scripts/setup_orin_sudo.sh` | Root setup (first time and after apt upgrades): ros2_control, CAN naming, ZED Link driver |
| `scripts/build_karr_ws.sh` | Clone + build the `~/karr_ws` underlay |
| `system/` | CANable2 (candleLight) → `can_karr` at 1 Mbit/s: udev rule + systemd-networkd file |

When the rear steering motors arrive: add them to the xacro `steers` property and `steered_modules`, and delete
the overrides in both config files.

## Workspaces on the Orin

```
/opt/ros/jazzy          ROS
~/karr_ws  (underlay)   karr_robot: description, control, hardware, bringup; later sensor drivers, micro-ROS agent
~/ros2_ws  (overlay)    students' packages; build after sourcing ~/karr_ws/install/setup.bash
```
