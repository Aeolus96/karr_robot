# RobStride 02 steering setup over CAN only

Step-by-step zero, direction, gearing and limits for the two front steering actuators, with no Windows GUI.
Everything runs on the Orin with `tools/robstride_tool.py` (python-can) on `can_karr`. With the CANable2 still on
slcan firmware, add `--bus slcan --channel /dev/ttyACM0`.

| | FL | FR |
|---|---|---|
| CAN id | 14 | 11 |
| Host id | 0xFD (253) | 0xFD |
| Joint | `fl_steering` | `fr_steering` |

Ground rules:

- Stop ROS first (`ros2_control_node` / `robot.launch.py`). One program per motor.
- Only `jog` enables the motor. `info`, `watch`, `read`, `write`, `zero`, `save`, `stop` leave it disabled.
- Do steps 1 to 4 with the actuator **off the steering linkage** if you can (it isn't attached yet: good time).
- Angles below are **actuator output** radians unless they say "steering".

```bash
source ~/karr_ws/install/setup.bash
T="ros2 run karr_hardware robstride_tool.py"
```

## 1. Check both actuators answer

```bash
$T --id 11 info
$T --id 14 info
```

Expect `mode reset (disabled)`, `faults none`, `run_mode 0`, `vbus` about 46 V. Checked 2026-12-09: both answer,
`limit_torque 17`, `limit_cur 27`, `limit_spd 20`, `can_timeout 0` (no watchdog), positions not zeroed
(11 at +114°, 14 at +146°).

`faults uncalibrated` means the motor's own encoder calibration is missing; that needs RobStride's calibration
command or GUI, not this guide.

## 2. Direction: which way is positive?

The robot convention (REP-103) is **steering positive = wheel turns left (counter-clockwise seen from above)**.

```bash
$T --id 14 watch      # Ctrl-C to stop
```

Turn the output (or the wheel, once attached) a little counter-clockwise seen from above.

- Number goes up: `direction 1` for that joint.
- Number goes down: `direction -1`.

The two sides can differ if the actuators are mounted mirrored. Record it in
`karr_hardware/urdf/karr_hardware.ros2_control.xacro` (`steers` property).

## 3. Gear ratio between actuator and steering axis

Skip if the actuator drives the steering axis directly (`gear 1.0`). Otherwise, with the linkage attached and the
actuator disabled:

1. `watch`, note the reading A with the wheel straight.
2. Turn the wheel exactly 90° (square against the frame), note B.
3. `gear = |B - A| / 1.5708`.

K.A.R.R.: the RobStride output is the steering axle (1:1), so `gear 1.0`. (In MIT mode the actuator range is ±4π
rad, so any gear up to 4.3 would still cover the ±165° travel.)

## 4. Zero = wheel straight ahead (repeat whenever the steering needs re-centring)

Stop the ROS stack first, then:

```bash
ros2 run karr_hardware robstride_tool.py --id 14 --id 11 center
```

Both motors are disabled and their angles update live. Turn each wheel straight ahead by hand (a straightedge across
both front tyres, or a string line from the rear wheel; toe matters more than the absolute angle), press Enter, and
both zeros are set at once. `q` + Enter cancels without changing anything.

Leave `offset 0.0` in the xacro. (To keep a motor's factory zero instead, put its straight-ahead reading in
`offset`, in steering radians with the sign of step 2.)

First zero: 2026-12-09, by eye.

## 5. Does the zero survive a power cycle?

Tested 2026-12-09 with `robstride_tool.py --id 14 --id 11 powertest` (guided, motors disabled, you switch the power):

| Turned by hand while off | Reading changed by |
|---|---|
| 0 | 0.0 deg |
| ~+20 deg | +31 / +27 deg (hand estimate was low) |
| ~+90 deg | +87 / +88 deg |
| +360 deg | +3 / +6 deg (the whole turn is forgotten) |

So the zero is stored, and the output encoder is **absolute over one turn**: after power-up the motor reports
[0, 360) deg and whole turns are lost. The steering only travels ~330 deg (hard stops ~±165 deg), so one turn is
enough: the driver and the tool map the reading into [-180, 180) deg while the motor is disabled
(`single_turn` joint parameter, default true). No homing needed at power-up, as long as the zero is right.

## 6. First move (motor enabled: ask before you run this)

With the actuator free or the wheels off the ground:

```bash
$T --id 14 --kp 10 --kd 0.5 --speed 0.3 jog 0.2     # +0.2 rad, slow and soft
$T --id 14 --kp 10 --kd 0.5 --speed 0.3 jog 0.0
```

`jog` sets a 0.5 s CAN watchdog on the motor, slews the target at `--speed`, holds for `--hold` seconds, then
disables. It refuses targets beyond ±170° (`--limit`). Check that +0.2 turns the wheel **left**. Raise `--kp`
(stiffer) only once it moves the right way; the steering joint now runs `kp 150`, `kd 5.0` (bench sweep in tuning/).

## 7. Limits

There are no position limits inside the actuator in this protocol. The layers are:

| Layer | Where | Value |
|---|---|---|
| Hard stop | mechanical, measured with `findstop` (2026-12-11) | FR +161.3° / −160.2°, FL +162.9° / −161.5° |
| Activation check | `RobstrideSystem` refuses to enable if the wheel reads outside the command range + 0.05 rad | |
| Command range | xacro `command_interface` min/max, clamped every cycle | ±135° steering |
| Kinematics | `karr_drive` `steering_limit`: flips the wheel and reverses past 90° | ±90° |
| Slew rate | xacro `max_velocity` | 1.5 rad/s steering |
| Stiffness | xacro `kp` / `kd` (actuator side), from the bench sweep in [tuning/](tuning/README.md) | 150 / 5.0 |
| Watchdog | xacro `can_timeout_ms`, written to param 0x7028 on enable | 200 ms |

Measure the hard stops (ROS stopped; the wheel creeps out at 8.6°/s on a weak spring and stops when it trails the
target by 3°, then returns). A stiff new bearing can stall the weak spring early (FL did at +52° with kp 10), so
raise `--stop-kp` until both sides land at the real stop:

```bash
$T --id 14 --stop-kp 30 findstop +1      # left;  -1 = right
```

Optional: lower `limit_cur` (0x7018, A) so a jammed wheel can't push hard. It applies to the actuator's own
current loop:

```bash
$T --id 14 write limit_cur 10      # RAM; add `save` to keep it
```

## Reference: what the tool sends

29-bit id = type << 24 | area << 8 | motor id. Area is the host id (0xFD) except MIT frames, where it carries the
torque feed-forward.

| Type | Frame | Data |
|---|---|---|
| 1 | MIT control | pos, vel, kp, kd as big-endian u16 over ±4π, ±44, 0..500, 0..5 |
| 2 | feedback (from motor) | pos, vel, torque u16 + temp ×10; id bits 16-21 faults, 22-23 mode |
| 3 | enable | zeros |
| 4 | stop | byte 0 = 1 clears faults |
| 6 | set zero | byte 0 = 1 |
| 17 / 18 | read / write parameter | index LE in bytes 0-1, value LE in bytes 4-7 |
| 22 | save to flash | 01 02 … 08 |
