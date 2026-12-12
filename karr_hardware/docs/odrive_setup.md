# ODrive S1 drive wheels: config and calibration over CAN

Four ODrive S1 (hw 5.2.0, fw 0.6.12) on `can_karr`, CANSimple node ids FR 1, BR 2, BL 3, FL 4. Motors: Segway hub
motors with hall sensors, 15 pole pairs, direct drive, wheel ⌀ 9.75" (1 mph ≈ 0.575 turns/s). Everything here
goes over CAN with `tools/odrive_tool.py`; no USB or odrivetool needed.

**Before anything that draws power:** wheels off the ground, ROS stack stopped (`odrive_tool` and `ros2_control`
both command the same nodes), someone at the power switch.

```bash
cd ~/karr_ws/src/karr_robot/karr_hardware
T="python3 tools/odrive_tool.py --node 1"
```

`odrive_tool` reads and writes any ODrive property by name through CANSimple's endpoint access (`RxSdo` / `TxSdo`).
It downloads `flat_endpoints.json` for the exact firmware/hardware version the node reports (cached in
`~/.cache/odrive/`), so it keeps working after a firmware update.

## Power system and why the config looks like it does

[config/odrive_s1.json](../config/odrive_s1.json) is the shared config. Each corner has its own 400 W PSU set to
46 V and a star ground.

| Setting | Value | Why |
|---|---|---|
| `dc_bus_undervoltage/overvoltage_trip_level` | 43 / 49 V | ±3 V around the PSU: trips before the PSU sees anything unusual |
| `dc_max_positive_current` | 7.75 A | 400 W / 46 V ≈ 8.7 A, with margin |
| `dc_max_negative_current` | −0.01 A | no current back into the PSU; regen goes to the brake resistor |
| `brake_resistor0.enable` | true | 2 Ω 50 W on FR, BR, FL; 5 Ω 100 W on BL (resistance stays per node) |
| `motor.torque_constant` | 0.3938 Nm/A | the value that worked on the LTU schoolbus with the same motors |
| `motor.calibration_current` | 10 A | 5 A gives `UNBALANCED_PHASES` on these motors (current too small to measure) |
| `motor.current_soft_max` | 7 A | ≈ 2.8 Nm continuous at the wheel |
| `vel_gain` / `vel_integrator_gain` | 2.0 / 2.0 | bench sweep, see [tuning/](tuning/README.md) |
| `watchdog_timeout` | 0.2 s | ros2_control feeds it every cycle with `Set_Input_Vel` |
| encoder / heartbeat CAN rate | 10 ms | 100 Hz feedback for odometry |

The front corners also have a separate regen clamp upstream (shared bus with the RobStrides); the rears have disc
brakes, which drag ~1.1–1.3 Nm (handled in the ROS driver with `friction_torque`, see the karr_hardware README).

## Per-node procedure (about 2 min per wheel)

```bash
$T status                                    # read-only: state, errors, vbus, calibration flags
$T apply config/odrive_s1.json --save        # IDLE only; prints old -> new, '*' = changed; reboots to save
$T calibrate motor                           # R and L at 10 A: wheel twitches, buzzes ~2 s
$T calibrate hall_polarity                   # wheel turns slowly ~1 turn
$T calibrate hall_phase                      # wheel turns slowly forward and back
$T apply config/odrive_s1.json --save        # saves the calibration (and re-checks the config)
$T status | grep -E "_valid|edges_calibrated|polarity_calibrated"   # all True
$T spin 0.35 --time 5                        # closed loop 0.35 turns/s, prints steady speed; note the direction
```

`calibrate` clears errors first, feeds the watchdog while it runs, sends `IDLE` on Ctrl+C, and raises
`current_soft_max` above the calibration current for the duration (the ODrive refuses otherwise) and puts it back.

Bench results 2026-12-11:

| Node | Wheel | R | L | Spin 0.35 turns/s | +turns/s drives |
|---|---|---|---|---|---|
| 1 | FR | 0.085 Ω | 164 µH | ±4 % | forward |
| 4 | FL | 0.092 Ω | 165 µH | ±4 % | backward (`direction -1`) |
| 2 | BR | 0.079 Ω | 177 µH | rough, 2.8 A drag (disc brake) | forward |
| 3 | BL | 0.081 Ω | 166 µH | rough, 3.4 A drag (disc brake) | forward |

## When something fails

| Symptom | Cause / fix |
|---|---|
| `UNBALANCED_PHASES` on motor calibration | calibration current too low for these motors: use 10 A (config) |
| procedure result 16 | calibration current above `current_soft_max`: the tool handles it; by hand, raise soft max first |
| `ILLEGAL_HALL_STATE`, `hall_encoder0.raw_hall_state` reads 0 or 7 | hall plug loose or no 5 V (BL had this): reseat at both ends, turn the wheel by hand and watch `raw_hall_state` step through 1–6 |
| `WATCHDOG_TIMER_EXPIRED` in the error list after IDLE | harmless leftover from the last closed-loop run; cleared on the next activate |
| speed wanders ±25 % on a rear wheel | brake drag varies once per revolution (caliper plate not parallel); stiffer gains + `friction_torque` help, a position-based map would fix it |
