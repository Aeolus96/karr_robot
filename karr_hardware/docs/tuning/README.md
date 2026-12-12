# Motor tuning on the bench

Two sweeps, both with the robot lifted. Plots are made by `tools/plot_sweep.py` and `tools/plot_steer_sweep.py`.

## Drive wheel velocity loop (ODrive S1)

Bench sweep on 2026-12-11, front-right wheel (ODrive node 1) lifted off the ground, Segway 350 W hub motor with
hall sensors, 46 V. Every run: start from standstill, step to the target speed, log speed and motor current at 100 Hz
for 6 s. 5 × 5 grid of `vel_gain` × `vel_integrator_gain`, at 0.35 turns/s (0.6 mph) and 0.6 turns/s (1 mph).

![heatmaps](sweep_heatmaps.png)

| Speed traces | |
|---|---|
| ![0.35 turns/s](sweep_traces_0.35.png) | ![0.6 turns/s](sweep_traces_0.6.png) |

### What the two knobs do

The ODrive velocity loop is a PI controller: torque = `vel_gain` × speed error + `vel_integrator_gain` × (speed error
added up over time).

- **`vel_gain` (P) is stiffness and damping.** Too low (0.25): the wheel hesitates, then overshoots 40–90 % and sloshes
  for seconds. Too high (4): it rattles around the target at low speed (±8–16 %), because the hall sensors only give
  90 steps per wheel turn and the speed estimate is coarse.
- **`vel_integrator_gain` (I) is how fast it gets there.** More integrator: time to 90 % drops from ~2 s to ~0.2 s,
  but overshoot rises unless `vel_gain` is high enough to damp it. Rule of thumb from this grid: integrator ≤ ~2 ×
  `vel_gain`. Low gain + high integrator oscillates (three runs were stopped by the 2× overspeed guard).
- **Slow is hard.** At 1 mph almost every setting above gain 0.5 is smooth (1.3–2 % ripple). At 0.6 mph the coarse
  hall signal shows. Below ~0.3 turns/s no setting is smooth.

### Choice

| `vel_gain` / `vel_integrator_gain` | t90 (0.6 / 1 mph) | overshoot | ripple (0.6 / 1 mph) | margin to rattle |
|---|---|---|---|---|
| 1.0 / 2.0 | 0.59 / 0.31 s | 8.5 / 4 % | 3.4 / 1.6 % | 4× gain |
| **2.0 / 2.0** (picked: same t90 at both speeds) | 0.17 / 0.16 s | 7 / 7 % | 3.9 / 1.4 % | 2× gain |

Each point is one run on a lifted wheel. On the ground the robot's mass adds inertia, which usually allows a stiffer
setting, so re-check on the ground before the final value goes into [config/odrive_s1.json](../../config/odrive_s1.json).

### Reproduce

Wheel off the ground, ROS stack stopped, someone at the power switch:

```bash
ros2 run karr_hardware odrive_sweep.py --node 1 --out /tmp/sweep          # ~8 min, gains restored afterwards
python3 karr_hardware/tools/plot_sweep.py /tmp/sweep out_dir/             # needs matplotlib
```

Data: [sweep_node1_summary.csv](sweep_node1_summary.csv) (t90 s, overshoot %, ripple % = 1σ after 3 s, iq_sd A).

### Rear wheels: disc brake drag

The rears need ~3 A (1.1–1.3 Nm) just to turn, and it varies once per revolution (current 2.4–3.9 A) because the
caliper mounting plate isn't parallel to the disc. Lifted, at 1 mph the speed swings ±16–20 % with 2.0 / 2.0. A
constant friction feed-forward of 1 Nm (`friction_torque` in the xacro) cuts time to 90 % from 0.7–2 s to
0.15–0.6 s but can't cancel the once-per-turn part. Open problem for students: learn the drag as a function of
wheel angle and feed it forward (the halls don't give absolute wheel angle, so it has to be relearned each start).

## Steering position loop (RobStride 02, MIT mode)

The RobStride runs the loop itself: torque = kp × (target − angle) + kd × (target speed − speed). The ROS driver
ramps the target at up to 1.5 rad/s (86°/s) and sends it at 100 Hz. Sweep on FL (id 14): 6 × 6 grid of kp × kd,
each run 0 → 29° → 0 at 86°/s, logged at 100 Hz.

![steering heatmaps](steer_sweep_heatmaps.png)

![steering traces](steer_sweep_traces.png)

- **kd (damping) is the smoothness knob.** 0.25 → 5 cuts jerkiness 4–8× at every kp.
- **kp (stiffness) sets how close it follows and holds.** Holding error 0.4° at kp 10, 0.14° at 150, 0.08° at 300.
- Every setting followed within 2.3°: steering on a lifted wheel is easy. On the ground the tyre scrub adds a lot
  of load, which is why we take the stiff end.
- **Picked kp 150 / kd 5** (kd 5 is the RS02 maximum): 0.6° lag, 0.14° holding error, smoothest motion. Through
  ROS, a 1 m-radius turn entry (0 → 43° in 1 s, set by `karr_drive`'s `max_curvature_rate`) tracked within 1.5°.

Reproduce (ROS stopped): `python3 tools/robstride_sweep.py --id 14 --kp 10 20 40 80 150 300 --kd 0.25 0.5 1 2 3.5 5`.
Data: [steer_sweep_fl_summary.csv](steer_sweep_fl_summary.csv) (degrees; lag RMS while ramping, roughness 1σ deg/s).
