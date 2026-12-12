#!/usr/bin/env python3
"""Steering (RobStride MIT mode) kp x kd sweep: ramp to a target and back, log, score.

Run with the ROS stack stopped, steering free to move, someone at the power switch:

  python3 robstride_sweep.py --id 14 --out /tmp/steer_sweep
  python3 robstride_sweep.py --id 14 --kp 40 80 --kd 1 2 --target 0.5 --speed 1.5

Each run: robstride_tool.py jog TARGET --back at --speed rad/s, holding --hold s at each end, logged at 100 Hz.
Scores per run (summary.csv), all in degrees:
  lag      RMS of (target - position) while the target ramps: how far the wheel trails the command
  over     largest overshoot past the end point after the ramp stops
  settle   s from the end of the ramp until within 0.5 deg and staying there
  ss_err   mean |error| over the last half of the hold: stiffness against friction
  rough    1 sigma of (speed - commanded speed) while ramping, deg/s: jerkiness / stick-slip
"""
import argparse
import csv
import math
import os
import statistics as st
import subprocess
import sys

TOOL = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'robstride_tool.py')


def score(path, speed, hold):
    rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(path))]
    if len(rows) < 20:
        return None
    deg = math.degrees
    t = [r['t'] for r in rows]
    tgt = [r['target'] for r in rows]
    pos = [r['pos'] for r in rows]
    vel = [r['vel'] for r in rows]
    ramp = [i for i in range(1, len(rows)) if abs(tgt[i] - tgt[i - 1]) > 1e-6]
    if not ramp:
        return None
    # first leg only (start -> target); the way back is the mirror image
    first_end = next((i for i in range(ramp[0], len(rows)) if abs(tgt[i] - tgt[i - 1]) < 1e-6), ramp[-1])
    leg = [i for i in ramp if i < first_end]
    lag = math.sqrt(st.mean([(tgt[i] - pos[i]) ** 2 for i in leg]))
    goal, start = tgt[first_end], tgt[0]
    sign = 1.0 if goal > start else -1.0
    hold_idx = [i for i in range(first_end, len(rows)) if t[i] - t[first_end] <= hold and abs(tgt[i] - goal) < 1e-6]
    over = max([sign * (pos[i] - goal) for i in hold_idx] + [0.0])
    settle = next((t[i] - t[first_end] for i in hold_idx
                   if all(abs(pos[j] - goal) < math.radians(0.5) for j in hold_idx if j >= i)), float('nan'))
    tail = [i for i in hold_idx if t[i] - t[first_end] > hold / 2]
    ss = st.mean([abs(pos[i] - goal) for i in tail]) if tail else float('nan')
    vcmd = sign * speed
    rough = st.pstdev([vel[i] - vcmd for i in leg[len(leg) // 5:]]) if len(leg) > 10 else float('nan')
    return dict(lag=deg(lag), over=deg(over), settle=settle, ss_err=deg(ss), rough=deg(rough))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--id', type=int, required=True)
    ap.add_argument('--channel', default='can_karr')
    ap.add_argument('--kp', type=float, nargs='+', default=[20, 40, 80, 150])
    ap.add_argument('--kd', type=float, nargs='+', default=[0.5, 1, 2, 4])
    ap.add_argument('--target', type=float, default=0.5, help='steering angle to visit, rad (0 = centre); returns to the start after')
    ap.add_argument('--speed', type=float, default=1.5, help='rad/s ramp (the ROS driver max_velocity)')
    ap.add_argument('--hold', type=float, default=1.0)
    ap.add_argument('--out', default='/tmp/steer_sweep')
    a = ap.parse_args()
    if abs(a.target) > 1.2:
        sys.exit('keep --target within +-1.2 rad')
    os.makedirs(a.out, exist_ok=True)
    out = []
    for kp in a.kp:
        for kd in a.kd:
            log = os.path.join(a.out, f'id{a.id}_kp{kp:g}_kd{kd:g}.csv')
            cmd = [sys.executable, TOOL, '--channel', a.channel, '--id', str(a.id), '--kp', str(kp), '--kd', str(kd),
                   '--speed', str(a.speed), '--hold', str(a.hold), '--limit', '1.4', '--back', '--log', log,
                   'jog', str(a.target)]
            r = subprocess.run(cmd, capture_output=True, text=True)
            if r.returncode != 0:
                print(f'kp {kp:g} kd {kd:g}: tool failed:\n{r.stdout[-400:]}{r.stderr[-400:]}')
                sys.exit(1)
            s = score(log, a.speed, a.hold)
            if s is None:
                print(f'kp {kp:g} kd {kd:g}: no data')
                continue
            s.update(kp=kp, kd=kd)
            out.append(s)
            print(f"kp {kp:5g} kd {kd:4g}:  lag {s['lag']:5.2f}  over {s['over']:5.2f}  settle {s['settle']:5.2f} s"
                  f"  ss_err {s['ss_err']:5.2f}  rough {s['rough']:6.1f} deg/s", flush=True)
    with open(os.path.join(a.out, 'summary.csv'), 'w') as f:
        w = csv.DictWriter(f, fieldnames=['kp', 'kd', 'lag', 'over', 'settle', 'ss_err', 'rough'])
        w.writeheader()
        w.writerows(out)


if __name__ == '__main__':
    main()
