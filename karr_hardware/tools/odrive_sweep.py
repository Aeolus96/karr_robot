#!/usr/bin/env python3
"""Velocity-loop tuning sweep for one ODrive (wheel off the ground!). MOVES THE WHEEL.

For every (vel_gain, vel_integrator_gain) pair and speed: step from standstill to the speed, log 100 Hz
encoder + current for --time seconds (odrive_tool.py spin --log), idle, next. Gains are set in RAM only and put
back to their starting values at the end (nothing is saved). Then summarise:
  t90        time to reach 90 % of the target (s)
  overshoot  peak above target (% of target)
  ripple     std dev of speed after --settle s (% of target): smoothness
  iq_sd      std dev of motor current after settle (A)

  odrive_sweep.py --node 1 --gains 0.25 0.5 1 2 4 --integrators 0.5 1 2 4 8 --speeds 0.35 0.6 --out /tmp/sweep
"""
import argparse
import csv
import glob
import itertools
import os
import statistics as st
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def tool(node, *args):
    return subprocess.run([sys.executable, os.path.join(HERE, 'odrive_tool.py'), '--node', str(node), *map(str, args)],
                          capture_output=True, text=True)


def metrics(path, target, settle):
    rows = list(csv.DictReader(open(path)))
    if len(rows) < 20:
        return None
    t = [float(r['t']) for r in rows]
    v = [float(r['vel_turns_s']) for r in rows]
    iq = [float(r['iq_meas_A']) for r in rows]
    t90 = next((a for a, b in zip(t, v) if b >= 0.9 * target), float('nan'))
    late = [(b, c) for a, b, c in zip(t, v, iq) if a >= settle]
    if len(late) < 10:
        return None
    lv = [b for b, _ in late]
    return dict(t90=t90, overshoot=max(0.0, (max(v) - target) / target * 100), ripple=st.pstdev(lv) / target * 100,
                mean=st.mean(lv), iq_sd=st.pstdev([c for _, c in late]), complete=t[-1] >= settle + 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--node', type=int, required=True)
    ap.add_argument('--gains', type=float, nargs='+', default=[0.25, 0.5, 1, 2, 4])
    ap.add_argument('--integrators', type=float, nargs='+', default=[0.5, 1, 2, 4, 8])
    ap.add_argument('--speeds', type=float, nargs='+', default=[0.35, 0.6])
    ap.add_argument('--time', type=float, default=6.0)
    ap.add_argument('--settle', type=float, default=3.0)
    ap.add_argument('--out', default='/tmp/odrive_sweep')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    g0 = tool(a.node, 'dump', 'axis0.controller.config.vel_gain', 'axis0.controller.config.vel_integrator_gain').stdout
    print(g0.strip())
    orig = dict(l.split()[:2] for l in g0.splitlines() if l.strip().startswith('axis0.'))
    summary = []
    try:
        for g, i, s in itertools.product(a.gains, a.integrators, a.speeds):
            name = f'g{g:g}_i{i:g}_v{s:g}'
            path = os.path.join(a.out, name + '.csv')
            tool(a.node, 'set', 'axis0.controller.config.vel_gain', g, 'axis0.controller.config.vel_integrator_gain', i)
            tool(a.node, 'clear')
            r = tool(a.node, 'spin', s, '--time', a.time, '--log', path)
            m = metrics(path, s, a.settle) if os.path.exists(path) else None
            note = 'aborted' if 'aborted' in r.stdout else ('error' if 'error:' in r.stdout else '')
            row = dict(gain=g, integrator=i, speed=s, note=note, **(m or {}))
            summary.append(row)
            print(f'{name:<20} ' + (f't90 {m["t90"]:5.2f} s  overshoot {m["overshoot"]:5.1f} %  ripple {m["ripple"]:5.1f} %'
                                    f'  iq_sd {m["iq_sd"]:.2f} A' if m else 'no data') + f'  {note}', flush=True)
    finally:
        tool(a.node, 'idle')
        restore = [x for kv in orig.items() for x in kv]
        if restore:
            print(tool(a.node, 'set', *restore).stdout.strip())   # back to the starting (saved) gains, in RAM
    keys = ['gain', 'integrator', 'speed', 't90', 'overshoot', 'ripple', 'mean', 'iq_sd', 'complete', 'note']
    with open(os.path.join(a.out, 'summary.csv'), 'w') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        for r in summary:
            w.writerow({k: r.get(k, '') for k in keys})
    print('summary:', os.path.join(a.out, 'summary.csv'))


if __name__ == '__main__':
    main()
