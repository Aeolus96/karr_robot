#!/usr/bin/env python3
"""Plot a robstride_sweep.py folder: heatmaps (lag, roughness, holding error) + position traces."""
import csv, os, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

src, out, mid = sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else '14'
plt.rcParams.update({'font.family': 'Helvetica Neue', 'font.size': 9, 'axes.edgecolor': '#2b2b2b',
                     'axes.linewidth': 0.8, 'figure.facecolor': '#efece6', 'axes.facecolor': '#efece6',
                     'savefig.facecolor': '#efece6'})
INK, ACC = '#2b2b2b', '#e8542f'
rows = list(csv.DictReader(open(os.path.join(src, 'summary.csv'))))
kps = sorted({float(r['kp']) for r in rows}); kds = sorted({float(r['kd']) for r in rows})
CUR, NEW = (30.0, 1.0), (150.0, 5.0)

def grid(key):
    a = np.full((len(kps), len(kds)), np.nan)
    for r in rows:
        a[kps.index(float(r['kp'])), kds.index(float(r['kd']))] = float(r[key])
    return a

metrics = [('lag', 'lag behind the command  [deg RMS]', 'lower = follows closer', 'Greys'),
           ('rough', 'roughness while moving  [deg/s, 1σ]', 'lower = smoother', 'Blues'),
           ('ss_err', 'holding error  [deg]', 'lower = stiffer', 'Oranges')]
fig, axes = plt.subplots(1, 3, figsize=(12, 4.2), constrained_layout=True)
for ax, (k, title, hint, cmap) in zip(axes, metrics):
    a = grid(k); vmax = np.nanmax(a)
    ax.imshow(a, cmap=cmap, origin='lower', vmin=0, vmax=vmax, aspect='auto')
    for (y, x), v in np.ndenumerate(a):
        ax.text(x, y, f'{v:.2f}' if v < 10 else f'{v:.0f}', ha='center', va='center',
                color=INK if v < 0.6 * vmax else 'white', fontsize=9)
    for (gp, gd), ls in ((NEW, '-'),):
        if gp in kps and gd in kds:
            ax.add_patch(plt.Rectangle((kds.index(gd) - 0.5, kps.index(gp) - 0.5), 1, 1, fill=False, ec=ACC, lw=2.2, ls=ls))
    ax.set_xticks(range(len(kds)), [f'{d:g}' for d in kds]); ax.set_yticks(range(len(kps)), [f'{p:g}' for p in kps])
    ax.set_xlabel('kd  [Nm·s/rad]'); ax.set_ylabel('kp  [Nm/rad]')
    ax.set_title(f'{title}\n{hint}', loc='left', fontsize=9, color=INK)
fig.suptitle(f'RobStride 02 steering id {mid} (lifted) · ramp 0 to 29° at 86°/s and back · orange box = proposed',
             x=0.01, ha='left', fontsize=11, color=INK)
fig.savefig(os.path.join(out, 'steer_sweep_heatmaps.png'), dpi=160)

pick = [(10, 0.25), (30 if 30 in kps else 20, 1), (80, 2), (150, 5), (300, 0.5), (300, 5)]
fig, axes = plt.subplots(2, 3, figsize=(12, 5.6), sharex=True, sharey=True, constrained_layout=True)
for ax, (p, d) in zip(axes.flat, pick):
    f = os.path.join(src, f'id{mid}_kp{p:g}_kd{d:g}.csv')
    if not os.path.exists(f):
        ax.set_visible(False); continue
    r = list(csv.DictReader(open(f)))
    t = np.array([float(x['t']) for x in r]); tg = np.degrees([float(x['target']) for x in r])
    ps = np.degrees([float(x['pos']) for x in r])
    ax.plot(t, tg, color=ACC, lw=1.2); ax.plot(t, ps, color=INK, lw=0.9)
    ax.set_title(f'kp {p:g}, kd {d:g}', loc='left', fontsize=9,
                 color=ACC if (p, d) == NEW else INK)
    ax.set_xlabel('s'); ax.set_ylabel('deg')
    ins = ax.inset_axes([0.55, 0.12, 0.42, 0.4])
    m = (t > 0.15) & (t < 0.5)
    ins.plot(t[m], tg[m] - ps[m], color=INK, lw=0.8); ins.axhline(0, color=ACC, lw=0.6)
    ins.set_title('lag while ramping [deg]', fontsize=7); ins.tick_params(labelsize=6)
fig.suptitle('Steering position (black) vs command (orange); inset: lag during the ramp', x=0.01, ha='left',
             fontsize=11, color=INK)
fig.savefig(os.path.join(out, 'steer_sweep_traces.png'), dpi=160)
print('ok')
