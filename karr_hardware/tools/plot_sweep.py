#!/usr/bin/env python3
"""Plot an odrive_sweep.py result folder: heatmaps of t90 / overshoot / ripple and the speed traces."""
import csv, glob, os, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

src, out = sys.argv[1], sys.argv[2]
plt.rcParams.update({'font.family': 'Helvetica Neue', 'font.size': 9, 'axes.edgecolor': '#2b2b2b',
                     'axes.linewidth': 0.8, 'figure.facecolor': '#efece6', 'axes.facecolor': '#efece6',
                     'savefig.facecolor': '#efece6'})
INK, ACC = '#2b2b2b', '#e8542f'
rows = list(csv.DictReader(open(os.path.join(src, 'summary.csv'))))
gains = sorted({float(r['gain']) for r in rows}); ints = sorted({float(r['integrator']) for r in rows})
speeds = sorted({float(r['speed']) for r in rows})

def grid(speed, key):
    a = np.full((len(gains), len(ints)), np.nan)
    for r in rows:
        if float(r['speed']) == speed and r.get(key) not in ('', None):
            a[gains.index(float(r['gain'])), ints.index(float(r['integrator']))] = float(r[key])
    return a

metrics = [('t90', 'time to 90 %  [s]', 'lower = faster', 'Greys'),
           ('overshoot', 'overshoot  [% of target]', 'lower = gentler', 'Oranges'),
           ('ripple', 'ripple after 3 s  [% of target, 1σ]', 'lower = smoother', 'Blues')]
fig, axes = plt.subplots(len(speeds), 3, figsize=(12, 3.9 * len(speeds)), constrained_layout=True)
for si, s in enumerate(speeds):
    for mi, (k, title, hint, cmap) in enumerate(metrics):
        ax = axes[si][mi]; a = grid(s, k)
        vmax = np.nanpercentile(a, 90) if np.isfinite(a).any() else 1
        ax.imshow(a, cmap=cmap, origin='lower', vmin=0, vmax=vmax, aspect='auto')
        for (y, x), v in np.ndenumerate(a):
            txt = '—' if np.isnan(v) else (f'{v:.2f}' if k == 't90' else f'{v:.0f}' if v >= 10 else f'{v:.1f}')
            ax.text(x, y, txt, ha='center', va='center', color=INK if (np.isnan(v) or v < 0.6 * vmax) else 'white',
                    fontsize=9, fontweight='bold' if (gains[y], ints[x]) == (1.0, 2.0) else 'normal')
        ax.set_xticks(range(len(ints)), [f'{i:g}' for i in ints]); ax.set_yticks(range(len(gains)), [f'{g:g}' for g in gains])
        ax.set_xlabel('vel_integrator_gain'); ax.set_ylabel('vel_gain')
        ax.set_title(f'{title}\n{s:g} turns/s ({s * 0.778 * 2.237:.1f} mph) · {hint}', loc='left', fontsize=9, color=INK)
        if (1.0 in gains) and (2.0 in ints):
            ax.add_patch(plt.Rectangle((ints.index(2.0) - .5, gains.index(1.0) - .5), 1, 1, fill=False, ec=ACC, lw=2))
fig.suptitle('ODrive S1 node 1 (FR, lifted) · velocity loop sweep · orange box = current setting', x=0.01, ha='left',
             fontsize=11, color=INK)
fig.savefig(os.path.join(out, 'sweep_heatmaps.png'), dpi=160)

for s in speeds:
    fig, axes = plt.subplots(len(gains), len(ints), figsize=(12, 9), sharex=True, sharey=True, constrained_layout=True)
    for gi, g in enumerate(gains[::-1]):
        for ii, i in enumerate(ints):
            ax = axes[gi][ii]; f = os.path.join(src, f'g{g:g}_i{i:g}_v{s:g}.csv')
            ax.axhline(s, color=ACC, lw=0.8); ax.axhline(0.9 * s, color=ACC, lw=0.5, ls=':')
            if os.path.exists(f):
                d = list(csv.DictReader(open(f)))
                if d:
                    ax.plot([float(r['t']) for r in d], [float(r['vel_turns_s']) for r in d], color=INK, lw=0.8)
            ax.set_ylim(-0.05, 2.0 * s); ax.tick_params(labelsize=7)
            if gi == 0: ax.set_title(f'integrator {i:g}', fontsize=8)
            if ii == 0: ax.set_ylabel(f'gain {g:g}\nturns/s', fontsize=8)
            if gi == len(gains) - 1: ax.set_xlabel('s', fontsize=8)
            if (g, i) == (1.0, 2.0):
                for sp in ax.spines.values(): sp.set_color(ACC); sp.set_linewidth(2)
    fig.suptitle(f'Speed traces, step 0 to {s:g} turns/s (orange line = target, dotted = 90 %)', x=0.01, ha='left',
                 fontsize=11, color=INK)
    fig.savefig(os.path.join(out, f'sweep_traces_{s:g}.png'), dpi=140)
print('ok')
