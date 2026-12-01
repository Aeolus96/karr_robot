#!/usr/bin/env python3
"""Generate a generic IGVC AutoNav course file (the real one changes every year; the rules give only its envelope).

    python3 karr_gazebo/tools/make_autonav.py                         # -> courses/autonav_example.yaml
    python3 karr_gazebo/tools/make_autonav.py --seed 7 --center -150 -7 --heading 0 --out courses/autonav_7.yaml

From the IGVC 2027 rules (II.2): on asphalt, ~500 ft (152 m) long inside a 120 x 100 ft (36.6 x 30.5 m) area, track
10-20 ft wide, turning radius >= 5 ft, continuous or dashed white tape lines 3-4 in wide, ramps <= 15 %, barrels
placed left/centre/right with >= 5 ft clear passage, 2 ft white potholes, a No Man's Land with a waypoint pair.
This makes a serpentine of straight-ish sinusoidal passes joined by U-turns, then lists obstacles as `choices`
(left/centre/right) so course_manager.py picks a new layout on /course/shuffle, like the judges do between runs.
"""
import argparse
import math
from pathlib import Path

import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]
FT = 0.3048


def serpentine(rng, area_x=36.6, area_y=30.5, passes=4, turn_r=3.6, amp=1.0, step=0.5):
    """Centerline in local course coordinates (x along the passes), starting bottom-left."""
    spacing = 2 * turn_r
    straight = area_x - 2 * turn_r - 3.0
    pts = []
    y = (area_y - spacing * (passes - 1)) / 2
    x0 = turn_r + 1.5
    for k in range(passes):
        xs = np.arange(0, straight + 1e-9, step)
        phase = rng.uniform(0, 2 * math.pi)
        wob = amp * np.sin(2 * math.pi * xs / rng.uniform(12, 20) + phase) * np.sin(math.pi * xs / straight)
        line = np.c_[x0 + xs, y + wob] if k % 2 == 0 else np.c_[x0 + straight - xs, y + wob]
        pts += line.tolist()
        if k < passes - 1:                                  # U-turn to the next pass
            cx = x0 + straight if k % 2 == 0 else x0
            sgn = 1 if k % 2 == 0 else -1
            for a in np.linspace(-math.pi / 2, math.pi / 2, 14)[1:-1]:
                pts.append([cx + sgn * turn_r * math.cos(a), y + turn_r + turn_r * math.sin(a)])
            y += spacing
    return np.array(pts)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--center', type=float, nargs=2, default=[-150.0, -7.0], help='course area centre (local e n)')
    ap.add_argument('--heading', type=float, default=0.0, help='direction of the passes (deg, 0 = east)')
    ap.add_argument('--width', type=float, default=10 * FT, help='track width (m), 10-20 ft')
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    c = serpentine(rng)
    c -= np.array([36.6, 30.5]) / 2
    th = math.radians(a.heading)
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    w = (c @ R.T) + np.array(a.center)
    seg = np.linalg.norm(np.diff(w, axis=0), axis=1)
    s = np.r_[0, np.cumsum(seg)]
    L = s[-1]

    def at(dist, lateral=0.0):
        i = min(int(np.searchsorted(s, dist)), len(w) - 1)
        i = max(i, 1)
        d = (w[i] - w[i - 1]) / max(np.linalg.norm(w[i] - w[i - 1]), 1e-9)
        nrm = np.array([-d[1], d[0]])
        p = w[i - 1] + d * (dist - s[i - 1]) + nrm * lateral
        return [round(float(p[0]), 2), round(float(p[1]), 2), round(math.degrees(math.atan2(d[1], d[0])), 1)]

    # sections: No Man's Land in the 3rd pass, a dashed stretch, a ramp, barrels getting denser along the course
    nml = (0.58 * L, 0.58 * L + 14.0)
    dashed = [(0.22 * L, 0.32 * L)]
    lane = a.width / 2 - 0.35                                 # barrel centre offsets that leave >= 5 ft past it
    objects = []
    for k, d in enumerate(np.r_[np.linspace(0.12, 0.5, 4), np.linspace(0.7, 0.95, 5)] * L):
        spots = [at(d, -lane), at(d, lane)]
        if a.width >= 2 * 5 * FT + 0.6:                       # centre only if 5 ft stays free on both sides
            spots.insert(1, at(d, 0.0))
        objects.append({'type': 'barrel', 'name': f'barrel_{k}', 'min_gap': 2.0, 'choices': spots})
    for k, d in enumerate((0.4 * L, 0.82 * L)):
        objects.append({'type': 'pothole', 'name': f'pothole_{k}', 'choices': [at(d, -lane * 0.8), at(d, lane * 0.8)]})
    ramp_d = 0.45 * L
    r = at(ramp_d)
    objects.append({'type': 'ramp', 'name': 'ramp', 'e': r[0], 'n': r[1], 'yaw_deg': r[2]})
    start, end = at(1.0), at(L - 1.0)
    course = {
        'name': f'autonav_{a.seed}' if a.out else 'autonav_example',
        'site': 'igvc_ou',
        'seed': a.seed,
        'start': {'e': start[0], 'n': start[1], 'yaw_deg': start[2]},
        'waypoints': {'no_mans_land_entry': at(nml[0])[:2], 'no_mans_land_exit': at(nml[1])[:2],
                      'course_end': end[:2]},
        'tracks': [{'centerline': [[round(float(x), 2), round(float(y), 2)] for x, y in w[::2]],
                    'width': round(a.width, 3), 'line_width': 0.1, 'dashed': [list(map(float, d)) for d in dashed],
                    'dash': [3.0, 3.0], 'gaps': [[float(nml[0]), float(nml[1])]]}],
        'objects': objects,
    }
    out = Path(a.out) if a.out else PKG / 'courses' / 'autonav_example.yaml'
    hdr = (f'# GENERATED by tools/make_autonav.py --seed {a.seed} --center {a.center[0]} {a.center[1]} --heading '
           f'{a.heading}. Generic AutoNav course\n# ({L:.0f} m track, {a.width / FT:.0f} ft wide) for the open west '
           f'part of the lot. Barrels/potholes pick left/centre/right\n# spots; ros2 service call /course/shuffle '
           f'std_srvs/srv/Trigger re-rolls them. Waypoints: No Man\'s Land pair (GPS only, no lines).\n')
    out.write_text(hdr + yaml.safe_dump(course, default_flow_style=None, sort_keys=False, width=140))
    print(f'{out}: track {L:.0f} m, {len(objects)} objects')


if __name__ == '__main__':
    main()
