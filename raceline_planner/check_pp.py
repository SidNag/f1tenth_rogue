#!/usr/bin/env python3
"""Quick offline check: drive a waypoint CSV with pure pursuit on a kinematic bicycle model.

    python3 check_pp.py --map track_v2.yaml --csv raceline_track_v2/track_v2_raceline.csv

Same pure pursuit law and defaults as ece484_racing/pure_pursuit.py with config/pp_car.yaml
(Ld = lookahead_min + lookahead_gain * v, steer = atan(L * 2 y / Ld^2), clamp max_steer), 50 Hz,
with a first-order steering lag. Reports cross-track error and how close the car centre gets to
the walls of the map, and saves <csv>_ppcheck.png. No ROS needed. This is a sanity check of the
line's geometry, not a substitute for the real sim or the car (no tyre slip, no localisation noise).
"""
import argparse
import math
import os
import sys

import numpy as np

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_to_track as m2t  # noqa: E402


def find_goal(xy, car, start, ld):
    n = len(xy)
    for k in range(n):
        p0, p1 = xy[(start + k) % n], xy[(start + k + 1) % n]
        if np.linalg.norm(p1 - car) < ld:
            continue
        d, f = p1 - p0, p0 - car
        a, b, c = d @ d, 2.0 * (f @ d), f @ f - ld * ld
        disc = b * b - 4 * a * c
        if a > 1e-12 and disc >= 0:
            t = (-b + math.sqrt(disc)) / (2 * a)
            if 0 <= t <= 1:
                return p0 + t * d
        return p1
    return xy[(start + 1) % n]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True)
    ap.add_argument('--csv', required=True, help='x,y[,v] waypoint CSV (closed loop)')
    ap.add_argument('--speed', type=float, help='override the CSV speed column')
    ap.add_argument('--wheelbase', type=float, default=0.34)
    ap.add_argument('--max-steer', type=float, default=0.35, help='pp_car.yaml max_steer')
    ap.add_argument('--ld-min', type=float, default=0.8)
    ap.add_argument('--ld-gain', type=float, default=0.3)
    ap.add_argument('--steer-tau', type=float, default=0.1, help='steering servo lag [s]')
    ap.add_argument('--laps', type=float, default=2.0)
    a = ap.parse_args()

    data = np.loadtxt(a.csv, delimiter=',', skiprows=1)
    xy = data[:, :2]
    v_wp = np.full(len(xy), a.speed) if a.speed else (data[:, 2] if data.shape[1] > 2 else np.ones(len(xy)))
    seg = np.linalg.norm(np.diff(np.vstack((xy, xy[:1])), axis=0), axis=1)
    lap = seg.sum()

    m = m2t.OccMap(a.map)
    region = m2t.drivable_region(m, xy[0], {'seal_wall_gaps_m': 0.0})
    clear = m2t.clearance_map(m, region)

    dt = 0.02
    h = math.atan2(*(xy[1] - xy[0])[::-1])
    x, y, yaw, steer = xy[0, 0], xy[0, 1], h, 0.0
    idx, travelled = 0, 0.0
    log = []
    while travelled < a.laps * lap:
        win = (idx + np.arange(60)) % len(xy)
        idx = int(win[np.argmin(np.sum((xy[win] - (x, y)) ** 2, axis=1))])
        v = float(v_wp[idx])
        ld = a.ld_min + a.ld_gain * v
        g = find_goal(xy, np.array([x, y]), idx, ld)
        dx, dy = g - (x, y)
        yc = -math.sin(yaw) * dx + math.cos(yaw) * dy
        dist = math.hypot(dx, dy)
        cmd = math.atan(a.wheelbase * 2 * yc / dist ** 2) if dist > 1e-6 else 0.0
        cmd = max(-a.max_steer, min(a.max_steer, cmd))
        steer += (cmd - steer) * min(1.0, dt / a.steer_tau)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v / a.wheelbase * math.tan(steer) * dt
        travelled += v * dt
        cte = float(np.min(np.linalg.norm(xy[win] - (x, y), axis=1)))
        log.append((x, y, travelled, cte, steer))
    log = np.array(log)
    second = log[:, 2] > lap  # skip the first lap's settling
    sel = log[second] if second.any() else log
    wall = m2t.sample(m, clear, sel[:, :2])
    print(f'lap {lap:.1f} m | cross-track error max {sel[:, 3].max():.3f} m, mean {sel[:, 3].mean():.3f} m | '
          f'car centre to wall min {wall.min():.2f} m | steer max {np.abs(sel[:, 4]).max():.3f} rad')

    fig, ax = plt.subplots(2, 1, figsize=(11, 9), gridspec_kw={'height_ratios': [2.2, 1]})
    ax[0].imshow(m.img, cmap='gray', vmin=0, vmax=255, extent=m.extent(), interpolation='nearest')
    ax[0].plot(*np.vstack((xy, xy[:1])).T, color='#0969da', lw=1.5, label='waypoints')
    ax[0].plot(sel[:, 0], sel[:, 1], color='#cf222e', lw=1.0, ls='--', label='simulated pure pursuit')
    p = 1.5
    ax[0].set_xlim(xy[:, 0].min() - p, xy[:, 0].max() + p)
    ax[0].set_ylim(xy[:, 1].min() - p, xy[:, 1].max() + p)
    ax[0].set_aspect('equal')
    ax[0].legend(loc='upper left', fontsize=8)
    ax[0].set_title(f'{os.path.basename(a.csv)}: kinematic pure pursuit check (lap 2)', loc='left', fontsize=10)
    s2 = sel[:, 2] - lap if second.any() else sel[:, 2]
    ax[1].plot(s2, sel[:, 3], color='#cf222e', lw=1.5)
    ax[1].set_xlabel('s [m]')
    ax[1].set_ylabel('cross-track error [m]')
    ax[1].grid(True, color='#d0d7de', lw=0.6)
    fig.tight_layout()
    out = os.path.splitext(a.csv)[0] + '_ppcheck.png'
    fig.savefig(out, dpi=110)
    print('wrote', out)


if __name__ == '__main__':
    main()
