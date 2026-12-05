#!/usr/bin/env python3
"""Offline check: drive a raceline with the curvature + feedback tracker on a kinematic bicycle.

    python3 tools/check_tracker.py --csv ../../../raceline_planner/examples/track_v2/track_v2_raceline_tum.csv \
        [--map ../../../raceline_planner/examples/track_v2/track_v2.yaml] [--compare-pp]

Runs raceline_tracker/core.py (the same code as the ROS node) at 50 Hz on a kinematic bicycle
with a first-order steering lag, the car's asymmetric servo limits (left 0.348, right 0.229 rad),
AMCL-like pose noise and pose latency, starting from an offset pose. Reports cross-track and
heading error on lap 2 and, with --map, how close the car centre gets to the walls (uses
raceline_planner/map_to_track.py, read only). --compare-pp also runs the pure pursuit law from
ece484_racing (Ld = 0.8 + 0.3 v) under the same conditions. Saves <csv>_trackercheck.png next to
--out or in the current directory. No ROS needed. Not a substitute for the car: no tyre slip.
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from raceline_tracker.core import Tracker, load_path  # noqa: E402


def pp_goal(xy, car, start, ld):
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


def simulate(a, path, law):
    rng = np.random.default_rng(a.seed)
    xy = path['xy']
    tr = Tracker(xy, kappa=None if a.xy_kappa else path['kappa'], speeds=path['v'],
                 wheelbase=a.wheelbase, max_steer=a.max_steer, k_cte=a.k_cte, k_soft=a.k_soft,
                 k_heading=a.k_heading, ff_gain=a.ff_gain, ff_preview=a.ff_preview,
                 ref_offset=a.ref_offset)
    dt = 0.02
    h = math.atan2(*(xy[1] - xy[0])[::-1])
    x = xy[0, 0] - a.init_offset * math.sin(h)
    y = xy[0, 1] + a.init_offset * math.cos(h)
    yaw, steer = h + a.init_yaw, 0.0
    lag_steps = max(0, int(round(a.latency / dt)))
    hist = [(x, y, yaw)] * (lag_steps + 1)
    travelled, log, pp_idx = 0.0, [], 0
    lap = tr.length
    while travelled < a.laps * lap:
        mx, my, myaw = hist[0]  # delayed, noisy measurement
        mx += rng.normal(0, a.pos_noise)
        my += rng.normal(0, a.pos_noise)
        myaw += rng.normal(0, a.yaw_noise)
        cmd_v = a.speed
        if law == 'tracker':
            cmd, info = tr.step(mx, my, myaw, cmd_v if cmd_v else 1.0)
            v = a.speed if a.speed else tr.speed_at(info['s'], 1.0)
        else:
            win = (pp_idx + np.arange(60)) % len(xy)
            pp_idx = int(win[np.argmin(np.sum((xy[win] - (mx, my)) ** 2, axis=1))])
            v = a.speed if a.speed else (float(path['v'][pp_idx]) if path['v'] is not None else 1.0)
            ld = 0.8 + 0.3 * v
            g = pp_goal(xy, np.array([mx, my]), pp_idx, ld)
            dx, dy = g - (mx, my)
            yc = -math.sin(myaw) * dx + math.cos(myaw) * dy
            dist = math.hypot(dx, dy)
            cmd = math.atan(a.wheelbase * 2 * yc / dist ** 2) if dist > 1e-6 else 0.0
            cmd = max(-a.max_steer, min(a.max_steer, cmd))
        cmd = max(-a.right_limit, min(a.left_limit, cmd))   # the car's servo clamp
        steer += (cmd - steer) * min(1.0, dt / a.steer_tau)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v / a.wheelbase * math.tan(steer) * dt
        hist = hist[1:] + [(x, y, yaw)]
        travelled += v * dt
        # true errors of base_link (rear axle) vs the line, for a fair comparison of both laws
        probe = Tracker.__new__(Tracker)
        probe.__dict__.update(tr.__dict__)
        probe.ref_offset, probe.idx = 0.0, tr.idx
        _, _, s, cte, psi, _ = probe.project(x, y)
        log.append((x, y, travelled, abs(cte), steer, (yaw - psi + math.pi) % (2 * math.pi) - math.pi))
    log = np.array(log)
    second = log[:, 2] > lap
    return (log[second] if second.any() else log), lap


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--csv', required=True)
    ap.add_argument('--map', help='map .yaml for the wall-clearance check (needs raceline_planner)')
    ap.add_argument('--planner-dir', default=os.path.join(HERE, '..', '..', '..', '..', 'raceline_planner'))
    ap.add_argument('--speed', type=float, help='constant speed instead of the CSV v column')
    ap.add_argument('--xy-kappa', action='store_true', help='ignore a kappa column; compute from x,y')
    ap.add_argument('--wheelbase', type=float, default=0.34)
    ap.add_argument('--max-steer', type=float, default=0.35)
    ap.add_argument('--left-limit', type=float, default=0.348)
    ap.add_argument('--right-limit', type=float, default=0.229)
    ap.add_argument('--k-cte', type=float, default=1.0)
    ap.add_argument('--k-soft', type=float, default=0.5)
    ap.add_argument('--k-heading', type=float, default=0.6)
    ap.add_argument('--ff-gain', type=float, default=1.0)
    ap.add_argument('--ff-preview', type=float, default=0.1)
    ap.add_argument('--ref-offset', type=float, default=0.0)
    ap.add_argument('--steer-tau', type=float, default=0.1)
    ap.add_argument('--latency', type=float, default=0.05, help='pose latency [s]')
    ap.add_argument('--pos-noise', type=float, default=0.02)
    ap.add_argument('--yaw-noise', type=float, default=0.01)
    ap.add_argument('--init-offset', type=float, default=0.2, help='start this far left of the line [m]')
    ap.add_argument('--init-yaw', type=float, default=0.15)
    ap.add_argument('--laps', type=float, default=2.0)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--compare-pp', action='store_true')
    ap.add_argument('--out', default='.')
    a = ap.parse_args()

    path = load_path(a.csv)
    print(f'{len(path["xy"])} points, kappa from {"CSV" if path["kappa"] is not None and not a.xy_kappa else "x,y"}, '
          f'speed from {"--speed" if a.speed else ("CSV" if path["v"] is not None else "1.0 default")}')
    runs = {'tracker': simulate(a, path, 'tracker')}
    if a.compare_pp:
        runs['pure pursuit'] = simulate(a, path, 'pp')
    walls = None
    if a.map:
        sys.path.insert(0, os.path.abspath(a.planner_dir))
        import map_to_track as m2t
        m = m2t.OccMap(a.map)
        region = m2t.drivable_region(m, path['xy'][0], {'seal_wall_gaps_m': 0.0})
        walls = (m, m2t.clearance_map(m, region), m2t)
    for name, (sel, lap) in runs.items():
        msg = (f'{name:13s} lap {lap:.1f} m | cte max {sel[:, 3].max():.3f} mean {sel[:, 3].mean():.3f} m | '
               f'heading err max {np.degrees(np.abs(sel[:, 5]).max()):.1f} deg | '
               f'steer max L {sel[:, 4].max():.3f} R {-sel[:, 4].min():.3f} rad')
        if walls:
            m, clear, m2t = walls
            msg += f' | centre to wall min {m2t.sample(m, clear, sel[:, :2]).min():.2f} m'
        print(msg)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(11, 9), gridspec_kw={'height_ratios': [2.2, 1]})
    xy = path['xy']
    if walls:
        ax[0].imshow(walls[0].img, cmap='gray', vmin=0, vmax=255, extent=walls[0].extent(),
                     interpolation='nearest')
    ax[0].plot(*np.vstack((xy, xy[:1])).T, color='#0969da', lw=1.5, label='raceline')
    colors = {'tracker': '#cf222e', 'pure pursuit': '#1a7f37'}
    for name, (sel, lap) in runs.items():
        ax[0].plot(sel[:, 0], sel[:, 1], color=colors[name], lw=1.0, ls='--', label=name)
        ax[1].plot(sel[:, 2] - lap, sel[:, 3], color=colors[name], lw=1.3, label=name)
    p = 1.5
    ax[0].set_xlim(xy[:, 0].min() - p, xy[:, 0].max() + p)
    ax[0].set_ylim(xy[:, 1].min() - p, xy[:, 1].max() + p)
    ax[0].set_aspect('equal')
    ax[0].legend(loc='upper left', fontsize=8)
    ax[0].set_title(f'{os.path.basename(a.csv)}: curvature + feedback tracker, kinematic check (lap 2)',
                    loc='left', fontsize=10)
    ax[1].set_xlabel('s [m]')
    ax[1].set_ylabel('|cross-track error| [m]')
    ax[1].legend(fontsize=8)
    ax[1].grid(True, color='#d0d7de', lw=0.6)
    fig.tight_layout()
    out = os.path.join(a.out, os.path.splitext(os.path.basename(a.csv))[0] + '_trackercheck.png')
    fig.savefig(out, dpi=110)
    print('wrote', out)


if __name__ == '__main__':
    main()
