#!/usr/bin/env python3
"""Plan a minimum-curvature racing line directly from a SLAM map.

    python3 plan_raceline.py --map ~/f1tenth_rogue/f1tenth_ws/car/maps/track_v2.yaml

Pipeline: map (.yaml + .pgm) -> centerline + track widths (map_to_track.py)
-> TUMFTM minimum curvature, iterative QP ("mincurv_iqp", trajectory_planning_helpers.iqp_handler)
-> speed profile -> files + plots. No ROS needed; runs on the car or a laptop.

Outputs go to <map dir>/raceline_<map name>/ unless --out is given:
  <name>_raceline.csv        x,y,v               -> pure_pursuit waypoint_file (use_csv_speed works)
  <name>_raceline_tum.csv    s; x; y; psi; kappa; vx; ax  (TUMFTM global_racetrajectory_optimization format)
  <name>_reftrack.csv        x,y,w_tr_right,w_tr_left (the centerline track that went into the optimiser)
  <name>_map.png, <name>_profiles.png, <name>_summary.yaml
Exit code 0 = drivable line written, 2 = infeasible with these limits (plots + summary only), 1 = error.
"""
import argparse
import math
import os
import sys

import numpy as np
import yaml

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

import trajectory_planning_helpers as tph  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import map_to_track as m2t  # noqa: E402


# ------------------------------------------------------------------------ config
def load_config(path=None, overrides=None):
    with open(os.path.join(HERE, 'config', 'default.yaml')) as f:
        cfg = yaml.safe_load(f)
    if path:
        with open(path) as f:
            user = yaml.safe_load(f) or {}
        for k, v in user.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)
            else:
                cfg[k] = v
    cfg.update({k: v for k, v in (overrides or {}).items() if v is not None})
    return derive(cfg)


def derive(cfg):
    """Derived limits. kappa > 0 = turning left (TUMFTM / map frame convention).

    Steering: max_steer_left_rad / max_steer_right_rad, unless max_steer_rad (or --max-steer) is set,
    which then caps both directions (old single-limit behaviour).
    Clearance: the car centre must stay >= min_clear = vehicle_width/2 + wall_margin from every wall
    (checked strictly). The QP and the width measurement plan with plan_buffer_m more than that
    (w_opt), so map discretisation / IQP error can eat the buffer but never min_clear.
    """
    if cfg.get('max_steer_rad') is not None:
        cfg['max_steer_left_rad'] = cfg['max_steer_right_rad'] = float(cfg['max_steer_rad'])
    cfg['kappa_left'] = math.tan(cfg['max_steer_left_rad']) / cfg['wheelbase']
    cfg['kappa_right'] = math.tan(cfg['max_steer_right_rad']) / cfg['wheelbase']
    cfg['kappa_max'] = max(cfg['kappa_left'], cfg['kappa_right'])  # plots / summary only
    cfg['min_clear'] = cfg['vehicle_width'] / 2.0 + cfg['wall_margin']
    cfg['w_opt'] = 2.0 * (cfg['min_clear'] + cfg['plan_buffer_m'])  # TUMFTM width_opt used in the QP
    return cfg


class KappaBounds(float):
    """Curvature bound for tph.opt_min_curv with different left / right limits.

    opt_min_curv (trajectory_planning_helpers 0.79) uses kappa_bound only in
        con_ge = ones * kappa_bound - kappa_ref          -> kappa <= +kappa_bound   (left turns)
        con_le = -(ones * -kappa_bound - kappa_ref)      -> kappa >= -kappa_bound   (right turns)
    As a number this object is the LEFT limit; its negation is minus the RIGHT limit, so the QP gets
    -kappa_right <= kappa <= kappa_left. The final check in main() verifies the result per side.
    """
    def __new__(cls, left, right):
        obj = super().__new__(cls, left)
        obj.right = float(right)
        return obj

    def __neg__(self):
        return -self.right

    def __repr__(self):
        return f'KappaBounds(left={float(self):.3f}, right={self.right:.3f})'


def kappa_bounds(cfg):
    """QP bounds: the steering limits shrunk by kappa_tolerance, so the IQP's final linearisation
    error cannot push the line past the real limit (which is checked without slack)."""
    f = 1.0 - cfg['kappa_tolerance']
    return KappaBounds(cfg['kappa_left'] * f, cfg['kappa_right'] * f)


def steer_for(kappa, cfg):
    return math.atan(kappa * cfg['wheelbase'])


def kappa_excess(kappa, cfg):
    """(left peak, right peak, worst fraction over the limit; <= 0 means within limits)."""
    kl, kr = float(np.max(kappa)), float(-np.min(kappa))
    return kl, kr, max(kl / cfg['kappa_left'], kr / cfg['kappa_right']) - 1.0


# ---------------------------------------------------------------- optimisation
def min_curv_iqp(reftrack, kappa_bound, cfg, remeasure, clearance_ok, passes=4):
    """Minimum-curvature raceline by iterative QP (TUMFTM "mincurv_iqp").

    TUMFTM's IQP moves the reference line onto each intermediate solution and only interpolates
    the old track widths onto it, which is inaccurate in tight corners (the line can clip a convex
    corner). So if the result is closer to a wall than allowed, the widths are re-measured on the
    map around the result (remeasure) and the IQP runs again, up to `passes` times.
    """
    for k in range(passes):
        line = _iqp(reftrack, kappa_bound, cfg)
        line['passes'] = k + 1
        if clearance_ok(line['xy']):
            break
        reftrack = remeasure(m2t.resample_closed(line['xy'], cfg['stepsize_reg']))
    return line


def _iqp(reftrack, kappa_bound, cfg):
    """Same loop as trajectory_planning_helpers.iqp_handler (Heilmeier et al. 2019,
    DOI 10.1080/00423114.2019.1631455), plus an iteration cap (iqp_iters_max):
    solve the min-curvature QP (tph.opt_min_curv, quadprog), damp the first iters_min steps, move the
    reference line onto the solution and re-linearise until the curvature linearisation error is
    below iqp_curverror_allowed.
    """
    ref = reftrack.copy()
    it = 0
    while True:
        it += 1
        cl = np.vstack((ref[:, :2], ref[:1, :2]))
        _, _, A, normvec = tph.calc_splines.calc_splines(path=cl, use_dist_scaling=False)
        alpha, curv_err = tph.opt_min_curv.opt_min_curv(
            reftrack=ref, normvectors=normvec, A=A, kappa_bound=kappa_bound, w_veh=cfg['w_opt'])
        if os.environ.get('IQP_DEBUG'):
            print(f'iqp it {it}: curv_err {curv_err:.4f}, max|alpha| {np.abs(alpha).max():.3f}')
        if it < cfg['iqp_iters_min']:
            alpha *= it / cfg['iqp_iters_min']
        elif curv_err <= cfg['iqp_curverror_allowed'] or it >= cfg['iqp_iters_max']:
            break
        new_xy, _, _, _, spl_inds, t_vals = tph.create_raceline.create_raceline(
            refline=ref[:, :2], normvectors=normvec, alpha=alpha, stepsize_interp=cfg['stepsize_reg'])[:6]
        ref[:, 2] -= alpha
        ref[:, 3] += alpha
        ws = tph.interp_track_widths.interp_track_widths(
            w_track=ref[:, 2:], spline_inds=spl_inds, t_values=t_vals, incl_last_point=False)
        ref = np.column_stack((new_xy, ws))

    (raceline, _, cx, cy, spl_inds, t_vals, s_pts, spl_lens, el_lens) = tph.create_raceline.create_raceline(
        refline=ref[:, :2], normvectors=normvec, alpha=alpha,
        stepsize_interp=cfg['stepsize_interp_after_opt'])
    psi_r, kappa_r = tph.calc_head_curv_an.calc_head_curv_an(
        coeffs_x=cx, coeffs_y=cy, ind_spls=spl_inds, t_spls=t_vals)
    return {'xy': raceline, 's': s_pts, 'psi': psi_r, 'kappa': kappa_r, 'el': el_lens,
            'length': float(np.sum(spl_lens)), 'iters': it, 'curv_err': float(curv_err)}


def centerline_curvature(reftrack, step):
    cl = np.vstack((reftrack[:, :2], reftrack[:1, :2]))
    cx, cy, _, _ = tph.calc_splines.calc_splines(path=cl)
    _, kappa = tph.calc_head_curv_an.calc_head_curv_an(
        coeffs_x=cx, coeffs_y=cy, ind_spls=np.arange(len(reftrack)), t_spls=np.zeros(len(reftrack)))
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(reftrack[:, :2], axis=0), axis=1))))
    return s, kappa


# ---------------------------------------------------------------- speed profile
def speed_profile(line, cfg):
    """Return (vx, ax) for every raceline point.

    Only 'constant' for now. To add a real profile later, add a mode here, e.g. 'tumftm' calling
    tph.calc_vel_profile.calc_vel_profile(ax_max_machines, kappa=line['kappa'], el_lengths=line['el'],
    closed=True, drag_coeff, m_veh, loc_gg=[[ax_max, ay_max]] * N, ...) followed by
    tph.calc_ax_profile.calc_ax_profile(vx, el_lengths, eq_length_output=False).
    It needs ax_max / ay_max measured on the car. Nothing else in this script has to change.
    """
    sp = cfg['speed_profile']
    n = len(line['xy'])
    if sp['mode'] == 'constant':
        return np.full(n, float(sp['speed'])), np.zeros(n)
    raise ValueError(f"unknown speed_profile.mode {sp['mode']!r}")


# ---------------------------------------------------------------------- outputs
def write_outputs(out, name, line, vx, ax):
    xy = line['xy']
    np.savetxt(os.path.join(out, f'{name}_raceline.csv'), np.column_stack((xy, vx)),
               delimiter=',', header='x,y,v', comments='', fmt='%.4f')
    # TUMFTM export: closed (first point repeated with s = lap length), psi with 0 = north (+y)
    traj = np.column_stack((line['s'], xy, line['psi'], line['kappa'], vx, ax))
    traj = np.vstack((traj, traj[0]))
    traj[-1, 0] = line['length']
    np.savetxt(os.path.join(out, f'{name}_raceline_tum.csv'), traj, delimiter='; ', fmt='%.7f',
               header='s_m; x_m; y_m; psi_rad; kappa_radpm; vx_mps; ax_mps2')


def bounds(reftrack, inset=0.0):
    xy = reftrack[:, :2]
    _, _, _, n = tph.calc_splines.calc_splines(path=np.vstack((xy, xy[:1])))
    right = xy + n * (reftrack[:, 2:3] - inset)
    left = xy - n * (reftrack[:, 3:4] - inset)
    return np.vstack((right, right[:1])), np.vstack((left, left[:1]))


def plot_all(out, name, m, reftrack, region, cfg, line, clearance, vx, feasible, note):
    kmax = cfg['kappa_max']
    ink, muted, accent, bad = '#1f2328', '#8c959f', '#0969da', '#cf222e'

    # ---- map view
    fig, axm = plt.subplots(figsize=(12, 12 * m.H / m.W * 0.9 + 1.5))
    axm.imshow(m.img, cmap='gray', vmin=0, vmax=255, extent=m.extent(), interpolation='nearest')
    rows, cols = np.arange(m.H), np.arange(m.W)
    gx = m.to_xy(np.column_stack((np.zeros(m.W), cols)))[:, 0]
    gy = m.to_xy(np.column_stack((rows, np.zeros(m.H))))[:, 1]
    axm.contour(gx, gy, region.astype(float), levels=[0.5], colors=[muted], linewidths=1.0)
    axm.plot([], [], color=muted, lw=1.0, label='drivable region used (wall gaps sealed)')
    ri, li = bounds(reftrack, cfg['w_opt'] / 2)
    axm.plot(ri[:, 0], ri[:, 1], '--', color=ink, lw=1.0, label='car-centre band the QP plans in')
    axm.plot(li[:, 0], li[:, 1], '--', color=ink, lw=1.0)
    cl = np.vstack((reftrack[:, :2], reftrack[:1, :2]))
    axm.plot(cl[:, 0], cl[:, 1], ':', color=muted, lw=1.2, label='centerline')
    if line is not None:
        xy = np.vstack((line['xy'], line['xy'][:1]))
        seg = np.stack((xy[:-1], xy[1:]), axis=1)
        cmap = LinearSegmentedColormap.from_list('k', ['#9ecbff', '#0550ae', '#0a1f44'])
        lc = LineCollection(seg, cmap=cmap, linewidths=2.2)
        lc.set_array(np.abs(line['kappa']))
        lc.set_clim(0, kmax)
        axm.add_collection(lc)
        cb = fig.colorbar(lc, ax=axm, fraction=0.025, pad=0.01)
        cb.set_label('raceline |curvature| [1/m]  (max allowed %.2f)' % kmax)
        over = (line['kappa'] > cfg['kappa_left']) | (line['kappa'] < -cfg['kappa_right'])
        if over.any():
            axm.plot(line['xy'][over, 0], line['xy'][over, 1], 'o', ms=4, color=bad,
                     label='curvature above limit')
    sx, sy, syaw = cfg['start_pose']
    axm.annotate('', xy=(sx + 0.8 * math.cos(syaw), sy + 0.8 * math.sin(syaw)), xytext=(sx, sy),
                 arrowprops=dict(arrowstyle='-|>', color=bad, lw=2))
    axm.plot([], [], color=bad, lw=2, label='start pose + direction')
    pad = 1.5
    allb = np.vstack((ri, li))
    axm.set_xlim(allb[:, 0].min() - pad, allb[:, 0].max() + pad)
    axm.set_ylim(allb[:, 1].min() - pad, allb[:, 1].max() + pad)
    axm.set_aspect('equal')
    axm.set_xlabel('x [m] (map frame)')
    axm.set_ylabel('y [m]')
    axm.set_title(f'{name}: min-curvature raceline' + ('' if feasible else '  INFEASIBLE') + f'\n{note}',
                  fontsize=10, loc='left')
    axm.legend(loc='upper center', bbox_to_anchor=(0.5, -0.13), ncol=3, fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(out, f'{name}_map.png'), dpi=130)
    plt.close(fig)

    # ---- profiles along the lap
    if line is None:
        return
    s_c, k_c = centerline_curvature(reftrack, cfg['stepsize_reg'])
    fig, axs = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    a = axs[0]
    a.plot(s_c * line['length'] / max(s_c[-1], 1e-9), k_c, color=muted, lw=1.2, label='centerline')
    a.plot(line['s'], line['kappa'], color=accent, lw=2.0, label='raceline')
    for v in (cfg['kappa_left'], -cfg['kappa_right']):
        a.axhline(v, color=bad, ls='--', lw=1)
    a.text(line['s'][-1], cfg['kappa_left'], ' left limit', color=bad, va='bottom', ha='right', fontsize=8)
    a.text(line['s'][-1], -cfg['kappa_right'], ' right limit', color=bad, va='top', ha='right', fontsize=8)
    a.set_ylim(-2.2 * kmax, 2.2 * kmax)
    a.set_ylabel('curvature [1/m]\n(<0 = turning right)')
    a.legend(loc='lower left', fontsize=8)
    a = axs[1]
    a.plot(line['s'], clearance, color=accent, lw=2.0)
    a.axhline(cfg['min_clear'], color=bad, ls='--', lw=1)
    a.text(line['s'][-1], cfg['min_clear'], ' required (width/2 + margin)', color=bad, va='bottom',
           ha='right', fontsize=8)
    a.set_ylabel('car centre to wall [m]')
    a = axs[2]
    a.plot(line['s'], vx, color=accent, lw=2.0)
    a.set_ylim(0, max(1.0, float(np.max(vx))) * 1.2)
    a.set_ylabel('speed [m/s]')
    a.set_xlabel('distance along lap s [m] (s = 0 at start pose)')
    for a in axs:
        a.grid(True, color='#d0d7de', lw=0.6)
        a.spines[['top', 'right']].set_visible(False)
    axs[0].set_title(f'{name}: profiles along the raceline', loc='left', fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(out, f'{name}_profiles.png'), dpi=130)
    plt.close(fig)


# ------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True, help='map .yaml (slam_toolbox / map_server)')
    ap.add_argument('--config', help='YAML with parameters overriding config/default.yaml')
    ap.add_argument('--out', help='output directory (default: <map dir>/raceline_<map name>)')
    ap.add_argument('--start', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                    help='start pose in map frame (overrides start_pose)')
    ap.add_argument('--max-steer', type=float,
                    help='one steering limit [rad] for both directions (overrides the left/right limits)')
    ap.add_argument('--max-steer-left', type=float, help='left steering limit [rad] (max_steer_left_rad)')
    ap.add_argument('--max-steer-right', type=float, help='right steering limit [rad] (max_steer_right_rad)')
    ap.add_argument('--margin', type=float, help='wall margin [m] (overrides wall_margin)')
    ap.add_argument('--speed', type=float, help='constant speed [m/s]')
    args = ap.parse_args()

    cfg = load_config(args.config, {'start_pose': args.start, 'max_steer_rad': args.max_steer,
                                    'max_steer_left_rad': args.max_steer_left,
                                    'max_steer_right_rad': args.max_steer_right,
                                    'wall_margin': args.margin})
    if args.speed is not None:
        cfg['speed_profile']['speed'] = args.speed

    name = os.path.splitext(os.path.basename(args.map))[0]
    out = args.out or os.path.join(os.path.dirname(os.path.abspath(args.map)), f'raceline_{name}')
    os.makedirs(out, exist_ok=True)

    try:
        m = m2t.OccMap(args.map)
        reftrack, dbg = m2t.build_reftrack(m, cfg)
    except m2t.TrackError as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 1
    clear_grid = m2t.clearance_map(m, dbg['region'])
    min_clear = cfg['min_clear']  # strict: the plan_buffer_m in w_opt absorbs discretisation error
    if cfg['plan_buffer_m'] < m.res:
        print(f'WARNING: plan_buffer_m {cfg["plan_buffer_m"]:.3f} m is below the map cell size {m.res:.3f} m; '
              f'lines may be rejected for clearance.', file=sys.stderr)

    def remeasure(xy):
        return m2t.qp_widths(m, dbg['safe'], xy, cfg['w_opt'] / 2)[0]

    def clearance_ok(xy):
        return m2t.sample(m, clear_grid, xy).min() >= min_clear
    np.savetxt(os.path.join(out, f'{name}_reftrack.csv'), reftrack, delimiter=',', fmt='%.4f',
               header='x_m,y_m,w_tr_right_m,w_tr_left_m', comments='# ')
    w = dbg['wall_widths'].sum(axis=1)
    print(f'track: centerline {len(reftrack)} pts, length {np.sum(np.linalg.norm(np.diff(np.vstack((reftrack[:, :2], reftrack[:1, :2])), axis=0), axis=1)):.1f} m, '
          f'width min {w.min():.2f} / mean {w.mean():.2f} m')
    if dbg['n_narrow']:
        print(f'WARNING: at {dbg["n_narrow"]} centerline points even the centerline is closer than '
              f'vehicle_width/2 + wall_margin + plan_buffer_m = {cfg["w_opt"] / 2:.3f} m to a wall; the line is pinned '
              f'to the centerline there and will be rejected if it stays too close.')

    summary = {'map': os.path.abspath(args.map), 'kappa_max': round(cfg['kappa_max'], 4),
               'kappa_left': round(cfg['kappa_left'], 4), 'kappa_right': round(cfg['kappa_right'], 4),
               'max_steer_left_rad': cfg['max_steer_left_rad'], 'max_steer_right_rad': cfg['max_steer_right_rad'],
               'wheelbase': cfg['wheelbase'], 'wall_margin': cfg['wall_margin'],
               'vehicle_width': cfg['vehicle_width'], 'min_centre_to_wall_m': round(cfg['min_clear'], 4),
               'plan_buffer_m': cfg['plan_buffer_m'], 'start_pose': cfg['start_pose'],
               'track_width_min_m': round(float(w.min()), 3), 'track_width_mean_m': round(float(w.mean()), 3)}

    feasible, line, reason = True, None, ''
    try:
        line = min_curv_iqp(reftrack, kappa_bounds(cfg), cfg, remeasure, clearance_ok)
        kl, kr, over = kappa_excess(line['kappa'], cfg)
        if over > 0:
            feasible = False
            reason = (f'raceline curvature left {kl:.2f} / right {kr:.2f} 1/m exceeds the limits '
                      f'{cfg["kappa_left"]:.2f} / {cfg["kappa_right"]:.2f} 1/m (needs steer left '
                      f'{steer_for(kl, cfg):.3f} / right {steer_for(kr, cfg):.3f} rad)')
    except (ValueError, RuntimeError) as e:  # quadprog: "constraints are inconsistent"
        feasible = False
        reason = (f'QP infeasible with curvature limits left {cfg["kappa_left"]:.2f} / right '
                  f'{cfg["kappa_right"]:.2f} 1/m: {e}')

    if not feasible and line is None:
        # diagnostic: solve without the curvature limit to show what the track demands
        try:
            line = min_curv_iqp(reftrack, 10.0, cfg, remeasure, clearance_ok)
            kl, kr, _ = kappa_excess(line['kappa'], cfg)
            reason += (f'. Without the limit the tightest line still needs left {kl:.2f} / right {kr:.2f} 1/m '
                       f'(steer left {steer_for(kl, cfg):.3f} / right {steer_for(kr, cfg):.3f} rad).')
        except (ValueError, RuntimeError) as e:
            reason += f'. Unconstrained solve also failed: {e}'
            line = None

    clearance = m2t.sample(m, clear_grid, line['xy']) if line is not None else None
    vx, ax = speed_profile(line, cfg) if line is not None else (None, None)

    if line is not None:
        kpeak = float(np.max(np.abs(line['kappa'])))
        kl, kr, _ = kappa_excess(line['kappa'], cfg)
        summary.update({'lap_length_m': round(line['length'], 3), 'qp_passes': line['passes'], 'iqp_iterations_last_pass': line['iters'],
                        'raceline_kappa_peak': round(kpeak, 4),
                        'raceline_steer_peak_rad': round(steer_for(kpeak, cfg), 4),
                        'raceline_steer_peak_left_rad': round(steer_for(max(kl, 0.0), cfg), 4),
                        'raceline_steer_peak_right_rad': round(steer_for(max(kr, 0.0), cfg), 4),
                        'min_wall_clearance_m': round(float(clearance.min()), 3),
                        'lap_time_est_s': round(float(np.sum(line['el'] / np.maximum(vx, 1e-3))), 2)})
        if feasible and clearance.min() < min_clear:
            feasible = False
            reason = (f'raceline gets {clearance.min():.3f} m from a wall, wanted '
                      f'{min_clear:.3f} m (track too narrow for this margin?)')

    note = (f'curvature limit L {cfg["kappa_left"]:.2f} / R {cfg["kappa_right"]:.2f} 1/m '
            f'(steer {cfg["max_steer_left_rad"]:.2f} / {cfg["max_steer_right_rad"]:.2f} rad), '
            f'car width {cfg["vehicle_width"]:.2f} m + margin {cfg["wall_margin"]:.2f} m')
    if line is not None:
        note += f'; lap {line["length"]:.1f} m, min wall clearance {clearance.min():.3f} m'
    plot_all(out, name, m, reftrack, dbg['region'], cfg, line, clearance, vx, feasible, note)

    summary['feasible'] = feasible
    if feasible:
        write_outputs(out, name, line, vx, ax)
        print(f'OK: raceline {line["length"]:.1f} m, peak curvature left {max(kl, 0):.2f} / right {max(kr, 0):.2f} '
              f'(limits {cfg["kappa_left"]:.2f} / {cfg["kappa_right"]:.2f}) 1/m, min wall clearance '
              f'{clearance.min():.3f} m (required {min_clear:.3f})')
        print(f'wrote {out}/{name}_raceline.csv (+ _tum.csv, plots)')
    else:
        summary['reason'] = reason
        print(f'INFEASIBLE: {reason}\nNo raceline CSV written. See {out}/{name}_map.png', file=sys.stderr)
    with open(os.path.join(out, f'{name}_summary.yaml'), 'w') as f:
        yaml.safe_dump(summary, f, sort_keys=False)
    return 0 if feasible else 2


if __name__ == '__main__':
    sys.exit(main())
