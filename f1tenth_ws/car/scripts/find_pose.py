#!/usr/bin/env python3
"""Global start-pose search: where on a saved map is the car right now?

The scan localizer only searches +-0.3 m / +-0.2 rad around the pose it is given. This script
searches the WHOLE map instead, so the car can be put anywhere on the track before pp/rt starts.

  1. grab a few /scan messages (car standing still)
  2. score every free map cell (10 cm grid, away from walls) x 72 headings by the mean
     point-to-wall distance of the scan (same distance field as scan_localizer)
  3. refine the best candidates with scan_localizer's own matcher
  4. print "x:=X y:=Y yaw:=YAW" (stdout), report the fit and whether a second, different pose
     fits almost as well (symmetric tracks), on stderr

Exit 0 = confident pose, 3 = ambiguous or poor fit (pose still printed), 1 = error.

Usage: python3 find_pose.py MAP.yaml [--hint X Y YAW] [--laser-x 0.27]
  --hint  prefer poses within 1.5 m / 60 deg of this (e.g. the mapping start), for symmetric tracks
Needs a sourced workspace (ece484_racing installed) and a running bringup (/scan).
"""
import argparse
import math
import sys

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def grab_scans(n, timeout):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node('find_pose')
    scans = []
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    laser = None
    try:
        from tf2_ros import Buffer, TransformListener
        buf = Buffer()
        TransformListener(buf, node)
    except Exception:
        buf = None
    t_end = node.get_clock().now().nanoseconds + int(timeout * 1e9)
    while len(scans) < n and node.get_clock().now().nanoseconds < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if buf is not None and scans:
        from rclpy.time import Time
        for _ in range(20):
            try:
                tf = buf.lookup_transform('base_link', scans[0].header.frame_id, Time())
                q = tf.transform.rotation
                laser = (tf.transform.translation.x, tf.transform.translation.y,
                         math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
                break
            except Exception:
                rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return scans, laser


def scan_points(msg, laser, step=3, rmin=0.1, rmax=8.0):
    r = np.asarray(msg.ranges, dtype=np.float32)
    a = msg.angle_min + msg.angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > rmin) & (r < rmax) & ((np.arange(len(r)) % step) == 0)
    lx, ly, lyaw = laser
    return np.vstack((lx + r[ok] * np.cos(a[ok] + lyaw), ly + r[ok] * np.sin(a[ok] + lyaw)))


def candidate_cells(m, free_img, clearance=0.15, grid=0.10):
    """Free cells at least `clearance` from walls, on a `grid` m lattice -> world x, y arrays."""
    step = max(1, int(round(grid / m.res)))
    ii, jj = np.nonzero(free_img & (m.df >= min(clearance, m.clip - 1e-3)))
    keep = (ii % step == 0) & (jj % step == 0)
    ii, jj = ii[keep], jj[keep]
    x = m.ox + (jj + 0.5) * m.res
    y = m.oy + (m.h - 1 - ii + 0.5) * m.res
    return x, y


def coarse_scores(m, pts, xs, ys, n_yaw=72, n_pts=90):
    """Mean clipped wall distance for every (cell, yaw). Returns scores [n_cells, n_yaw], yaws."""
    if pts.shape[1] > n_pts:
        pts = pts[:, np.linspace(0, pts.shape[1] - 1, n_pts).astype(int)]
    yaws = np.linspace(-math.pi, math.pi, n_yaw, endpoint=False)
    out = np.empty((len(xs), n_yaw), np.float32)
    for k, yaw in enumerate(yaws):
        c, s = math.cos(yaw), math.sin(yaw)
        px = c * pts[0] - s * pts[1]
        py = s * pts[0] + c * pts[1]
        gx = xs[:, None] + px[None, :]
        gy = ys[:, None] + py[None, :]
        j = ((gx - m.ox) / m.res).astype(np.int32)
        i = (m.h - 1 - ((gy - m.oy) / m.res)).astype(np.int32)
        ok = (i >= 0) & (i < m.h) & (j >= 0) & (j < m.w)
        d = np.full(gx.shape, m.clip, np.float32)
        d[ok] = m.df[i[ok], j[ok]]
        out[:, k] = d.mean(axis=1)
    return out, yaws


def free_mask(map_yaml):
    import os
    import yaml
    from ece484_racing.scan_localizer import read_pgm
    meta = yaml.safe_load(open(os.path.expanduser(map_yaml)))
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.expanduser(map_yaml)), img_path)
    img = read_pgm(img_path).astype(np.float64)
    maxv = 255.0 if img.max() <= 255 else 65535.0
    occ_p = img / maxv if meta.get('negate', 0) else (maxv - img) / maxv
    return occ_p < float(meta.get('free_thresh', 0.25))


def find(map_yaml, pts, hint=None, top=40):
    from ece484_racing.scan_localizer import MapMatcher
    m = MapMatcher(map_yaml)
    xs, ys = candidate_cells(m, free_mask(map_yaml))
    if len(xs) == 0:
        raise RuntimeError('no free cells in the map')
    scores, yaws = coarse_scores(m, pts, xs, ys)
    if hint is not None:  # soft preference, never a hard limit
        dist = np.hypot(xs - hint[0], ys - hint[1])[:, None]
        dyaw = np.abs(np.vectorize(wrap)(yaws - hint[2]))[None, :]
        scores = scores + 0.02 * ((dist > 1.5) | (dyaw > math.radians(60)))
    flat = np.argsort(scores, axis=None)[:top * 4]
    results = []
    for f in flat:
        ci, yi = np.unravel_index(f, scores.shape)
        start = (float(xs[ci]), float(ys[ci]), float(yaws[yi]))
        if any(math.hypot(start[0] - r[0][0], start[1] - r[0][1]) < 0.3 and
               abs(wrap(start[2] - r[0][2])) < 0.3 for r in results):
            continue
        pose, fit, inl = m.match(pts, start, prior_weight=0.0)
        results.append((pose, fit, inl))
        if len(results) >= top:
            break
    results.sort(key=lambda r: r[1])
    best = results[0]
    rival = next((r for r in results[1:]
                  if math.hypot(r[0][0] - best[0][0], r[0][1] - best[0][1]) > 0.5
                  or abs(wrap(r[0][2] - best[0][2])) > 0.5), None)
    return best, rival


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('map')
    ap.add_argument('--hint', nargs=3, type=float, metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--laser-x', type=float, default=0.27, help='used only if the base_link->laser TF is missing')
    ap.add_argument('--good-fit', type=float, default=0.05, help='m mean point-to-wall distance')
    a = ap.parse_args()
    scans, laser = grab_scans(3, 15.0)
    if not scans:
        print('No /scan received in 15 s (is bringup running?)', file=sys.stderr)
        return 1
    if laser is None:
        print(f'No base_link->laser TF; assuming laser_x={a.laser_x}', file=sys.stderr)
        laser = (a.laser_x, 0.0, 0.0)
    pts = scan_points(scans[-1], laser)
    if pts.shape[1] < 30:
        print('Too few lidar points', file=sys.stderr)
        return 1
    (pose, fit, inl), rival = find(a.map, pts, a.hint)
    print(f'x:={pose[0]:.3f} y:={pose[1]:.3f} yaw:={pose[2]:.3f}')
    print(f'best fit: mean wall distance {fit * 100:.1f} cm, {inl * 100:.0f}% of points within 5 cm',
          file=sys.stderr)
    status = 0
    if fit > a.good_fit:
        print('POOR FIT: the scan does not match the map well here.', file=sys.stderr)
        status = 3
    if rival is not None:
        (rp, rfit, _) = rival
        print(f'next different pose: x={rp[0]:.2f} y={rp[1]:.2f} yaw={rp[2]:.2f} fit {rfit * 100:.1f} cm',
              file=sys.stderr)
        if rfit < fit * 1.25 + 0.005:
            print('AMBIGUOUS: another pose fits almost as well (symmetric track?). '
                  'Use the start line, or pass --hint.', file=sys.stderr)
            status = 3
    return status


if __name__ == '__main__':
    sys.exit(main())
