"""Curvature feedforward + Stanley-style feedback path tracking (no ROS in here).

The ROS node (tracker_node.py) and the offline check (tools/check_tracker.py) both use
this module, so the offline replay runs exactly the control law that runs on the car.

Control law, evaluated at the reference point P = base_link + ref_offset * heading
(ref_offset = wheelbase puts P on the front axle, as in Stanley):

    project P onto the path -> arc length s, signed cross-track error e (left of path > 0),
                               path heading psi_ref(s)
    e_psi   = wrap(yaw - psi_ref)                          (car points left of the path > 0)
    delta   = ff_gain * atan(L * kappa_ref(s + ff_preview))     feedforward: the raceline's curvature
            - k_heading * e_psi                                 feedback: heading error
            - atan(k_cte * e / (k_soft + v))                    feedback: cross-track error
    delta   = clamp(delta, -max_right_steer, max_left_steer)   (servo: 0.34 left, 0.23 right)

On the path with no error only the feedforward term is left, so the car steers exactly the
curvature the raceline planner designed. The feedback terms pull it back when it is off.
ff_preview evaluates the curvature a little ahead to cover the steering servo's lag.
"""
import csv
import math
import os

import numpy as np


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


_X = ('x', 'x_m')
_Y = ('y', 'y_m')
_V = ('v', 'vx', 'vx_mps', 'speed', 'v_mps')
_K = ('kappa', 'kappa_radpm', 'k', 'curvature')


def _find(names, options):
    for i, n in enumerate(names):
        if n in options:
            return i
    return None


def load_path(path):
    """Read a raceline/waypoint CSV.

    Accepts the raceline planner's TUM file (``# s_m; x_m; y_m; psi_rad; kappa_radpm; vx_mps;
    ax_mps2``, ';'-separated) and plain ``x,y[,v][,...]`` CSVs (header optional, ',' or ';').
    Columns are matched by header name when there is one; otherwise x, y, v are columns 0, 1, 2.
    Returns dict(xy=(N,2), v=(N,) or None, kappa=(N,) or None).
    """
    header = None
    rows = []
    with open(os.path.expanduser(path)) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            sep = ';' if ';' in line else ','
            if line.startswith('#'):
                if header is None:
                    header = [c.strip().lower() for c in line.lstrip('#').split(sep)]
                continue
            cells = next(csv.reader([line], delimiter=sep))
            try:
                rows.append([float(c) for c in cells])
            except ValueError:
                if header is None:
                    header = [c.strip().lower() for c in cells]
    if len(rows) < 3:
        raise RuntimeError(f'{path}: need at least 3 waypoints, got {len(rows)}')
    width = min(len(r) for r in rows)
    data = np.array([r[:width] for r in rows])
    if header is not None and len(header) >= width and _find(header, _X) is not None:
        ix, iy = _find(header, _X), _find(header, _Y)
        iv, ik = _find(header, _V), _find(header, _K)
    else:
        ix, iy, iv, ik = 0, 1, (2 if width >= 3 else None), None
    return {
        'xy': data[:, [ix, iy]],
        'v': data[:, iv] if iv is not None and iv < width else None,
        'kappa': data[:, ik] if ik is not None and ik < width else None,
    }


def curvature_from_xy(xy, closed=True, smooth=5):
    """Signed curvature (left turn > 0) from heading change per arc length.

    smooth: width (points) of a moving average applied to the result, 1 = none.
    """
    n = len(xy)
    if closed:
        nxt, prv = np.roll(xy, -1, axis=0), np.roll(xy, 1, axis=0)
    else:
        nxt = np.vstack((xy[1:], 2 * xy[-1] - xy[-2]))
        prv = np.vstack((2 * xy[0] - xy[1], xy[:-1]))
    h1 = np.arctan2(*(xy - prv).T[::-1])
    h2 = np.arctan2(*(nxt - xy).T[::-1])
    dh = (h2 - h1 + np.pi) % (2 * np.pi) - np.pi
    ds = 0.5 * (np.linalg.norm(xy - prv, axis=1) + np.linalg.norm(nxt - xy, axis=1))
    k = dh / np.maximum(ds, 1e-9)
    if smooth > 1:
        w = np.ones(int(smooth)) / int(smooth)
        if closed:
            pad = int(smooth)
            k = np.convolve(np.r_[k[-pad:], k, k[:pad]], w, mode='same')[pad:pad + n]
        else:
            k = np.convolve(k, w, mode='same')
    return k


class Tracker:
    """Path + control law. Call reset() when the car is moved, step() every tick."""

    def __init__(self, xy, kappa=None, speeds=None, closed_loop=True, wheelbase=0.34,
                 max_left_steer=0.34, max_right_steer=0.23, k_cte=1.0, k_soft=0.5, k_heading=0.6, ff_gain=1.0,
                 ff_preview=0.1, ref_offset=0.0, kappa_smooth=5, search_window=50,
                 relocalize_dist=1.0):
        xy = np.asarray(xy, float)
        if closed_loop and len(xy) > 3 and np.linalg.norm(xy[0] - xy[-1]) < 1e-3:
            xy = xy[:-1]  # drop a duplicated closing point
            kappa = None if kappa is None else np.asarray(kappa)[:-1]
            speeds = None if speeds is None else np.asarray(speeds)[:-1]
        self.xy, self.n, self.closed = xy, len(xy), closed_loop
        self.kappa_from_csv = kappa is not None
        self.kappa = (np.asarray(kappa, float) if kappa is not None
                      else curvature_from_xy(xy, closed_loop, kappa_smooth))
        self.speeds = None if speeds is None else np.asarray(speeds, float)
        nxt = np.roll(xy, -1, axis=0) if closed_loop else np.vstack((xy[1:], 2 * xy[-1] - xy[-2]))
        self.seg = nxt - xy                                    # segment i: point i -> i+1
        self.seg_len = np.linalg.norm(self.seg, axis=1)
        self.seg_psi = np.arctan2(self.seg[:, 1], self.seg[:, 0])
        prev = np.roll(self.seg_psi, 1) if closed_loop else np.r_[self.seg_psi[0], self.seg_psi[:-1]]
        self.pt_psi = prev + 0.5 * ((self.seg_psi - prev + np.pi) % (2 * np.pi) - np.pi)
        if not closed_loop:
            self.pt_psi[-1] = self.seg_psi[-2]
        self.s = np.r_[0.0, np.cumsum(self.seg_len)]           # s[i] at point i, s[n] = lap
        self.length = self.s[-1] if closed_loop else self.s[-2]
        self.L = wheelbase
        self.max_left_steer, self.max_right_steer = max_left_steer, max_right_steer
        self.k_cte, self.k_soft, self.k_heading = k_cte, k_soft, k_heading
        self.ff_gain, self.ff_preview, self.ref_offset = ff_gain, ff_preview, ref_offset
        self.search_window, self.relocalize_dist = search_window, relocalize_dist
        self.idx = None

    def reset(self):
        self.idx = None

    # -------------------------------------------------------------- geometry
    def nearest(self, px, py):
        """Closest waypoint index, searching a window ahead of the last one (like pure_pursuit)."""
        if self.idx is not None:
            ahead = self.idx + np.arange(-2, self.search_window)
            cand = ahead % self.n if self.closed else ahead[(ahead >= 0) & (ahead < self.n)]
            d2 = np.sum((self.xy[cand] - (px, py)) ** 2, axis=1)
            k = int(np.argmin(d2))
            if d2[k] <= self.relocalize_dist ** 2:
                self.idx = int(cand[k])
                return self.idx
        self.idx = int(np.argmin(np.sum((self.xy - (px, py)) ** 2, axis=1)))
        return self.idx

    def project(self, px, py):
        """Foot point on the path: (segment index, fraction t, s, signed cte, psi_ref)."""
        i = self.nearest(px, py)
        best = None
        for j in (i - 1, i):
            if self.closed:
                j %= self.n
            elif j < 0 or j > self.n - 2:
                continue
            d, L2 = self.seg[j], max(self.seg_len[j] ** 2, 1e-12)
            t = min(1.0, max(0.0, ((px - self.xy[j, 0]) * d[0] + (py - self.xy[j, 1]) * d[1]) / L2))
            fx, fy = self.xy[j] + t * d
            dist2 = (px - fx) ** 2 + (py - fy) ** 2
            if best is None or dist2 < best[0]:
                best = (dist2, j, t, fx, fy)
        _, j, t, fx, fy = best
        d = self.seg[j]
        cross = d[0] * (py - fy) - d[1] * (px - fx)            # > 0: point is left of the path
        cte = math.copysign(math.sqrt(best[0]), cross) if best[0] > 0 else 0.0
        # heading: interpolate vertex headings so it is continuous across vertices
        jn = (j + 1) % self.n if self.closed else j + 1
        psi = self.pt_psi[j] + t * wrap(self.pt_psi[jn] - self.pt_psi[j])
        s = self.s[j] + t * self.seg_len[j]
        return j, t, s, cte, psi, (fx, fy)

    def at_s(self, values, s):
        """Linear interpolation of a per-waypoint array at arc length s."""
        if self.closed:
            s %= self.length
            xp = self.s
            fp = np.r_[values, values[:1]]
        else:
            s = min(max(s, 0.0), self.length)
            xp, fp = self.s[:-1], values
        return float(np.interp(s, xp, fp))

    # --------------------------------------------------------------- control
    def step(self, x, y, yaw, v):
        """Steering command for the car at (x, y, yaw) moving at v. Returns (steer, info dict)."""
        px = x + self.ref_offset * math.cos(yaw)
        py = y + self.ref_offset * math.sin(yaw)
        j, t, s, cte, psi, foot = self.project(px, py)
        e_psi = wrap(yaw - psi)
        kappa = self.at_s(self.kappa, s + self.ff_preview)
        ff = self.ff_gain * math.atan(self.L * kappa)
        fb_head = -self.k_heading * e_psi
        fb_cte = -math.atan2(self.k_cte * cte, self.k_soft + abs(v))
        steer = max(-self.max_right_steer, min(self.max_left_steer, ff + fb_head + fb_cte))
        info = {'idx': j, 's': s, 'cte': cte, 'e_psi': e_psi, 'kappa': kappa, 'ff': ff,
                'fb_head': fb_head, 'fb_cte': fb_cte, 'foot': foot}
        return steer, info

    def speed_at(self, s, default):
        if self.speeds is None:
            return default
        return self.at_s(self.speeds, s)
