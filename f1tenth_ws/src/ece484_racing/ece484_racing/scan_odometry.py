"""Lidar-only odometry: match each scan against a recent keyframe scan (no map, no wheels).

Used by steer_calibrate to measure the car's real turning radius independently of the VESC's
wheel odometry (whose yaw comes from the commanded servo angle, i.e. from the model being
calibrated). Pure numpy/scipy.
"""
import math

import numpy as np
from scipy import ndimage


def scan_points(ranges, angle_min, angle_inc, laser_x=0.27, step=2, rmin=0.15, rmax=8.0):
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > rmin) & (r < rmax) & ((np.arange(len(r)) % step) == 0)
    return np.vstack((laser_x + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])))


class ScanOdometry:
    def __init__(self, res=0.03, clip=0.25, keyframe_dist=0.3, keyframe_yaw=0.25):
        self.res, self.clip = res, clip
        self.kf_dist, self.kf_yaw = keyframe_dist, keyframe_yaw
        self.pose = (0.0, 0.0, 0.0)     # current pose in the odometry frame
        self.kf_pose = None
        self.df = None
        self.fit = None

    def _make_keyframe(self, pts):
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        gx = self.pose[0] + c * pts[0] - s * pts[1]
        gy = self.pose[1] + s * pts[0] + c * pts[1]
        self.ox, self.oy = gx.min() - 1.0, gy.min() - 1.0
        w = int((gx.max() + 1.0 - self.ox) / self.res) + 1
        h = int((gy.max() + 1.0 - self.oy) / self.res) + 1
        occ = np.zeros((h, w), bool)
        occ[((gy - self.oy) / self.res).astype(int), ((gx - self.ox) / self.res).astype(int)] = True
        self.df = np.minimum(ndimage.distance_transform_edt(~occ) * self.res, self.clip)
        self.kf_pose = self.pose

    def _cost(self, pts, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        gx = x + c * pts[0] - s * pts[1]
        gy = y + s * pts[0] + c * pts[1]
        j = ((gx - self.ox) / self.res).astype(np.int64)
        i = ((gy - self.oy) / self.res).astype(np.int64)
        h, w = self.df.shape
        ok = (i >= 0) & (i < h) & (j >= 0) & (j < w)
        d = np.full(len(gx), self.clip)
        d[ok] = self.df[i[ok], j[ok]]
        return float(d.mean())

    def update(self, pts, guess=None):
        """Add a scan (2xN points in base_link). guess: predicted relative motion (dx, dy, dyaw)."""
        if self.df is None:
            self._make_keyframe(pts)
            return self.pose
        p = self.pose
        if guess is not None:
            c, s = math.cos(p[2]), math.sin(p[2])
            p = (p[0] + c * guess[0] - s * guess[1], p[1] + s * guess[0] + c * guess[1], p[2] + guess[2])
        best = (self._cost(pts, *p), *p)
        for step, ystep in ((0.04, 0.04), (0.02, 0.02), (0.01, 0.01), (0.005, 0.005), (0.0025, 0.0025)):
            improved = True
            while improved:
                improved = False
                for dx, dy, dz in ((step, 0, 0), (-step, 0, 0), (0, step, 0), (0, -step, 0),
                                   (0, 0, ystep), (0, 0, -ystep)):
                    cand = (best[1] + dx, best[2] + dy, best[3] + dz)
                    v = self._cost(pts, *cand)
                    if v < best[0] - 1e-8:
                        best, improved = (v, *cand), True
        self.fit = best[0]
        self.pose = best[1:]
        kx, ky, kyaw = self.kf_pose
        if math.hypot(self.pose[0] - kx, self.pose[1] - ky) > self.kf_dist or abs(self.pose[2] - kyaw) > self.kf_yaw:
            self._make_keyframe(pts)
        return self.pose


def curvature_from_track(poses):
    """Least-squares curvature (1/m, left > 0) of a driven track: d(yaw)/d(s).

    poses: (N, 3) array of x, y, yaw along a steady-steering segment.
    """
    p = np.asarray(poses)
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p[:, :2], axis=0).T))]
    yaw = np.unwrap(p[:, 2])
    if s[-1] < 0.3:
        return None, s[-1]
    k = np.polyfit(s, yaw, 1)[0]
    return float(k), float(s[-1])
