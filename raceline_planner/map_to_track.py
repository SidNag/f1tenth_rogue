"""Turn a slam_toolbox / map_server occupancy map into a closed reference track.

The output is the TUMFTM reference-track format [x, y, w_tr_right, w_tr_left]
(metres, map frame, unclosed, in driving order), which is what
trajectory_planning_helpers' optimisers take as input.

Method (works for any map whose drivable area is a closed loop around an island):
  1. Threshold the map into free / not-free (unknown counts as not-free).
  2. Keep the connected free region the start pose sits in.
  3. Every not-free blob that the free region fully encloses is a "hole"; the
     largest hole is the inner island. Everything else not-free is the outer wall.
  4. The centerline is the zero level set of
        (distance to inner island) - (distance to outer wall),
     i.e. the curve exactly halfway between the two walls. skimage's
     find_contours returns it as an ordered, sub-pixel, closed polyline.
  5. Orient it so it runs along the start heading and starts next to the start
     pose, smooth it with TUMFTM's spline_approximation, then measure the
     left/right track widths by ray-casting along the normals in the map.
"""
import math
import os

import numpy as np
import yaml
from PIL import Image
from scipy import interpolate, ndimage
from skimage import measure

import trajectory_planning_helpers as tph


class TrackError(RuntimeError):
    """The map cannot be turned into a closed-loop track."""


# ---------------------------------------------------------------------------- map
class OccMap:
    """Occupancy map with pixel <-> map-frame conversions (map_server conventions)."""

    def __init__(self, yaml_path):
        self.yaml_path = os.path.abspath(yaml_path)
        with open(self.yaml_path) as f:
            meta = yaml.safe_load(f)
        img_path = meta['image']
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(self.yaml_path), img_path)
        img = np.array(Image.open(img_path).convert('L')).astype(float)
        self.res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        if len(meta['origin']) > 2 and abs(float(meta['origin'][2])) > 1e-6:
            raise TrackError('rotated map origins (origin yaw != 0) are not supported')
        p_occ = img / 255.0 if int(meta.get('negate', 0)) else (255.0 - img) / 255.0
        self.free = p_occ < float(meta.get('free_thresh', 0.196))
        self.occupied = p_occ > float(meta.get('occupied_thresh', 0.65))
        self.img = img
        self.H, self.W = img.shape

    def to_px(self, xy):
        """Map-frame (x, y) -> fractional (row, col)."""
        xy = np.atleast_2d(xy)
        col = (xy[:, 0] - self.ox) / self.res - 0.5
        row = self.H - 1 - ((xy[:, 1] - self.oy) / self.res - 0.5)
        return np.column_stack((row, col))

    def to_xy(self, rc):
        """Fractional (row, col) -> map-frame (x, y)."""
        rc = np.atleast_2d(rc)
        x = self.ox + (rc[:, 1] + 0.5) * self.res
        y = self.oy + (self.H - 1 - rc[:, 0] + 0.5) * self.res
        return np.column_stack((x, y))

    def extent(self):
        """imshow extent (left, right, bottom, top) in map frame."""
        return (self.ox, self.ox + self.W * self.res, self.oy, self.oy + self.H * self.res)


# ------------------------------------------------------------------- free region
def drivable_region(m, start_xy, cfg):
    """Boolean mask of the free region containing the start pose (small noise filled)."""
    free = m.free.copy()
    res = m.res

    # optional: seal small gaps in the walls so the free region cannot leak out
    seal = float(cfg.get('seal_wall_gaps_m', 0.0))
    if seal > 0:
        r = max(1, int(round(seal / 2 / res)))
        st = ndimage.generate_binary_structure(2, 1)
        blocked = ndimage.binary_closing(~free, structure=st, iterations=r)
        free &= ~blocked

    # fill tiny not-free specks inside the free space (SLAM noise)
    min_area_px = float(cfg.get('min_obstacle_area_m2', 0.02)) / res ** 2
    lab, n = ndimage.label(~free, structure=np.ones((3, 3)))
    if n:
        areas = ndimage.sum(np.ones_like(lab), lab, index=np.arange(1, n + 1))
        border = set(np.unique(np.concatenate((lab[0], lab[-1], lab[:, 0], lab[:, -1])))) - {0}
        small = [i + 1 for i, a in enumerate(areas) if a < min_area_px and (i + 1) not in border]
        free |= np.isin(lab, small)

    # region containing the start (or the nearest free pixel within 0.5 m)
    r0, c0 = np.round(m.to_px(start_xy)[0]).astype(int)
    if not (0 <= r0 < m.H and 0 <= c0 < m.W):
        raise TrackError(f'start pose {tuple(start_xy)} is outside the map')
    if not free[r0, c0]:
        dist, (ri, ci) = ndimage.distance_transform_edt(~free, return_indices=True)
        if dist[r0, c0] * res > 0.5:
            raise TrackError(f'start pose {tuple(start_xy)} is not in free space (nearest free cell '
                             f'{dist[r0, c0] * res:.2f} m away)')
        r0, c0 = ri[r0, c0], ci[r0, c0]
    lab, _ = ndimage.label(free)  # 4-connected: diagonal pixel gaps do not join regions
    return lab == lab[r0, c0]


def split_walls(region, res, min_island_m2):
    """Return (inner_island_mask, outer_wall_mask, info) for a ring-shaped free region."""
    lab, n = ndimage.label(~region, structure=np.ones((3, 3)))
    border = set(np.unique(np.concatenate((lab[0], lab[-1], lab[:, 0], lab[:, -1])))) - {0}
    holes = [i for i in range(1, n + 1) if i not in border]
    if not holes:
        raise TrackError('the free space around the start pose does not loop around an island '
                         '(no enclosed obstacle found). The map may leak through a wall gap: '
                         'try seal_wall_gaps_m, or check the start pose.')
    areas = ndimage.sum(np.ones_like(lab), lab, index=holes)
    order = np.argsort(areas)[::-1]
    if areas[order[0]] * res ** 2 < min_island_m2:
        raise TrackError(f'the largest enclosed obstacle is only {areas[order[0]] * res ** 2:.2f} m^2, so '
                         'the free space around the start does not loop around an island. The map may '
                         'leak through a wall gap (raise seal_wall_gaps_m) or the start pose is wrong.')
    inner_id = holes[order[0]]
    inner = lab == inner_id
    outer = ~region & ~inner
    info = {'n_holes': len(holes), 'island_area_px': float(areas[order[0]]),
            'other_holes_area_px': float(np.sum(areas) - areas[order[0]])}
    return inner, outer, info


# -------------------------------------------------------------------- centerline
def raw_centerline(m, region, min_island_m2=1.0):
    """Closed polyline halfway between the inner island and the outer wall, (N, 2) map frame."""
    inner, outer, info = split_walls(region, m.res, min_island_m2)
    d_in = ndimage.distance_transform_edt(~inner)
    d_out = ndimage.distance_transform_edt(~outer)
    f = d_in - d_out
    f[~region & inner] = -1.0
    f[~region & outer] = 1.0
    contours = [c for c in measure.find_contours(f, 0.0) if np.allclose(c[0], c[-1])]
    if not contours:
        raise TrackError('could not extract a closed centerline')
    c = max(contours, key=len)[:-1]
    return m.to_xy(c), info


def resample_closed(xy, step):
    """Resample a closed (unclosed-array) polyline at ~equal arc-length steps."""
    cl = np.vstack((xy, xy[:1]))
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(cl, axis=0), axis=1))))
    n = max(8, int(round(s[-1] / step)))
    ss = np.linspace(0.0, s[-1], n, endpoint=False)
    return np.column_stack((np.interp(ss, s, cl[:, 0]), np.interp(ss, s, cl[:, 1])))


def orient(xy, start_xy, start_yaw):
    """Reverse if needed so the path follows start_yaw, then roll so it begins nearest the start."""
    i = int(np.argmin(np.linalg.norm(xy - start_xy, axis=1)))
    t = xy[(i + 1) % len(xy)] - xy[i - 1]
    if np.dot(t, [math.cos(start_yaw), math.sin(start_yaw)]) < 0:
        xy = xy[::-1].copy()
        i = len(xy) - 1 - i
    return np.roll(xy, -i, axis=0)


def smooth_closed(xy, sigma, step):
    """Periodic cubic smoothing spline through a closed polyline, resampled at equal arc length.

    sigma: allowed RMS deviation [m] from the input points (splprep s = N * sigma^2).
    """
    tck, _ = interpolate.splprep([xy[:, 0], xy[:, 1]], k=3, s=len(xy) * sigma ** 2, per=1)
    dense = np.array(interpolate.splev(np.linspace(0, 1, 20 * len(xy), endpoint=False), tck)).T
    return resample_closed(dense, step)


def ray_widths(m, region, xy, normals, max_w=5.0):
    """Distance from each point to leaving the free region along +normal (right) and -normal (left)."""
    steps = np.arange(0.0, max_w, m.res / 3.0)

    def cast(sign):
        w = np.full(len(xy), max_w)
        for k, p in enumerate(xy):
            pts = p + sign * steps[:, None] * normals[k]
            rc = np.round(m.to_px(pts)).astype(int)
            ok = (rc[:, 0] >= 0) & (rc[:, 0] < m.H) & (rc[:, 1] >= 0) & (rc[:, 1] < m.W)
            inside = np.zeros(len(pts), bool)
            inside[ok] = region[rc[ok, 0], rc[ok, 1]]
            out = np.flatnonzero(~inside)
            if len(out):
                w[k] = steps[out[0]]
        return w

    return cast(+1.0), cast(-1.0)


def build_reftrack(m, cfg):
    """Full pipeline: map -> TUMFTM reftrack [x, y, w_tr_right, w_tr_left] (unclosed) + debug data."""
    sx, sy, syaw = [float(v) for v in cfg['start_pose']]
    start = np.array([sx, sy])
    region = drivable_region(m, start, cfg)
    raw, info = raw_centerline(m, region, cfg['min_island_area_m2'])
    raw = orient(resample_closed(raw, cfg['stepsize_prep']), start, syaw)

    # smoothing + regular resampling (same idea as TUMFTM spline_approximation: periodic
    # smoothing spline, then equal steps of stepsize_reg). Widths are re-measured below.
    xy = smooth_closed(raw, cfg['smoothing_sigma_m'], cfg['stepsize_reg'])
    xy = orient(xy, start, syaw)
    half = cfg['w_opt'] / 2.0
    safe = clearance_map(m, region) >= half
    reftrack, narrow = qp_widths(m, safe, xy, half)
    _, _, _, normals = tph.calc_splines.calc_splines(path=np.vstack((xy, xy[:1])))
    wr_wall, wl_wall = ray_widths(m, region, xy, normals)
    return reftrack, {'region': region, 'safe': safe, 'raw_centerline': raw, 'n_narrow': int(narrow.sum()),
                      'wall_widths': np.column_stack((wr_wall, wl_wall)), **info}


def qp_widths(m, safe, xy, half):
    """TUMFTM reftrack [x, y, w_tr_right, w_tr_left] for the closed path xy, widths measured on the map.

    TUMFTM only bounds the offset along each normal, so a plain wall-to-wall ray misses convex
    corners (the island corner is diagonal to the normal) and the line can clip them. Instead the
    rays go through `safe` (cells where the car centre has >= half = w_opt/2 clearance to ANY wall),
    then half is added back because opt_min_curv subtracts w_veh/2 again.
    """
    _, _, _, normals = tph.calc_splines.calc_splines(path=np.vstack((xy, xy[:1])))
    w_r, w_l = ray_widths(m, safe, xy, normals)
    narrow = sample(m, safe.astype(np.uint8), xy) == 0
    w_r, w_l = w_r + half, w_l + half
    # A point that is itself too close to a wall: find the nearest safe interval along its normal
    # and make the QP move the line into it (one-sided bounds). If none exists, pin it in place.
    steps = np.arange(0.0, 3.0, m.res / 3.0)
    for k in np.flatnonzero(narrow):
        best = None
        for sign in (+1.0, -1.0):
            ok = sample(m, safe.astype(np.uint8), xy[k] + sign * steps[:, None] * normals[k]).astype(bool)
            enter = np.flatnonzero(ok)
            if not len(enter):
                continue
            a = steps[enter[0]]
            after = np.flatnonzero(~ok[enter[0]:])
            b = steps[enter[0] + after[0] - 1] if len(after) else steps[-1]
            if best is None or a < best[1]:
                best = (sign, a, b)
        if best is None:
            w_r[k] = w_l[k] = half
        elif best[0] > 0:   # safe cells lie to the right: alpha in [a, b]
            w_r[k], w_l[k] = half + best[2], half - best[1]
        else:               # to the left: alpha in [-b, -a]
            w_r[k], w_l[k] = half - best[1], half + best[2]
    return np.column_stack((xy, w_r, w_l)), narrow


def clearance_map(m, region):
    """Distance (m) from every pixel to the nearest non-drivable pixel."""
    return ndimage.distance_transform_edt(region) * m.res


def sample(m, grid, xy):
    rc = np.clip(np.round(m.to_px(xy)).astype(int), 0, [m.H - 1, m.W - 1])
    return grid[rc[:, 0], rc[:, 1]]
