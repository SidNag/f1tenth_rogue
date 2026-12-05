import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from raceline_tracker.core import Tracker, curvature_from_xy, load_path  # noqa: E402


def circle(r=2.0, n=200, ccw=True):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    xy = np.c_[r * np.cos(a), r * np.sin(a)]
    return xy if ccw else xy[::-1]


def test_curvature_sign_and_value():
    assert np.allclose(curvature_from_xy(circle(2.0)), 0.5, atol=1e-3)
    assert np.allclose(curvature_from_xy(circle(2.0, ccw=False)), -0.5, atol=1e-3)


def test_on_path_steer_is_pure_feedforward():
    tr = Tracker(circle(2.0), ff_preview=0.0)
    # on the circle at angle 0, heading +90 deg (counter-clockwise)
    steer, info = tr.step(2.0, 0.0, math.pi / 2, 1.0)
    assert abs(info['cte']) < 1e-6 and abs(info['e_psi']) < 0.02
    assert abs(steer - math.atan(0.34 * 0.5)) < 0.02


def test_feedback_signs():
    xy = np.c_[np.linspace(0, 20, 201), np.zeros(201)]
    tr = Tracker(xy, closed_loop=False)
    s_left, i = tr.step(5.0, 0.3, 0.0, 1.0)      # left of the line -> steer right
    assert i['cte'] > 0 and s_left < 0
    tr.reset()
    s_rot, i = tr.step(5.0, 0.0, 0.2, 1.0)       # pointing left -> steer right
    assert i['e_psi'] > 0 and s_rot < 0


def test_load_tum(tmp_path):
    p = tmp_path / 'r_tum.csv'
    p.write_text('# s_m; x_m; y_m; psi_rad; kappa_radpm; vx_mps; ax_mps2\n'
                 '0;0;0;0;0.1;1.5;0\n0.1;0.1;0;0;0.2;1.4;0\n0.2;0.2;0;0;0.3;1.3;0\n')
    d = load_path(p)
    assert np.allclose(d['xy'][:, 0], [0, 0.1, 0.2])
    assert np.allclose(d['kappa'], [0.1, 0.2, 0.3]) and np.allclose(d['v'], [1.5, 1.4, 1.3])


def test_load_xyv(tmp_path):
    p = tmp_path / 'wp.csv'
    p.write_text('x,y,v\n0,0,1\n1,0,1\n2,1,0.7\n')
    d = load_path(p)
    assert d['kappa'] is None and np.allclose(d['v'], [1, 1, 0.7])


def test_asymmetric_clamp():
    xy = np.c_[np.linspace(0, 20, 201), np.zeros(201)]
    tr = Tracker(xy, closed_loop=False)
    left, _ = tr.step(5.0, -3.0, 0.0, 1.0)       # far right of the line, steer hard left
    tr.reset()
    right, _ = tr.step(5.0, 3.0, 0.0, 1.0)       # far left of the line, steer hard right
    assert abs(left - 0.34) < 1e-9 and abs(right + 0.23) < 1e-9
