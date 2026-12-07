import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from ece484_racing.imu_odom_core import (BiasCalibrator, OdomIntegrator,  # noqa: E402
                                         speed_from_erpm, yaw_rate)

BIAS = (-0.0048, 0.0016, 0.0020)     # measured on car3, rad/s
NOISE = 0.0026


def gyro_for_car_yaw(w, rng):
    """Camera-frame gyro sample for car yaw rate w (camera upright: yaw = -gyro_y)."""
    return (BIAS[0] + rng.gauss(0, 0.02), BIAS[1] - w + rng.gauss(0, NOISE),
            BIAS[2] + rng.gauss(0, 0.005))


def test_speed_from_erpm_matches_vesc_to_odom():
    assert speed_from_erpm(4112.8, 4112.8) == 1.0
    assert speed_from_erpm(-2056.4, 4112.8) == -0.5
    assert speed_from_erpm(100.0, 4112.8) == 0.0          # inside the 0.05 m/s deadband
    assert speed_from_erpm(-4112.8, 4112.8, sign=-1.0) == 1.0   # upstream vesc_to_odom sign


def test_sign_left_turn_is_positive():
    assert yaw_rate((0.0, -0.5, 0.0)) == 0.5              # CCW (left) seen from above
    assert yaw_rate((0.0, 0.5, 0.0)) == -0.5


def test_bias_calibration_still_and_restart_on_motion():
    rng = random.Random(1)
    c = BiasCalibrator(duration=2.0)
    b, t = None, 0.0
    for _ in range(100):                                  # 0.5 s, then the car moves
        assert c.add(t, gyro_for_car_yaw(0.0, rng)) is None
        t += 0.005
    assert c.add(t, gyro_for_car_yaw(0.0, rng), moving=True) is None
    assert c.restarts == 1
    while b is None:
        t += 0.005
        b = c.add(t, gyro_for_car_yaw(0.0, rng))
    assert t > 2.5
    assert all(abs(b[i] - BIAS[i]) < 0.003 for i in range(3))


def test_calibration_rejects_rotation():
    rng = random.Random(2)
    c = BiasCalibrator(duration=2.0)
    for k in range(1000):
        assert c.add(k * 0.005, gyro_for_car_yaw(0.3, rng)) is None


def test_hand_rotation_like_car3_test():
    """Still 3 s, turn 90 deg left in ~1.5 s, still: heading ends at +90 and stays."""
    rng = random.Random(3)
    c = BiasCalibrator(duration=2.0)
    o = OdomIntegrator()
    bias, t = None, 0.0
    while t < 20.0:
        w = math.radians(60.0) if 3.0 <= t < 4.5 else 0.0
        g = gyro_for_car_yaw(w, rng)
        if bias is None:
            bias = c.add(t, g)
        else:
            o.add_gyro(t, yaw_rate(g, bias=bias))
        t += 0.005
    assert abs(math.degrees(o.yaw) - 90.0) < 1.0
    assert abs(o.x) < 1e-9 and abs(o.y) < 1e-9           # no wheel speed, no translation


def test_drive_circle_closes():
    """1 m/s at 0.5 rad/s for one full turn: back at the start (radius 2 m)."""
    o = OdomIntegrator()
    w, v, t = 0.5, 1.0, 0.0
    T = 2 * math.pi / w
    while t <= T + 1e-9:
        o.set_speed(t, v)
        o.add_gyro(t, w)
        t += 0.005
    assert math.hypot(o.x, o.y) < 0.02
    assert abs(math.atan2(math.sin(o.yaw), math.cos(o.yaw))) < 0.01


def test_stale_wheel_speed_stops_translation():
    o = OdomIntegrator(speed_timeout=0.2)
    o.set_speed(0.0, 1.0)
    for k in range(1, 201):                               # 1 s of gyro, speed never updated
        o.add_gyro(k * 0.005, 0.0)
    assert 0.15 < o.x < 0.25


def test_calibration_needs_enough_samples():
    """A burst of frames whose timestamps span 2 s must not finish calibration early."""
    c = BiasCalibrator(duration=2.0, min_samples=320)
    assert all(c.add(k * 0.05, (0.0, 0.001, 0.0)) is None for k in range(100))
    b = None
    k = 100
    while b is None:
        b = c.add(k * 0.05, (0.0, 0.001, 0.0))
        k += 1
    assert c.n >= 320
