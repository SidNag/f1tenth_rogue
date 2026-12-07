"""Bag check for imu_odom: replay /sensors/core + /scan, synthesize the gyro, compare headings.

No real gyro was recorded in our bags, so the "gyro" is the yaw rate of lidar scan odometry
(ScanOdometry) plus car3's measured RealSense bias and noise. That makes this a test of the
imu_odom plumbing (ERPM speed, bias calibration, integration at 200 Hz, staleness, sign), not of
the gyro itself; the hand-rotation test on the car covers that.

Usage: python3 imu_odom_bag_test.py <bag_dir> [speed_to_erpm_gain] [erpm_sign]
  erpm_sign: +1 for bags from 12-05 on (car3's patched vesc_to_odom), -1 for older bags
"""
import math
import os
import random
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..'))
from ece484_racing.imu_odom_core import (BiasCalibrator, OdomIntegrator,  # noqa: E402
                                         speed_from_erpm, yaw_rate)
from ece484_racing.scan_odometry import ScanOdometry, scan_points  # noqa: E402


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/odom', '/sensors/core']))
    out = []
    while r.has_next():
        topic, data, t = r.read_next()
        out.append((t * 1e-9, topic, deserialize_message(data, get_message(types[topic]))))
    return out


def main():
    bag = sys.argv[1]
    gain = float(sys.argv[2]) if len(sys.argv) > 2 else 4112.8
    sgn = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    msgs = read(bag)
    # Our car bags start on the boot clock (1970) until NTP jumps it: keep the part after the jump.
    tmax = max(m[0] for m in msgs)
    msgs = [m for m in msgs if m[0] > tmax - 86400.0]
    t0 = msgs[0][0]
    so = ScanOdometry()
    scan_yaw, core, wheel = [], [], []
    for t, topic, m in msgs:
        if topic == '/scan':
            so.update(scan_points(m.ranges, m.angle_min, m.angle_increment))
            scan_yaw.append((t - t0, so.pose[2], so.pose[0], so.pose[1]))
        elif topic == '/sensors/core':
            core.append((t - t0, m.state.speed))
        else:
            q = m.pose.pose.orientation
            wheel.append((t - t0, 2 * math.atan2(q.z, q.w), m.pose.pose.position.x,
                          m.pose.pose.position.y))
    st = np.array([s[0] for s in scan_yaw])
    sy = np.unwrap([s[1] for s in scan_yaw])

    # 200 Hz synthetic gyro: 3 s still prefix for calibration, then scan-odometry yaw rate.
    rng = random.Random(0)
    bias = (-0.0048, 0.0016, 0.0020)
    pre = 3.0
    ts = np.arange(st[0], st[-1], 0.005)
    w = np.gradient(np.interp(ts, st, sy), ts)
    gyro = [(t - pre - st[0], (bias[0], bias[1], bias[2])) for t in np.arange(0, pre, 0.005)]
    gyro += [(t, (bias[0] + rng.gauss(0, 0.02), bias[1] - wi + rng.gauss(0, 0.0026),
                  bias[2] + rng.gauss(0, 0.005))) for t, wi in zip(ts, w)]
    gyro = [(t, tuple(g[i] + (rng.gauss(0, 0.0026) if t < st[0] else 0) for i in range(3)))
            for t, g in gyro]

    cal, o, b, ci = BiasCalibrator(), OdomIntegrator(), None, 0
    path = []
    for t, g in gyro:
        while ci < len(core) and core[ci][0] <= t:
            o.set_speed(core[ci][0], speed_from_erpm(core[ci][1], gain, sign=sgn))
            ci += 1
        if b is None:
            b = cal.add(t, g)
            continue
        if t >= st[0]:
            o.add_gyro(t, yaw_rate(g, bias=b))
            path.append((t, o.yaw, o.x, o.y))

    dist = sum(abs(speed_from_erpm(v, gain, sign=sgn)) * 0.02 for _, v in core)
    print(f'bag {os.path.basename(bag.rstrip("/"))}: {st[-1] - st[0]:.0f} s, '
          f'wheel distance {dist:.1f} m, bias err {[round(b[i] - bias[i], 5) for i in range(3)]}')
    pt = np.array([p[0] for p in path])
    for name, tr in (('imu_odom', path), ('vesc_to_odom', wheel)):
        tt = np.array([p[0] for p in tr])
        y = np.unwrap([p[1] for p in tr])
        y = y - np.interp(st[0], tt, y)
        ref = np.interp(tt, st, sy) - sy[0]
        err = np.degrees(np.abs(y - ref))
        x = np.array([p[2] for p in tr])
        yy = np.array([p[3] for p in tr])
        print(f'  {name:13s} heading vs scan odom: mean {err.mean():6.1f} deg, max {err.max():6.1f} deg, '
              f'end {err[-1]:6.1f} deg; end pos ({x[-1]:6.2f}, {yy[-1]:6.2f})')
    print(f'  scan odom     end pos ({scan_yaw[-1][2]:6.2f}, {scan_yaw[-1][3]:6.2f}) [{len(pt)} imu poses]')


if __name__ == '__main__':
    main()
