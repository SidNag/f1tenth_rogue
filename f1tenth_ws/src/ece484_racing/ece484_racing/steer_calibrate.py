"""Steering + speed calibration from the lidar alone (ros2 run ece484_racing steer_calibrate).

Why: on 12-05 the bags showed the VESC model is off. Servo 0.16 (model 0.34 rad left) really turns
~0.43 rad, servo 0.85 (model 0.23 rad right) ~0.31 rad, and wheel odometry undercounts distance
~10 %. Wheel odometry, SLAM, AMCL, the planner and every controller use that model.

Live procedure (needs bringup running, an open floor about 3 m x 3 m with walls or objects in lidar
range, and someone holding the joystick):
  for each step (straight, full left, half left, full right, half right):
      release RB, put the car where it has ~2.5 m of room, then HOLD RB:
      the car drives that fixed steering at `speed` (startup kick like the controllers) for
      `distance` metres measured by lidar scan matching, then stops. Releasing RB stops it at once.
  The car only moves while RB is held (released for >0.3 s = stop) and LB gives manual control.
Then it fits the servo -> wheel-angle line on each side and the speed gain, prints the results and
writes car/config/steering.yaml (read by pure_pursuit, raceline_tracker, rogue_mapping_car and
map_plan_race.sh). With apply:=true it also writes steering_angle_to_servo_gain/offset and
speed_to_erpm_gain into car/config/vesc_car.yaml (a .bak copy is kept); restart bringup after.

Offline: `ros2 run ece484_racing steer_calibrate --ros-args -p from_bag:=<bag>` runs the same
analysis on a recorded bag (teleop or controller driving, needs /scan, /odom and
/commands/servo/position) and prints/writes the same results.
"""
import math
import os
import shutil
import signal
import time
from pathlib import Path

import numpy as np
import yaml

from ece484_racing.scan_odometry import ScanOdometry, curvature_from_track, scan_points

L = 0.34


def clip(v, lo, hi):
    return max(lo, min(hi, v))


# ---------------------------------------------------------------- analysis
def analyze(segments, vesc, wheelbase=L):
    """segments: list of dicts with servo (clipped value actually sent), track (N x 3 lidar poses),
    wheel_dist and lidar_dist (m). Returns the calibration dict."""
    gain0 = vesc['steering_angle_to_servo_gain']
    off0 = vesc['steering_angle_to_servo_offset']
    pts, ratios = [], []
    for s in segments:
        k, dist = curvature_from_track(s['track'])
        if k is None:
            continue
        pts.append((s['servo'], math.atan(wheelbase * k), dist))
        if s['wheel_dist'] > 0.3:
            ratios.append(s['lidar_dist'] / s['wheel_dist'])
    if len(pts) < 3:
        raise RuntimeError(f'need at least 3 usable steady segments, got {len(pts)}')
    p = np.array(pts)
    # one line servo = gain * angle + offset through all points (what the VESC can represent) ...
    A = np.vstack((p[:, 1], np.ones(len(p)))).T
    gain, offset = np.linalg.lstsq(A, p[:, 0], rcond=None)[0]
    # ... plus each side's own gain through that offset, for the residual asymmetry
    left, right = p[p[:, 1] > 0.02], p[p[:, 1] < -0.02]
    def side_gain(q):
        return float(np.sum((q[:, 0] - offset) * q[:, 1]) / np.sum(q[:, 1] ** 2)) if len(q) else gain
    g_left, g_right = side_gain(left), side_gain(right)
    smin, smax = vesc['servo_min'], vesc['servo_max']
    max_left = (smin - offset) / g_left          # actual wheel angle at the servo limits
    max_right = -(smax - offset) / g_right
    out = {
        'steering_angle_to_servo_gain': round(float(gain), 4),
        'steering_angle_to_servo_offset': round(float(offset), 4),
        'max_left_steer': round(float(max_left), 3),
        'max_right_steer': round(float(max_right), 3),
        # commanded angle (with the new single gain) per actual angle on each side
        'left_scale': round(float(g_left / gain), 3),
        'right_scale': round(float(g_right / gain), 3),
        'samples': [[round(float(a), 3), round(float(b), 3), round(float(c), 2)] for a, b, c in pts],
        'previous': {'steering_angle_to_servo_gain': gain0, 'steering_angle_to_servo_offset': off0,
                     'speed_to_erpm_gain': vesc['speed_to_erpm_gain']},
    }
    if ratios:
        ratio = float(np.median(ratios))
        out['speed_to_erpm_gain'] = round(vesc['speed_to_erpm_gain'] / ratio, 1)
        out['lidar_over_wheel_distance'] = round(ratio, 3)
    return out


def segments_from_rows(rows, min_len=0.6, skip=0.3):
    """rows: (t, x, y, yaw, servo, wheel_x, wheel_y, wheel_v). Steady-servo forward segments."""
    a = np.asarray(rows)
    segs, i = [], 0
    while i < len(a):
        j = i
        while j + 1 < len(a) and abs(a[j + 1, 4] - a[i, 4]) < 0.01 and a[j + 1, 7] > 0.15:
            j += 1
        w = a[i:j + 1]
        if len(w) > 10:
            s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(w[:, 1:3], axis=0).T))]
            w2 = w[s >= skip]
            if len(w2) > 5:
                ls = float(np.sum(np.hypot(*np.diff(w2[:, 1:3], axis=0).T)))
                ws = float(np.sum(np.hypot(*np.diff(w2[:, 5:7], axis=0).T)))
                if ls >= min_len:
                    segs.append({'servo': float(w2[:, 4].mean()), 'track': w2[:, 1:4],
                                 'lidar_dist': ls, 'wheel_dist': ws})
        i = j + 1
    return segs


def read_vesc(path):
    d = yaml.safe_load(Path(path).read_text())['/**']['ros__parameters']
    return {k: float(d[k]) for k in ('steering_angle_to_servo_gain', 'steering_angle_to_servo_offset',
                                      'speed_to_erpm_gain', 'servo_min', 'servo_max')}


def write_results(res, car_dir, vesc_path, apply):
    out = Path(car_dir) / 'config' / 'steering.yaml'
    out.parent.mkdir(parents=True, exist_ok=True)
    header = (f'# Written by steer_calibrate on {time.strftime("%Y-%m-%d %H:%M")}.\n'
              '# Actual wheel angles [rad] at the servo limits and commanded/actual scale per side,\n'
              '# relative to the steering_angle_to_servo_gain below. samples: [servo, actual rad, metres].\n')
    out.write_text(header + yaml.safe_dump(res, sort_keys=False))
    msg = [f'wrote {out}']
    if apply:
        text = Path(vesc_path).read_text()
        shutil.copy(vesc_path, str(vesc_path) + time.strftime('.bak_%m%d_%H%M'))
        import re
        for key in ('steering_angle_to_servo_gain', 'steering_angle_to_servo_offset', 'speed_to_erpm_gain'):
            if key in res:
                text, n = re.subn(rf'^(\s*{key}:\s*)[-0-9.eE]+', rf'\g<1>{res[key]}', text, count=1, flags=re.M)
                if n != 1:
                    raise RuntimeError(f'could not update {key} in {vesc_path}')
        Path(vesc_path).write_text(text)
        msg.append(f'updated {vesc_path} (backup kept); restart bringup for it to take effect')
    return msg


def report(res):
    p = res['previous']
    lines = ['', 'servo -> measured wheel angle:']
    for s, a, d in res['samples']:
        model = (s - p['steering_angle_to_servo_offset']) / p['steering_angle_to_servo_gain']
        lines.append(f'  servo {s:.3f}: old model {model:+.3f} rad, measured {a:+.3f} rad '
                     f'(radius {abs(L / math.tan(a)) if abs(a) > 1e-3 else float("inf"):.2f} m, {d:.1f} m driven)')
    lines += ['',
              f"steering_angle_to_servo_gain   {p['steering_angle_to_servo_gain']} -> {res['steering_angle_to_servo_gain']}",
              f"steering_angle_to_servo_offset {p['steering_angle_to_servo_offset']} -> {res['steering_angle_to_servo_offset']}",
              f"full lock: left {res['max_left_steer']} rad, right {res['max_right_steer']} rad "
              f"(scales L {res['left_scale']} / R {res['right_scale']})"]
    if 'speed_to_erpm_gain' in res:
        lines.append(f"speed_to_erpm_gain {p['speed_to_erpm_gain']} -> {res['speed_to_erpm_gain']} "
                     f"(lidar/wheel distance {res['lidar_over_wheel_distance']})")
    return '\n'.join(lines)


def rows_from_bag(bag, servo_min=0.15, servo_max=0.85):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/odom', '/commands/servo/position']))
    so, rows, servo, last, prev = ScanOdometry(), [], None, None, None
    while r.has_next():
        topic, data, t = r.read_next()
        m = deserialize_message(data, get_message(types[topic]))
        if topic == '/commands/servo/position':
            servo = clip(m.data, servo_min, servo_max)   # what the VESC driver actually sends
            continue
        if topic == '/odom':
            q = m.pose.pose.orientation
            last = (m.pose.pose.position.x, m.pose.pose.position.y,
                    math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), m.twist.twist.linear.x)
            continue
        if last is None or servo is None:
            continue
        guess = None
        if prev is not None:
            dx, dy = last[0] - prev[0], last[1] - prev[1]
            c, s = math.cos(-prev[2]), math.sin(-prev[2])
            guess = (c * dx - s * dy, s * dx + c * dy, math.remainder(last[2] - prev[2], 2 * math.pi))
        prev = last
        x, y, yaw = so.update(scan_points(m.ranges, m.angle_min, m.angle_increment), guess)
        rows.append((t * 1e-9, x, y, yaw, servo, last[0], last[1], last[3]))
    return rows


# ------------------------------------------------------------------- live node
def main(args=None):
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Joy, LaserScan
    from std_msgs.msg import Float64
    from vesc_msgs.msg import VescStateStamped

    from ece484_racing.startup_profile import StartupProfile

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = Node('steer_calibrate')
    p = node.declare_parameter
    car_dir = p('car_dir', os.environ.get('F1TENTH_CAR_DIR', str(Path.home() / 'f1tenth_rogue/f1tenth_ws/car'))).value
    vesc_path = p('vesc_config', str(Path(car_dir) / 'config' / 'vesc_car.yaml')).value
    from_bag = p('from_bag', '').value
    apply = bool(p('apply', False).value)
    speed = float(p('speed', 0.6).value)
    distance = float(p('distance', 2.0).value)
    log = node.get_logger()
    vesc = read_vesc(vesc_path)

    if from_bag:
        log.info(f'Analysing {from_bag} (this takes about a minute per 10 minutes of bag)')
        res = analyze(segments_from_rows(rows_from_bag(from_bag, vesc['servo_min'], vesc['servo_max'])), vesc)
        print(report(res))
        for m in write_results(res, car_dir, vesc_path, apply):
            print(m)
        rclpy.shutdown()
        return

    g, o = vesc['steering_angle_to_servo_gain'], vesc['steering_angle_to_servo_offset']
    full_left = (vesc['servo_min'] - o) / g + 0.0      # commanded angles that reach the servo limits
    full_right = (vesc['servo_max'] - o) / g
    steps = [('straight', 0.0), ('full left', full_left), ('half left', full_left / 2),
             ('full right', full_right), ('half right', full_right / 2)]
    state = {'rb': False, 'rb_time': 0.0, 'released_once': False, 'odom': None, 'motor': 0.0, 'servo': o}
    so = ScanOdometry()
    profile = StartupProfile()
    pub = node.create_publisher(AckermannDriveStamped, '/drive', 10)

    def joy_cb(m):
        rb = len(m.buttons) > 5 and m.buttons[5] == 1
        lb = len(m.buttons) > 4 and m.buttons[4] == 1
        if not rb:
            state['released_once'] = True
        state['rb'] = rb and not lb and state['released_once']
        state['rb_time'] = time.monotonic()

    def odom_cb(m):
        q = m.pose.pose.orientation
        state['odom'] = (m.pose.pose.position.x, m.pose.pose.position.y,
                         math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                         m.twist.twist.linear.x)

    def core_cb(m):
        profile.on_motor(m.state.speed, m.state.fault_code, time.monotonic())

    def servo_cb(m):
        state['servo'] = clip(m.data, vesc['servo_min'], vesc['servo_max'])

    rows = []
    state['scan'] = None

    def scan_cb(m):
        state['scan'] = m

    node.create_subscription(Joy, '/joy', joy_cb, 10)
    node.create_subscription(Odometry, '/odom', odom_cb, 10)
    node.create_subscription(VescStateStamped, '/sensors/core', core_cb, 10)
    node.create_subscription(Float64, '/commands/servo/position', servo_cb, 10)
    node.create_subscription(LaserScan, '/scan', scan_cb, qos_profile_sensor_data)

    def drive(v, steer):
        msg = AckermannDriveStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.drive.speed, msg.drive.steering_angle = float(v), float(steer)
        pub.publish(msg)

    def held():
        return state['rb'] and time.monotonic() - state['rb_time'] < 0.3

    try:
        print(__doc__.split('Offline:')[0])
        for name, steer in steps:
            print(f'\n== {name}: commanded {steer:+.3f} rad. Release RB, give the car ~2.5 m of room, then HOLD RB.')
            while held():                    # wait for a release ...
                rclpy.spin_once(node, timeout_sec=0.02)
                drive(0.0, 0.0)
            while not held():                # ... then a fresh press
                rclpy.spin_once(node, timeout_sec=0.02)
                drive(0.0, steer)            # pre-set the wheels while stopped
            profile.reset(reset_budget=True)
            so, seg, prev, last_scan = ScanOdometry(), [], None, None
            start = time.monotonic()
            while held():
                rclpy.spin_once(node, timeout_sec=0.01)
                v = profile.command(speed, time.monotonic())
                drive(v, steer)
                m, od = state['scan'], state['odom']
                if m is not None and m is not last_scan and od is not None:
                    last_scan = m
                    guess = None
                    if prev is not None:
                        dx, dy = od[0] - prev[0], od[1] - prev[1]
                        c, s = math.cos(-prev[2]), math.sin(-prev[2])
                        guess = (c * dx - s * dy, s * dx + c * dy, math.remainder(od[2] - prev[2], 2 * math.pi))
                    prev = od
                    x, y, yaw = so.update(scan_points(m.ranges, m.angle_min, m.angle_increment), guess)
                    seg.append((time.monotonic(), x, y, yaw, state['servo'], od[0], od[1], od[3]))
                    if len(seg) > 2 and math.hypot(x - seg[0][1], y - seg[0][2]) > distance:
                        break
                    if abs(yaw - seg[0][3]) > 2.5:   # don't spin forever on full lock
                        break
                if time.monotonic() - start > 15.0:
                    break
            for _ in range(20):
                drive(0.0, steer)
                time.sleep(0.01)
            rows.extend(seg)
            rows.append((time.monotonic(), 0, 0, 0, -1, 0, 0, 0))    # segment break
            print(f'   recorded {len(seg)} scans')
        res = analyze(segments_from_rows(rows), vesc)
        print(report(res))
        for m in write_results(res, car_dir, vesc_path, apply):
            print(m)
    except KeyboardInterrupt:
        print('\nInterrupted; nothing written.')
    finally:
        for _ in range(10):
            drive(0.0, 0.0)
            time.sleep(0.01)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
