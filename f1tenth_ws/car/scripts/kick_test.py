#!/usr/bin/env python3
"""Kick-speed test: which start-up speed gets the motor rolling cleanly (no stutter, no reverse)?

For each kick speed it drives one short straight pulse, exactly like the controllers' start:
  kick speed for --kick-time s  ->  cruise speed for --cruise-time s  ->  0
and scores the start from /sensors/core (actual ERPM, motor current) against /commands/motor/speed.

SAFETY: the car only moves while RB is HELD (same as pp/rt). Release RB = command 0 at once,
the trial is marked aborted. Steering is held straight. Needs bringup running (demo_map/demo_race
leave it up) and NOTHING else publishing /drive (no pp/rt/mapping). Each trial drives ~1-2 m:
put the car on a straight with >= 3 m clear in front, wheels on the floor (lifted wheels have no
load, so they never stutter and the test means nothing).

Usage (car, after `source car/scripts/common.sh && setup_ros`):
  python3 car/scripts/kick_test.py                       # speeds 0.6 0.8 1.0 1.2 1.5 2.0, 2 reps each
  python3 car/scripts/kick_test.py --speeds 1.0 1.4 --reps 3 --cruise 0.5
Writes a CSV per trial + summary to car/recordings/kick_test_<time>/.

Per trial it reports
  t_move   s until the wheel reaches 0.2 m/s worth of ERPM (slow = cogging at standstill)
  stall    s spent with a big command, < 300 ERPM and > 25 A (the strained grinding sound)
  drops    times ERPM fell > 25 % below its running peak while the command held (stutter)
  reverse  lowest ERPM; below -300 means the motor spun backwards (the 12-05/12-07 lurch)
  cruise   actual/commanded ERPM ratio and its jitter during the cruise phase
CLEAN = t_move < 0.35 s, stall < 0.15 s, no drops, no reverse, cruise ratio > 0.7.
Pick the LOWEST speed that is clean in every repetition (plus ~0.2 m/s margin).
"""
import argparse
import csv
import math
import os
import sys
import threading
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64

try:
    from vesc_msgs.msg import VescStateStamped
except ImportError:  # pragma: no cover
    print('vesc_msgs not found: source the workspace (setup_ros) first.', file=sys.stderr)
    sys.exit(1)

RB = 5


class KickTest(Node):
    def __init__(self):
        super().__init__('kick_test')
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.create_subscription(Joy, '/joy', self.joy_cb, 10)
        self.create_subscription(VescStateStamped, '/sensors/core', self.core_cb, qos_profile_sensor_data)
        self.create_subscription(Float64, '/commands/motor/speed', self.cmd_cb, 10)
        self.rb = False
        self.joy_t = 0.0
        self.erpm = None
        self.cmd_erpm = 0.0
        self.log = None   # list of rows while a trial records
        self.lock = threading.Lock()

    def joy_cb(self, msg):
        self.rb = len(msg.buttons) > RB and msg.buttons[RB] == 1
        self.joy_t = time.monotonic()

    def cmd_cb(self, msg):
        self.cmd_erpm = msg.data

    def core_cb(self, msg):
        s = msg.state
        self.erpm = s.speed
        with self.lock:
            if self.log is not None:
                self.log.append((time.monotonic(), self.cmd_erpm, s.speed, s.current_motor,
                                 s.duty_cycle, s.voltage_input))

    def rb_held(self):
        return self.rb and time.monotonic() - self.joy_t < 0.3

    def drive(self, v):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.drive.speed = float(v)
        m.drive.steering_angle = 0.0
        self.pub.publish(m)


def score(rows, t0, kick_end, cruise_end, move_erpm):
    """rows: (t, cmd, erpm, current, duty, volt). Returns dict of metrics."""
    act = [r for r in rows if t0 <= r[0] <= cruise_end]
    if not act:
        return None
    t_move = next((r[0] - t0 for r in act if r[2] > move_erpm), math.inf)
    stall = 0.0
    for a, b in zip(act, act[1:]):
        if a[1] > 1000 and a[2] < 300 and abs(a[3]) > 25:
            stall += b[0] - a[0]
    drops = 0
    for lo, hi in ((t0 + t_move, kick_end - 0.05), (kick_end + 0.4, cruise_end)):  # constant-command phases
        peak, low = -math.inf, False
        for r in act:
            if not lo <= r[0] <= hi or r[1] < 500:
                continue
            peak = max(peak, r[2])
            if peak > 800 and r[2] < 0.75 * peak:
                drops += 0 if low else 1
                low = True
            else:
                low = False
    cr = [r for r in act if kick_end + 0.3 < r[0] <= cruise_end and r[1] > 300]
    ratios = [r[2] / r[1] for r in cr]
    ratio = sum(ratios) / len(ratios) if ratios else float('nan')
    jit = (math.sqrt(sum((x - ratio) ** 2 for x in ratios) / len(ratios)) if ratios else float('nan'))
    rev = min(r[2] for r in rows if r[0] >= t0)
    imax = max(abs(r[3]) for r in act)
    m = dict(t_move=t_move, stall=stall, drops=drops, reverse=rev, cruise_ratio=ratio,
             cruise_jitter=jit, peak_current=imax)
    m['clean'] = (t_move < 0.35 and stall < 0.15 and drops == 0 and rev > -300
                  and (ratio > 0.7 if not math.isnan(ratio) else False))
    return m


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--speeds', nargs='+', type=float, default=[0.6, 0.8, 1.0, 1.2, 1.5, 2.0])
    ap.add_argument('--reps', type=int, default=2)
    ap.add_argument('--kick-time', type=float, default=0.5, help='s at the kick speed')
    ap.add_argument('--cruise', type=float, default=0.5, help='m/s after the kick (mapping speed)')
    ap.add_argument('--cruise-time', type=float, default=1.0)
    ap.add_argument('--erpm-gain', type=float, default=4112.8, help='measured ERPM per m/s (for 0.2 m/s threshold)')
    ap.add_argument('--max-speed', type=float, default=2.5)
    a = ap.parse_args()
    if max(a.speeds) > a.max_speed:
        sys.exit(f'speed above --max-speed {a.max_speed}')

    car = os.environ.get('F1TENTH_CAR_DIR', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    out = os.path.join(car, 'recordings', time.strftime('kick_test_%Y%m%d_%H%M%S'))
    os.makedirs(out, exist_ok=True)

    rclpy.init()
    node = KickTest()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    time.sleep(1.0)
    if node.erpm is None:
        print('No /sensors/core: is bringup running?', file=sys.stderr)
        rclpy.shutdown()
        return 1
    if node.count_publishers('/drive') > 1:
        print('Something else publishes /drive (pp/rt/mapping?). Stop it first.', file=sys.stderr)
        rclpy.shutdown()
        return 1

    results = []
    trials = [(v, k) for v in a.speeds for k in range(a.reps)]
    try:
        for i, (v, rep) in enumerate(trials):
            print(f'\n[{i + 1}/{len(trials)}] kick {v:.2f} m/s for {a.kick_time}s -> cruise {a.cruise} m/s '
                  f'for {a.cruise_time}s (rep {rep + 1}/{a.reps})')
            input('  Put the car on the straight (>= 3 m clear), release RB, press Enter... ')
            print('  HOLD RB to run the trial (release RB = stop).')
            while not node.rb_held():
                node.drive(0.0)
                time.sleep(0.05)
            t_wait = time.monotonic()
            while node.erpm is not None and abs(node.erpm) > 150 and time.monotonic() - t_wait < 3:
                node.drive(0.0)
                time.sleep(0.05)
            with node.lock:
                node.log = []
            t0 = time.monotonic()
            kick_end = t0 + a.kick_time
            cruise_end = kick_end + a.cruise_time
            aborted = False
            while time.monotonic() < cruise_end + 1.0:
                now = time.monotonic()
                if not node.rb_held():
                    aborted = True
                    node.drive(0.0)
                    break
                node.drive(v if now < kick_end else a.cruise if now < cruise_end else 0.0)
                time.sleep(0.02)
            for _ in range(10):
                node.drive(0.0)
                time.sleep(0.02)
            with node.lock:
                rows, node.log = node.log, None
            fn = os.path.join(out, f'kick_{v:.2f}_rep{rep + 1}.csv')
            with open(fn, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t', 'cmd_erpm', 'erpm', 'current_motor', 'duty', 'voltage'])
                w.writerows([(r[0] - t0, *r[1:]) for r in rows])
            if aborted:
                print('  ABORTED (RB released). Trial not scored.')
                results.append((v, rep, None))
                continue
            m = score(rows, t0, kick_end, cruise_end, 0.2 * a.erpm_gain)
            results.append((v, rep, m))
            if m:
                print(f"  t_move {m['t_move']:.2f}s  stall {m['stall']:.2f}s  drops {m['drops']}  "
                      f"min_erpm {m['reverse']:.0f}  cruise {m['cruise_ratio']:.2f}+-{m['cruise_jitter']:.2f}  "
                      f"peak {m['peak_current']:.0f}A  -> {'CLEAN' if m['clean'] else 'STUTTER'}")
    except (KeyboardInterrupt, EOFError):
        print('\nStopped.')
    finally:
        for _ in range(10):
            node.drive(0.0)
            time.sleep(0.02)

    summ = os.path.join(out, 'summary.csv')
    with open(summ, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['kick_speed', 'rep', 'clean', 't_move', 'stall', 'drops', 'min_erpm',
                    'cruise_ratio', 'cruise_jitter', 'peak_current'])
        for v, rep, m in results:
            if m:
                w.writerow([v, rep + 1, m['clean'], f"{m['t_move']:.3f}", f"{m['stall']:.3f}", m['drops'],
                            f"{m['reverse']:.0f}", f"{m['cruise_ratio']:.3f}", f"{m['cruise_jitter']:.3f}",
                            f"{m['peak_current']:.1f}"])
            else:
                w.writerow([v, rep + 1, 'aborted'] + [''] * 7)
    print('\nSummary (speed: clean/total):')
    best = None
    for v in a.speeds:
        ms = [m for vv, _, m in results if vv == v and m]
        if not ms:
            continue
        c = sum(m['clean'] for m in ms)
        print(f'  {v:.2f} m/s: {c}/{len(ms)} clean')
        if best is None and c == len(ms):
            best = v
    if best is not None:
        print(f'Lowest always-clean kick: {best:.2f} m/s -> suggest startup boost ~{best + 0.2:.1f} m/s')
    else:
        print('No speed was clean in every repetition.')
    print(f'Data: {out}')
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
