"""Pure pursuit path follower for the F1TENTH car and simulator.

How it works (one control tick, run at `rate_hz`):

  1. Pose: look up the TF map_frame -> base_frame to get the car's (x, y, yaw).
     Whatever provides that TF (sim ground truth + static map->odom, SLAM,
     AMCL, Vicon, ...) the controller code stays the same.
  2. Nearest waypoint: search a small window ahead of the last nearest index
     (wrapping around the closed loop) so it never jumps across the track.
  3. Lookahead distance: Ld = lookahead_min + lookahead_gain * speed.
  4. Goal point: walk forward along the path to where it crosses the circle of
     radius Ld around the car (interpolated on the segment).
  5. Geometry: express the goal in the car frame (x forward, y left). The arc
     through the rear axle and the goal has curvature kappa = 2*y_c / Ld^2.
  6. Steering for a kinematic bicycle: delta = atan(wheelbase * kappa), the real
     wheel angle, clamped to the car's limits and converted to the steering command
     by steering.py: from steering_file (car/config/steering.yaml, written by
     steer_calibrate) when it exists, else +-max_steer with no conversion.
  7. Safety: if the pose is missing/stale, or the deadman button is not held
     (when use_deadman is true), publish speed 0. As in rogue_mapping_car's
     mapping_controller, RB must be released once after the node starts before it
     arms, and holding LB (manual teleop) also counts as not held.
  8. Speed command (use_startup_profile, default true): the target speed is shaped
     like mapping_controller does (startup_profile.py): a 2.0 m/s kick for up to
     0.8 s from rest, exponential decay (tau 0.6 s) to the target, the same kick
     again if the motor stalls while cruising (at most twice), and speed 0 without
     fresh /sensors/core motor telemetry. Lookahead uses the target speed.
  9. Safety stop (use_safety_stop, default true, safety_monitor.py): latched speed 0
     until RB is pressed again if the localization speed and the motor speed disagree,
     the motor runs away from the command, the localization jumps, stops updating or
     reports a poor fit.

Outputs: AckermannDriveStamped on `drive_topic`, a sphere Marker at the goal
point on ~/lookahead, and the waypoint path as nav_msgs/Path on ~/path, so you
can see both in RViz.

Waypoint CSV format: columns x,y and optionally v (speed). A header row is
optional. Optional 4th column ld: lookahead distance (m) at that waypoint, used when
use_csv_lookahead is true (gain scheduling: short in curves, long on straights; made from
the waypoints' curvature by scripts/analysis/make_sched_wp.py). Otherwise
Ld = lookahead_min + lookahead_gain * v.

closed_loop (default true): the path is a lap and wraps from the last waypoint
to the first. With closed_loop false (e.g. a hallway), nothing wraps: the goal
point is clamped to the last waypoint, speed ramps linearly to 0 over the last
`stop_ramp` metres, and the car stops (and stays stopped) once it is within
`stop_dist` of the last waypoint. Releasing the deadman resets this, so you can
carry the car back to the start and run again.
"""
import csv
import math
import os
import signal
import time

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformListener
from vesc_msgs.msg import VescStateStamped
from visualization_msgs.msg import Marker

from ece484_racing import steering as steering_model
from ece484_racing.safety_monitor import SafetyMonitor
from ece484_racing.startup_profile import StartupProfile


def load_waypoints(path):
    """Read a CSV of x,y[,v]. Returns (N,2) xy array and (N,) speeds or None."""
    rows = []
    with open(os.path.expanduser(path)) as f:
        for row in csv.reader(f):
            if not row:
                continue
            try:
                rows.append([float(v) for v in row])
            except ValueError:
                continue  # header row such as "x,y"
    if len(rows) < 3:
        raise RuntimeError(f'{path}: need at least 3 waypoints, got {len(rows)}')
    data = np.array(rows)
    speeds = data[:, 2] if data.shape[1] >= 3 else None
    return data[:, :2], speeds


def load_waypoint_table(path):
    """All numeric columns of the waypoint CSV as an (N, k) array."""
    rows = []
    with open(os.path.expanduser(path)) as f:
        for row in csv.reader(f):
            try:
                rows.append([float(v) for v in row])
            except ValueError:
                continue
    width = min(len(r) for r in rows)
    return np.array([r[:width] for r in rows])


def yaw_from_quaternion(q):
    """Heading (rotation about z) from a geometry_msgs Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit')
        p = self.declare_parameter
        self.drive_topic = p('drive_topic', '/ego_racecar/drive').value
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'ego_racecar/base_link').value
        self.waypoint_file = p('waypoint_file', '').value
        self.wheelbase = float(p('wheelbase', 0.33).value)
        self.max_steer = float(p('max_steer', 0.26).value)
        steering_file = p('steering_file', '').value
        if steering_file and os.path.isfile(os.path.expanduser(steering_file)):
            cal = steering_model.load(os.path.expanduser(steering_file))
            self.steering = steering_model.Steering(**cal)
            steer_src = f'{steering_file} (L {cal["max_left_steer"]} / R {cal["max_right_steer"]} rad)'
        else:
            self.steering = steering_model.Steering(self.max_steer, self.max_steer)
            steer_src = f'max_steer +-{self.max_steer}'
        self.speed = float(p('speed', 1.5).value)
        self.use_csv_speed = bool(p('use_csv_speed', False).value)
        self.lookahead_min = float(p('lookahead_min', 0.6).value)
        self.lookahead_gain = float(p('lookahead_gain', 0.3).value)
        rate_hz = float(p('rate_hz', 50.0).value)
        self.use_deadman = bool(p('use_deadman', False).value)
        self.deadman_button = int(p('deadman_button', 5).value)
        self.override_button = int(p('override_button', 4).value)   # LB: manual teleop
        self.use_startup_profile = bool(p('use_startup_profile', True).value)
        self.profile = StartupProfile(
            boost_speed=float(p('startup_boost_speed', 2.0).value),
            boost_duration=float(p('startup_boost_duration', 0.8).value),
            decay_tau=float(p('startup_decay_tau', 0.6).value),
            erpm_gain=float(p('speed_to_erpm_gain', 4614.0).value),
            logger=lambda m: self.get_logger().warn(m))
        motor_topic = p('motor_topic', '/sensors/core').value
        self.use_safety_stop = bool(p('use_safety_stop', True).value)
        self.odom_frame = p('odom_frame', 'odom').value
        self.safety = SafetyMonitor(logger=lambda m: self.get_logger().warn(m))
        self.create_subscription(Float32MultiArray, p('loc_quality_topic', '/scan_localizer/quality').value,
                                 self.loc_quality_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, p('amcl_pose_topic', '/amcl_pose').value,
                                 self.amcl_pose_cb, 10)
        joy_topic = p('joy_topic', '/joy').value
        self.tf_timeout = float(p('tf_timeout', 0.2).value)
        self.search_window = int(p('search_window', 50).value)
        self.closed_loop = bool(p('closed_loop', True).value)
        self.stop_ramp = float(p('stop_ramp', 1.0).value)   # open path: slow down over the last metres
        self.stop_dist = float(p('stop_dist', 0.3).value)   # open path: stop this close to the end
        self.relocalize_dist = float(p('relocalize_dist', 1.0).value)  # full re-search if farther
        self.use_csv_lookahead = bool(p('use_csv_lookahead', False).value)  # Ld from CSV column 4

        self.xy, self.csv_speeds = load_waypoints(self.waypoint_file)
        self.n = len(self.xy)
        # arc length from the first waypoint to each waypoint
        self.s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(self.xy, axis=0), axis=1))]
        self.finished = False     # open path: reached the end, hold speed 0
        self.last_pose = None     # to detect jumps (2D Pose Estimate, car carried back)
        if self.use_csv_speed and self.csv_speeds is None:
            self.get_logger().warn('use_csv_speed is true but the CSV has no v column; using `speed`')
            self.use_csv_speed = False
        self.nearest_idx = None   # None until the first full search
        table = load_waypoint_table(self.waypoint_file)
        self.csv_ld = table[:, 3] if table.shape[1] >= 4 else None
        if self.use_csv_lookahead and self.csv_ld is None:
            self.get_logger().warn('use_csv_lookahead is true but the CSV has no ld column; ignoring')
            self.use_csv_lookahead = False
        self.last_joy = None      # (time, button_held)
        self.rb_released_since_start = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, self.drive_topic, 10)
        self.marker_pub = self.create_publisher(Marker, '~/lookahead', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, '~/path', latched)
        if self.use_deadman:
            self.create_subscription(Joy, joy_topic, self.joy_cb, 10)
        self.create_subscription(VescStateStamped, motor_topic, self.motor_cb, 10)

        self.path_msg = self.make_path_msg()
        self.publish_path()
        self.create_timer(1.0, self.publish_path)
        self.create_timer(1.0 / rate_hz, self.tick)
        self.get_logger().info(
            f'Loaded {self.n} waypoints from {self.waypoint_file}; speed={self.speed} m/s, '
            f'Ld={self.lookahead_min}+{self.lookahead_gain}*v, deadman={self.use_deadman}, '
            f'closed_loop={self.closed_loop}, csv_lookahead={self.use_csv_lookahead}, '
            f'steering {steer_src}, startup_profile={self.use_startup_profile} '
            f'({self.profile.boost_speed} m/s <= {self.profile.boost_duration} s, tau {self.profile.decay_tau} s)')
        if self.use_deadman:
            self.get_logger().info('Release RB once, then hold RB to drive')

    # ------------------------------------------------------------------ inputs
    def joy_cb(self, msg):
        b = msg.buttons
        rb = len(b) > self.deadman_button and b[self.deadman_button] == 1
        if len(b) > self.deadman_button and not rb:
            self.rb_released_since_start = True
        lb = len(b) > self.override_button and b[self.override_button] == 1
        held = self.rb_released_since_start and rb and not lb
        was_held = self.last_joy is not None and self.last_joy[1]
        if was_held and not held:
            self.reset_progress()  # deadman released: next run starts with a fresh search
            self.profile.reset(reset_budget=True)
            self.safety.reset()
        elif held and not was_held:
            self.profile.on_engage()
        self.last_joy = (self.get_clock().now(), held)

    def motor_cb(self, msg):
        self.profile.on_motor(msg.state.speed, msg.state.fault_code, time.monotonic())

    def loc_quality_cb(self, msg):
        if msg.data:
            self.safety.on_loc_quality(time.monotonic(), fit=float(msg.data[0]))

    def amcl_pose_cb(self, msg):
        c = msg.pose.covariance
        self.safety.on_loc_quality(time.monotonic(), std_xy=math.sqrt(max(c[0], c[7], 0.0)),
                                   std_yaw=math.sqrt(max(c[35], 0.0)))

    def map_odom(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.odom_frame, Time())
        except Exception:
            return None
        t = tf.transform.translation
        return (t.x, t.y, yaw_from_quaternion(tf.transform.rotation))

    def safety_ok(self, pose, target_speed, driving):
        if not self.use_safety_stop:
            return True
        return self.safety.check(time.monotonic(), pose, self.map_odom(), self.profile.motor_speed,
                                 target_speed, self.profile.state(), driving)

    def reset_progress(self):
        """Forget where we were on the path (e.g. the car was carried back to the start)."""
        if self.finished:
            self.get_logger().info('Progress reset; ready for another run')
        self.nearest_idx = None
        self.finished = False

    def deadman_ok(self):
        if not self.use_deadman:
            return True
        if self.last_joy is None:
            return False
        stamp, held = self.last_joy
        return held and (self.get_clock().now() - stamp) < Duration(seconds=0.5)

    def get_pose(self):
        """Return (x, y, yaw) of base_frame in map_frame, or None if missing/stale."""
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except Exception as e:
            self.get_logger().warn(f'No TF {self.map_frame}->{self.base_frame}: {e}',
                                   throttle_duration_sec=2.0)
            return None
        age = self.get_clock().now() - Time.from_msg(tf.header.stamp)
        if age > Duration(seconds=self.tf_timeout):
            self.get_logger().warn(f'TF is stale ({age.nanoseconds / 1e9:.2f} s old)',
                                   throttle_duration_sec=2.0)
            return None
        t = tf.transform.translation
        return t.x, t.y, yaw_from_quaternion(tf.transform.rotation)

    # ------------------------------------------------------------- path logic
    def find_nearest(self, x, y):
        """Index of the closest waypoint, searching only a window ahead of the last one.

        Falls back to searching the whole path on the first tick, or when the
        windowed result is more than relocalize_dist away (the car was moved).
        """
        if self.nearest_idx is not None:
            ahead = self.nearest_idx + np.arange(self.search_window)
            candidates = ahead % self.n if self.closed_loop else ahead[ahead < self.n]
            d2 = np.sum((self.xy[candidates] - (x, y)) ** 2, axis=1)
            k = int(np.argmin(d2))
            if d2[k] <= self.relocalize_dist ** 2:
                self.nearest_idx = int(candidates[k])
                return self.nearest_idx
        d2 = np.sum((self.xy - (x, y)) ** 2, axis=1)  # full search
        self.nearest_idx = int(np.argmin(d2))
        return self.nearest_idx

    def find_goal(self, x, y, start_idx, ld):
        """Point where the path leaves the circle of radius ld around (x, y).

        Walks forward from start_idx; on the first segment whose end is outside
        the circle, solves |p0 + t*(p1-p0) - car| = ld for t in [0, 1].
        """
        car = np.array([x, y])
        steps = self.n if self.closed_loop else self.n - 1 - start_idx
        for k in range(steps):
            p0 = self.xy[(start_idx + k) % self.n]
            p1 = self.xy[(start_idx + k + 1) % self.n]
            if np.linalg.norm(p1 - car) < ld:
                continue
            d = p1 - p0
            f = p0 - car
            a = d @ d
            b = 2.0 * (f @ d)
            c = f @ f - ld * ld
            disc = b * b - 4.0 * a * c
            if a > 1e-12 and disc >= 0.0:
                t = (-b + math.sqrt(disc)) / (2.0 * a)  # the exit (farther) intersection
                if 0.0 <= t <= 1.0:
                    return p0 + t * d
            return p1  # start point already outside the circle; just aim at p1
        if not self.closed_loop:
            return self.xy[-1]  # near the end of an open path: aim at the last waypoint
        return self.xy[(start_idx + 1) % self.n]  # whole path inside the circle (tiny loop)

    # ------------------------------------------------------------- main loop
    def tick(self):
        pose = self.get_pose()
        if pose is None:
            self.publish_drive(0.0, 0.0)
            return
        x, y, yaw = pose
        if self.last_pose is not None and \
                math.hypot(x - self.last_pose[0], y - self.last_pose[1]) > self.relocalize_dist:
            self.get_logger().info('Pose jumped; re-searching the whole path')
            self.reset_progress()
        self.last_pose = (x, y)

        idx = self.find_nearest(x, y)
        speed = float(self.csv_speeds[idx]) if self.use_csv_speed else self.speed

        if not self.closed_loop:
            # Remaining distance: along the path, or straight-line once close to the end.
            remaining = self.s[-1] - self.s[idx]
            if remaining < 2.0 * self.stop_ramp:
                remaining = math.hypot(self.xy[-1][0] - x, self.xy[-1][1] - y)
            if remaining < self.stop_dist and not self.finished:
                self.finished = True
                self.get_logger().info(f'Reached the end of the path ({remaining:.2f} m); stopping')
            if self.finished:
                self.publish_drive(0.0, 0.0)
                return
            speed *= min(1.0, remaining / self.stop_ramp)  # linear ramp to 0 at the end
        if self.use_csv_lookahead:
            ld = float(self.csv_ld[idx])
        else:
            ld = self.lookahead_min + self.lookahead_gain * speed
        gx, gy = self.find_goal(x, y, idx, ld)

        # Goal in the car frame (x forward, y left).
        dx, dy = gx - x, gy - y
        x_c = math.cos(yaw) * dx + math.sin(yaw) * dy
        y_c = -math.sin(yaw) * dx + math.cos(yaw) * dy
        dist = math.hypot(x_c, y_c)  # == ld except when aiming at a fallback point

        kappa = 2.0 * y_c / (dist * dist) if dist > 1e-6 else 0.0
        steer = self.steering.command(math.atan(self.wheelbase * kappa))

        driving = self.deadman_ok() and speed > 0.0
        if not self.safety_ok((x, y, yaw), speed, driving):
            speed = 0.0
        if not self.deadman_ok():
            speed = 0.0
        elif self.use_startup_profile:
            speed = self.profile.command(speed, time.monotonic())
        self.publish_drive(speed, steer)
        self.publish_marker(gx, gy)

    # ---------------------------------------------------------------- outputs
    def publish_drive(self, speed, steer):
        if speed <= 0.0:
            self.profile.cancel()  # any stop cancels the startup profile, as in mapping_controller
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steer)
        self.drive_pub.publish(msg)

    def publish_marker(self, gx, gy):
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'lookahead', 0, Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y = float(gx), float(gy)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.25
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.8, 1.0
        self.marker_pub.publish(m)

    def make_path_msg(self):
        path = Path()
        path.header.frame_id = self.map_frame
        for px, py in self.xy:
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.pose.position.x, ps.pose.position.y = float(px), float(py)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        return path

    def publish_path(self):
        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.path_msg)


def main(args=None):
    # Handle Ctrl-C ourselves (KeyboardInterrupt) so the ROS context is still valid
    # in `finally` and we can still publish/save before shutting down.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # Turn SIGINT/SIGTERM into KeyboardInterrupt explicitly: a process started in
    # the background can inherit SIGINT as "ignored", and ros2 launch sends SIGINT.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = PurePursuit()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Best effort: leave the car stopped.
        if rclpy.ok():
            node.publish_drive(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
