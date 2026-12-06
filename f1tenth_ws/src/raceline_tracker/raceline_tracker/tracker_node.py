"""Raceline tracker: curvature feedforward + Stanley-style feedback (ROS 2 node).

Same interfaces as ece484_racing/pure_pursuit.py, so it is a drop-in alternative:
  pose      TF map_frame -> base_frame (AMCL on the car), stale/missing -> speed 0
  output    AckermannDriveStamped on drive_topic (/drive -> ackermann_mux navigation input)
  deadman   drives only while joystick button deadman_button (RB = 5) is held; releasing it
            resets progress so the car can be carried back and restarted. As in
            rogue_mapping_car's mapping_controller, RB must be released once after start, and
            holding LB (manual teleop) counts as not held.
  launch    speed is shaped like mapping_controller (ece484_racing/startup_profile.py): 2.0 m/s
            kick for up to 0.8 s from rest, decay (tau 0.6 s) to the target, re-kick on a motor
            stall (max 2), speed 0 without fresh /sensors/core telemetry. use_startup_profile.
  safety    latched stop until RB is pressed again (ece484_racing/safety_monitor.py): localization
            vs motor speed mismatch, motor runaway, localization jump / not updating / poor fit.
  speed     CSV speed column (use_csv_speed) or the `speed` parameter, times speed_scale

Steering (see core.py):
  delta = atan(L * kappa_ref(s + ff_preview)) - k_heading * e_psi - atan(k_cte * e / (k_soft + v))
clamped to [-max_right_steer, max_left_steer] (0.23 / 0.34 rad, the servo limits), with e / e_psi measured at base_link (rear axle) against the raceline.

Waypoint file: the raceline planner's *_raceline_tum.csv (uses its kappa and vx columns) or any
x,y[,v] CSV (curvature is then computed from x,y). Debug: ~/ref (Marker at the projected point),
~/path (nav_msgs/Path), ~/debug (Float32MultiArray: cte, e_psi, kappa, ff, fb_head, fb_cte, steer, speed).
"""
import math
import os
import signal
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32MultiArray
from ece484_racing import steering as steering_model
from ece484_racing.safety_monitor import SafetyMonitor
from ece484_racing.startup_profile import StartupProfile
from tf2_ros import Buffer, TransformListener
from vesc_msgs.msg import VescStateStamped
from visualization_msgs.msg import Marker

from raceline_tracker.core import Tracker, load_path


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RacelineTracker(Node):
    def __init__(self):
        super().__init__('raceline_tracker')
        p = self.declare_parameter
        self.drive_topic = p('drive_topic', '/drive').value
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_link').value
        self.waypoint_file = p('waypoint_file', '').value
        wheelbase = float(p('wheelbase', 0.34).value)
        self.max_left_steer = float(p('max_left_steer', 0.34).value)
        self.max_right_steer = float(p('max_right_steer', 0.23).value)
        steering_file = p('steering_file', '').value
        cal = {'max_left_steer': self.max_left_steer, 'max_right_steer': self.max_right_steer}
        if steering_file and os.path.isfile(os.path.expanduser(steering_file)):
            cal = steering_model.load(os.path.expanduser(steering_file))
            self.max_left_steer, self.max_right_steer = cal['max_left_steer'], cal['max_right_steer']
        self.steering = steering_model.Steering(**cal)   # actual wheel angle -> steering command
        self.speed = float(p('speed', 1.0).value)
        self.use_csv_speed = bool(p('use_csv_speed', False).value)
        self.speed_scale = float(p('speed_scale', 1.0).value)
        self.use_csv_kappa = bool(p('use_csv_kappa', True).value)
        gains = dict(
            k_cte=float(p('k_cte', 1.0).value),
            k_soft=float(p('k_soft', 0.5).value),
            k_heading=float(p('k_heading', 0.6).value),
            ff_gain=float(p('ff_gain', 1.0).value),
            ff_preview=float(p('ff_preview', 0.1).value),
            ref_offset=float(p('ref_offset', 0.0).value),
            kappa_smooth=int(p('kappa_smooth', 5).value),
        )
        rate_hz = float(p('rate_hz', 50.0).value)
        self.use_deadman = bool(p('use_deadman', True).value)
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
        self.tf_timeout = float(p('tf_timeout', 0.3).value)
        self.max_cte = float(p('max_cte', 1.0).value)  # stop if this far off the line
        self.closed_loop = bool(p('closed_loop', True).value)
        self.stop_ramp = float(p('stop_ramp', 1.0).value)
        self.stop_dist = float(p('stop_dist', 0.3).value)
        self.relocalize_dist = float(p('relocalize_dist', 1.0).value)

        path = load_path(self.waypoint_file)
        if self.use_csv_speed and path['v'] is None:
            self.get_logger().warn('use_csv_speed is true but the CSV has no speed column; using `speed`')
            self.use_csv_speed = False
        self.tr = Tracker(
            path['xy'], kappa=path['kappa'] if self.use_csv_kappa else None,
            speeds=path['v'] if self.use_csv_speed else None, closed_loop=self.closed_loop,
            wheelbase=wheelbase, max_left_steer=self.max_left_steer,
            max_right_steer=self.max_right_steer,
            search_window=int(p('search_window', 50).value),
            relocalize_dist=self.relocalize_dist, **gains)
        self.finished = False
        self.last_pose = None
        self.last_joy = None
        self.rb_released_since_start = False
        self.cmd_speed = 0.0
        self.off_line = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, self.drive_topic, 10)
        self.marker_pub = self.create_publisher(Marker, '~/ref', 10)
        self.debug_pub = self.create_publisher(Float32MultiArray, '~/debug', 10)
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
            f'Loaded {self.tr.n} waypoints ({self.tr.length:.1f} m) from {self.waypoint_file}; '
            f'kappa from {"CSV" if self.tr.kappa_from_csv else "x,y"} '
            f'(max |kappa| {abs(self.tr.kappa).max():.2f} 1/m -> '
            f'{math.atan(wheelbase * abs(self.tr.kappa).max()):.3f} rad); '
            f'speed={"CSV" if self.use_csv_speed else self.speed} x{self.speed_scale}; '
            f'k_cte={gains["k_cte"]} k_soft={gains["k_soft"]} k_heading={gains["k_heading"]} '
            f'ff_preview={gains["ff_preview"]}; steer limits L {self.max_left_steer} / R {self.max_right_steer}; deadman={self.use_deadman}; '
            f'startup_profile={self.use_startup_profile} ({self.profile.boost_speed} m/s <= '
            f'{self.profile.boost_duration} s, tau {self.profile.decay_tau} s)')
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
            self.reset_progress()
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
        if self.finished:
            self.get_logger().info('Progress reset; ready for another run')
        self.tr.reset()
        self.finished = False

    def deadman_ok(self):
        if not self.use_deadman:
            return True
        if self.last_joy is None:
            return False
        stamp, held = self.last_joy
        return held and (self.get_clock().now() - stamp) < Duration(seconds=0.5)

    def get_pose(self):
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

        # steer is computed with the speed being commanded now (k_soft keeps it finite at 0)
        steer, info = self.tr.step(x, y, yaw, self.cmd_speed)
        speed = self.tr.speed_at(info['s'], self.speed) * self.speed_scale

        if not self.closed_loop:
            remaining = self.tr.length - info['s']
            if remaining < self.stop_dist and not self.finished:
                self.finished = True
                self.get_logger().info(f'Reached the end of the path ({remaining:.2f} m); stopping')
            if self.finished:
                speed = 0.0
            else:
                speed *= min(1.0, remaining / self.stop_ramp)

        if abs(info['cte']) > self.max_cte:
            if not self.off_line:
                self.get_logger().warn(f'{info["cte"]:+.2f} m off the raceline (> max_cte '
                                       f'{self.max_cte}); speed 0 until back near it')
            self.off_line = True
            speed = 0.0
        else:
            self.off_line = False

        driving = self.deadman_ok() and speed > 0.0
        if not self.safety_ok((x, y, yaw), speed, driving):
            speed = 0.0
        if not self.deadman_ok():
            speed = 0.0
        elif self.use_startup_profile:
            speed = self.profile.command(speed, time.monotonic())
        self.cmd_speed = speed
        self.publish_drive(speed, self.steering.command(steer))
        self.publish_marker(*info['foot'])
        self.debug_pub.publish(Float32MultiArray(data=[
            float(info['cte']), float(info['e_psi']), float(info['kappa']), float(info['ff']),
            float(info['fb_head']), float(info['fb_cte']), float(steer), float(speed)]))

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

    def publish_marker(self, fx, fy):
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'ref', 0, Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y = float(fx), float(fy)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.2
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.3, 1.0
        self.marker_pub.publish(m)

    def make_path_msg(self):
        path = Path()
        path.header.frame_id = self.map_frame
        for px, py in self.tr.xy:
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
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = RacelineTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_drive(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
