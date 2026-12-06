import math
import fcntl
import time
import os
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Joy
from vesc_msgs.msg import VescStateStamped
from rclpy.qos import qos_profile_sensor_data
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time



class MappingController(Node):
    def __init__(self):
        super().__init__('mapping_controller')

        self.declare_parameter('shadow_mode', True)
        self.shadow_mode = bool(self.get_parameter('shadow_mode').value)
        # Keep a process-lifetime lock: only one live controller per ROS domain.
        self.live_instance_lock = None
        if not self.shadow_mode:
            domain = self.context.get_domain_id()
            self.live_instance_lock = open(
                f'/tmp/rogue_mapping_live_domain_{domain}.lock', 'a'
            )
            try:
                fcntl.flock(self.live_instance_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                self.live_instance_lock.close()
                raise RuntimeError(
                    f'Another live mapping controller is already running '
                    f'in ROS domain {domain}; stop it before starting another.'
                )

        self.deadman_held = False
        self.rb_released_since_start = False
        self.last_joy_time = None
        self.last_motor_time = None
        self.motor_fault = False
        self.motor_speed_mps = 0.0
        self.startup_boost_pending = False
        self.startup_boost_started = None
        self.boost_moving_since = None
        self.startup_decay_started = None
        self.restart_pending = False
        self.restart_clear_since = None
        self.restart_attempts = 0
        self.restart_next_allowed = 0.0
        self.healthy_motor_since = None
        self.stall_since = None
        self.last_command_speed = 0.0

        # Footprint dimensions remain the existing assumptions.
        # Confirm width, length, and base_link origin on the physical car.
        # F1TENTH Gym parameters
        self.wheelbase = 0.340
        self.car_width = 0.31
        self.car_length = 0.58

        # Conservative initial settings
        self.max_speed = 0.50
        self.declare_parameter('startup_boost_speed', 2.0)
        self.declare_parameter('startup_boost_duration', 0.8)
        self.declare_parameter('startup_decay_tau', 0.6)
        self.startup_decay_tau = float(self.get_parameter('startup_decay_tau').value)
        if not (math.isfinite(self.startup_decay_tau) and 0.1 <= self.startup_decay_tau <= 2.0):
            raise ValueError('startup_decay_tau must be within 0.1 to 2.0 seconds')
        self.startup_boost_speed = float(self.get_parameter('startup_boost_speed').value)
        self.startup_boost_duration = float(self.get_parameter('startup_boost_duration').value)
        if not (math.isfinite(self.startup_boost_speed) and self.max_speed <= self.startup_boost_speed <= 2.0):
            raise ValueError('startup_boost_speed must be between cruise speed and 2.0 m/s')
        if not (math.isfinite(self.startup_boost_duration) and 0 <= self.startup_boost_duration <= 1.0):
            raise ValueError('startup_boost_duration must be within 0 to 1.0 seconds')
        # Steering limits are REAL wheel angles. steering_file (car/config/steering.yaml, written by
        # ece484_racing steer_calibrate) overrides max_left/right_steer and adds the per-side
        # command scale; without it the old VESC-model values 0.34 / 0.23 are used unchanged.
        self.declare_parameter('max_left_steer', 0.34)
        self.declare_parameter('max_right_steer', 0.23)
        self.declare_parameter('steering_file', '')
        self.max_steer = float(self.get_parameter('max_left_steer').value)
        self.min_steer = -float(self.get_parameter('max_right_steer').value)
        self.left_scale = self.right_scale = 1.0
        steering_file = os.path.expanduser(str(self.get_parameter('steering_file').value))
        if steering_file and os.path.isfile(steering_file):
            import yaml
            cal = yaml.safe_load(open(steering_file)) or {}
            self.max_steer = float(cal.get('max_left_steer', self.max_steer))
            self.min_steer = -float(cal.get('max_right_steer', -self.min_steer))
            self.left_scale = float(cal.get('left_scale', 1.0))
            self.right_scale = float(cal.get('right_scale', 1.0))
        if not (math.isfinite(self.max_steer) and 0 < self.max_steer <= 0.5
                and math.isfinite(self.min_steer) and -0.5 <= self.min_steer < 0
                and 0.5 <= self.left_scale <= 3.0 and 0.5 <= self.right_scale <= 3.0):
            raise ValueError('Steering limits must be within 0.5 rad and scales within 0.5..3')
        # Collision footprint centre ahead of base_link. 0.0 keeps the original box centred on
        # base_link. If base_link is the rear axle, the real body sits further forward (front
        # bumper ~0.45 m ahead), which is STRICTER ahead: on the 12-05 stop scans 0.17 unblocked
        # 10 of 24 stops vs 18 of 24 at 0.0 (both with calibrated steering). Measure the car first.
        self.declare_parameter('footprint_center_x', 0.0)
        self.footprint_center_x = float(self.get_parameter('footprint_center_x').value)
        # When no constant-steering arc is clear, try holding the current steering for these
        # distances first and then turning ("straight, then turn"), as a driver does at a tight corner.
        self.declare_parameter('delayed_turn_distances', [0.3, 0.6])
        self.delayed_turn_distances = [float(d) for d in self.get_parameter('delayed_turn_distances').value]
        self.delayed_turn = None
        # One candidate-bin change is scan/selection jitter, not a new maneuver.
        self.steering_settle_tolerance = max(self.max_steer, abs(self.min_steer)) / 10.0 + 0.005
        self.declare_parameter('safety_margin', 0.05)
        self.safety_margin = float(self.get_parameter('safety_margin').value)
        if not math.isfinite(self.safety_margin) or self.safety_margin < 0.0:
            raise ValueError('safety_margin must be finite and nonnegative')
        self.declare_parameter('wall_follow_side', 'corridor')
        self.wall_follow_side = str(self.get_parameter('wall_follow_side').value)
        if self.wall_follow_side not in ('none', 'left', 'right', 'corridor'):
            raise ValueError('wall_follow_side must be corridor, none, left, or right')
        self.declare_parameter('narrow_safety_margin', 0.03)
        self.narrow_safety_margin = float(self.get_parameter('narrow_safety_margin').value)
        if not (math.isfinite(self.narrow_safety_margin)
                and 0.02 <= self.narrow_safety_margin <= self.safety_margin):
            raise ValueError('narrow_safety_margin must be 0.02m or more and no larger than safety_margin')
        self.active_safety_margin = self.safety_margin
        self.wall_reference_distance = None
        self.wall_guidance = None
        self.corridor_last_tangent = None
        self.corridor_source = 'none'
        self.lookahead = 1.2
        self.scan_timeout = 0.5

        self.declare_parameter('base_frame', 'base_link')
        self.base_frame = self.get_parameter('base_frame').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.scan = None
        self.last_scan_time = None
        self.last_steer = 0.0
        self.steering_settle_until = 0.0
        self.diagnostic_counter = 0
        self.last_blockage_save = -float('inf')
        car_root = Path(os.environ.get('F1TENTH_CAR_DIR', str(Path.home() / 'f1tenth_rogue/f1tenth_ws/car')))
        self.blocked_scan_path = car_root / 'runtime/last_mapping_blockage.npz'

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            '/rogue_mapping/proposed_drive',
            10
        )

        self.live_drive_pub = None
        if not self.shadow_mode:
            self.live_drive_pub = self.create_publisher(
                AckermannDriveStamped, '/drive', 10
            )

        self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        self.create_subscription(
            VescStateStamped, '/sensors/core', self.motor_callback,
            qos_profile_sensor_data
        )

        self.create_timer(0.05, self.control_loop)
        mode = 'shadow proposals only' if self.shadow_mode else 'RB-enabled autonomous mapping'
        self.get_logger().info(
            f'Mapping controller started: {mode}; '
            f'{self.max_speed:.2f} m/s cruise, startup {self.startup_boost_speed:.2f} m/s for at most {self.startup_boost_duration:.2f}s, decay tau {self.startup_decay_tau:.2f}s; guidance {self.wall_follow_side}; SLAM runs separately'
        )

    def joy_callback(self, msg):
        was_held = self.deadman_held
        self.last_joy_time = time.monotonic()
        rb_down = len(msg.buttons) > 5 and bool(msg.buttons[5])
        if len(msg.buttons) > 5 and not rb_down:
            self.rb_released_since_start = True
        self.deadman_held = (
            self.rb_released_since_start and rb_down
            and not bool(msg.buttons[4])
        )
        if self.deadman_held and not was_held:
            self.reset_restart_state(reset_budget=True)
            self.startup_boost_pending = self.motor_speed_mps < 0.2
            self.startup_boost_started = None
            self.boost_moving_since = None
            self.startup_decay_started = None
        elif not self.deadman_held:
            self.cancel_startup_boost()
            self.reset_restart_state(reset_budget=True)
        if not self.shadow_mode and not self.deadman_held:
            self.drive(0.0, 0.0)

    def motor_callback(self, msg):
        self.last_motor_time = time.monotonic()
        self.motor_fault = bool(msg.state.fault_code)
        self.motor_speed_mps = abs(float(msg.state.speed)) / 4614.0
        if self.motor_fault:
            self.reset_restart_state()
        elif self.motor_speed_mps >= 0.3:
            if self.healthy_motor_since is None:
                self.healthy_motor_since = self.last_motor_time
            elif self.last_motor_time - self.healthy_motor_since >= 0.8:
                self.restart_attempts = 0
        else:
            self.healthy_motor_since = None
        if not self.shadow_mode and self.motor_fault:
            self.drive(0.0, 0.0)

    def drive_enabled(self):
        now = time.monotonic()
        return (
            self.deadman_held
            and self.last_joy_time is not None
            and now - self.last_joy_time <= 0.3
            and self.last_motor_time is not None
            and now - self.last_motor_time <= 0.5
            and not self.motor_fault
        )

    def scan_callback(self, msg):
        self.scan = msg
        self.last_scan_time = time.monotonic()

    def reset_restart_state(self, reset_budget=False):
        self.restart_pending = False
        self.restart_clear_since = None
        self.stall_since = None
        self.healthy_motor_since = None
        if reset_budget:
            self.restart_attempts = 0
            self.restart_next_allowed = 0.0

    def note_planning_pause(self):
        if not self.shadow_mode and self.drive_enabled():
            if (self.startup_boost_started is not None
                    or self.startup_decay_started is not None):
                self.cancel_startup_boost()
            self.restart_pending = True
            self.restart_clear_since = None
            self.stall_since = None

    def prepare_motion(self, now):
        # Called only after fresh scan, guidance, footprint and steering checks.
        if self.shadow_mode:
            return True
        if not self.drive_enabled():
            self.reset_restart_state()
            return False
        profile_active = (self.startup_boost_pending
                          or self.startup_decay_started is not None)
        if (not self.restart_pending and not profile_active
                and self.last_command_speed >= self.max_speed * 0.9
                and self.motor_speed_mps < 0.15):
            if self.stall_since is None:
                self.stall_since = now
            elif now - self.stall_since >= 0.35:
                self.restart_pending = True
                self.restart_clear_since = None
        else:
            self.stall_since = None
        if not self.restart_pending:
            return True
        if self.motor_speed_mps >= 0.25 or profile_active:
            self.restart_pending = False
            self.restart_clear_since = None
            return True
        if self.restart_clear_since is None:
            self.restart_clear_since = now
        if now - self.restart_clear_since < 0.25 or now < self.restart_next_allowed:
            return False
        if self.restart_attempts >= 2:
            self.get_logger().warn(
                'Automatic restart limit reached; release RB and inspect motor/track',
                throttle_duration_sec=2.0
            )
            return False
        self.restart_attempts += 1
        self.restart_next_allowed = now + 2.0
        self.restart_pending = False
        self.restart_clear_since = None
        self.stall_since = None
        self.startup_boost_pending = True
        self.startup_boost_started = None
        self.startup_decay_started = None
        self.boost_moving_since = None
        self.get_logger().info('Clear-path restart: applying bounded startup profile')
        return True

    def cancel_startup_boost(self):
        self.startup_boost_pending = False
        self.startup_boost_started = None
        self.boost_moving_since = None
        self.startup_decay_started = None

    def moving_speed(self, now=None):
        # One startup profile per RB engagement. Safety stops cancel every phase.
        now = time.monotonic() if now is None else now
        if self.startup_boost_pending:
            if self.startup_boost_started is None:
                self.startup_boost_started = now
            elapsed = max(0.0, now - self.startup_boost_started)
            if self.motor_speed_mps >= 0.2:
                if self.boost_moving_since is None:
                    self.boost_moving_since = now
            else:
                self.boost_moving_since = None
            moving = (self.boost_moving_since is not None
                      and now - self.boost_moving_since >= 0.1)
            if elapsed >= self.startup_boost_duration or (elapsed >= 0.5 and moving):
                # Begin at the boost speed, with no instantaneous drop to cruise.
                self.startup_boost_pending = False
                self.startup_decay_started = now
            else:
                return self.startup_boost_speed
        if self.startup_decay_started is not None:
            elapsed = max(0.0, now - self.startup_decay_started)
            excess = (self.startup_boost_speed - self.max_speed) * math.exp(
                -elapsed / self.startup_decay_tau
            )
            # End the asymptotic tail within 0.01 m/s of cruise.
            if excess <= 0.01:
                self.cancel_startup_boost()
                return self.max_speed
            return self.max_speed + excess
        return self.max_speed

    def drive(self, speed, steer, preserve_startup=False):
        if speed <= 0.0 and not preserve_startup:
            self.cancel_startup_boost()
            self.reset_restart_state()
            self.steering_settle_until = 0.0
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = self.steer_command(steer)
        self.drive_pub.publish(msg)
        if self.live_drive_pub is not None:
            if not self.drive_enabled():
                self.cancel_startup_boost()
                self.reset_restart_state()
                msg.drive.speed = 0.0
                msg.drive.steering_angle = 0.0
            self.live_drive_pub.publish(msg)
        self.last_steer = float(steer) if msg.drive.steering_angle != 0.0 or steer == 0.0 else 0.0
        self.last_command_speed = float(msg.drive.speed)

    def steer_command(self, steer):
        """Real wheel angle -> AckermannDrive.steering_angle (calibrated per-side scale)."""
        steer = float(np.clip(steer, self.min_steer, self.max_steer))
        return steer * (self.left_scale if steer >= 0.0 else self.right_scale)

    def scan_to_points(self, scan):
        """Convert LiDAR readings into base_link coordinates."""

        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                scan.header.frame_id,
                Time()
            )
        except TransformException as exc:
            self.get_logger().warn(
                f'LiDAR TF unavailable: {exc}',
                throttle_duration_sec=2.0
            )
            return np.empty((0, 2))

        q = transform.transform.rotation

        # This planner assumes a planar, upright LiDAR.
        # Reject significant roll or pitch.
        roll_indicator = 2.0 * (q.w*q.x + q.y*q.z)
        pitch_indicator = 2.0 * (q.w*q.y - q.z*q.x)

        if abs(roll_indicator) > 0.05 or abs(pitch_indicator) > 0.05:
            self.get_logger().warn(
                'LiDAR is not approximately planar',
                throttle_duration_sec=2.0
            )
            return np.empty((0, 2))

        yaw = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        tx = transform.transform.translation.x
        ty = transform.transform.translation.y

        ranges = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + (
            np.arange(len(ranges)) * scan.angle_increment
        )

        valid = (
            np.isfinite(ranges)
            & (ranges >= scan.range_min)
            & (ranges <= scan.range_max)
        )

        ranges = ranges[valid]
        angles = angles[valid]

        if len(ranges) == 0:
            return np.empty((0, 2))

        # First calculate points in the laser frame.
        lx = ranges * np.cos(angles)
        ly = ranges * np.sin(angles)

        # Rotate and translate into base_link.
        c = math.cos(yaw)
        sn = math.sin(yaw)

        bx = c * lx - sn * ly + tx
        by = sn * lx + c * ly + ty

        points = np.column_stack((bx, by))
        points = self.filter_body_returns(points, tx, ty, np.flatnonzero(valid))

        # Preserve nearby points for collision checking.
        # Downsampling will be revisited after benchmarking.
        points = points[
            np.linalg.norm(points, axis=1) < 4.0
        ]

        return points

    @staticmethod
    def filter_body_returns(points, laser_x, laser_y, beam_indices=None):
        # Observed chassis returns immediately behind the LiDAR.
        behind = points[:, 0] < laser_x
        body_returns = (
            (points[:, 0] >= laser_x - 0.12)
            & behind
            & (np.abs(points[:, 1] - laser_y) <= 0.155)
        )
        if beam_indices is not None and np.any(body_returns):
            # Mixed returns on the chassis edge were observed up to four adjacent
            # beams (1.0 degree). Limit filtering to nearby rear returns;
            # preserve forward returns and the rest of the rear/side scan.
            near_body_edge = np.isin(
                beam_indices,
                (beam_indices[body_returns, None] + np.arange(-4, 5)).ravel()
            )
            near_laser = np.linalg.norm(
                points - np.array([laser_x, laser_y]), axis=1
            ) < 0.4
            body_returns |= near_body_edge & behind & near_laser
        return points[~body_returns]

    def record_blockage(self, points, reason):
        now = time.monotonic()
        if now - self.last_blockage_save < 2.0:
            return
        self.last_blockage_save = now
        try:
            self.blocked_scan_path.parent.mkdir(parents=True, exist_ok=True)
            np.savez(
                self.blocked_scan_path, points=points, reason=reason,
                ranges=np.asarray(self.scan.ranges),
                angle_min=self.scan.angle_min,
                angle_increment=self.scan.angle_increment,
                width=self.car_width, length=self.car_length,
                margin=self.active_safety_margin, preferred_margin=self.safety_margin, lookahead=self.lookahead,
                max_steer=self.max_steer, last_steer=self.last_steer,
                wall_side=self.wall_follow_side,
                timestamp=self.get_clock().now().nanoseconds / 1e9
            )
            self.get_logger().info(
                f'Saved blocked scan ({reason}) to {self.blocked_scan_path}'
            )
        except OSError as exc:
            self.get_logger().warn(f'Could not save blocked scan: {exc}')

    @staticmethod
    def fit_side_wall(points, side):
        # Fit a locally continuous side boundary, not the farthest open gap.
        roi = points[(points[:, 0] > -0.1) & (points[:, 0] < 1.5)
                     & (side * points[:, 1] > 0.21)
                     & (side * points[:, 1] < 1.5)]
        if len(roi) < 12:
            return None
        if len(roi) > 80:
            roi = roi[np.linspace(0, len(roi) - 1, 80).astype(int)]
        best = None
        best_score = 0.0
        stride = max(1, len(roi) // 10)
        for i in range(0, len(roi), stride):
            for j in range(i + stride, len(roi), stride):
                tangent = roi[j] - roi[i]
                length = np.linalg.norm(tangent)
                if length < 0.3:
                    continue
                tangent = tangent / length
                if tangent[0] < 0:
                    tangent = -tangent
                if tangent[0] < 0.5:
                    continue
                normal = side * np.array([-tangent[1], tangent[0]])
                offset = float(roi[i] @ normal)
                if not 0.21 < offset < 1.5:
                    continue
                mask = np.abs(roi @ normal - offset) < 0.035
                inliers = roi[mask]
                if len(inliers) < 12 or np.ptp(inliers @ tangent) < 0.4:
                    continue
                score = len(inliers) / (1.0 + offset)
                if score > best_score:
                    best_score = score
                    best = inliers
        if best is None:
            return None
        center = np.mean(best, axis=0)
        _, vectors = np.linalg.eigh((best - center).T @ (best - center))
        tangent = vectors[:, -1]
        if tangent[0] < 0:
            tangent = -tangent
        if tangent[0] < 0.5:
            return None
        normal = side * np.array([-tangent[1], tangent[0]])
        offset = float(center @ normal)
        return normal, offset, tangent

    def update_corridor_guidance(self, points):
        left = self.fit_side_wall(points, 1)
        right = self.fit_side_wall(points, -1)
        if left is not None and right is not None:
            tangent = left[2] + right[2]
            tangent = tangent / np.linalg.norm(tangent)
            normal = np.array([-tangent[1], tangent[0]])
            # Intersect both boundary lines with a cross-section at the car.
            left_lateral = left[1] / float(left[0] @ normal)
            right_lateral = right[1] / float(right[0] @ normal)
            half_width = (left_lateral - right_lateral) / 2.0
            minimum = self.car_width / 2.0 + self.narrow_safety_margin
            width_consistent = (self.wall_reference_distance is None
                                or half_width <= 1.15 * self.wall_reference_distance)
            if (left[2] @ right[2] > 0.85 and minimum < half_width < 0.8
                    and width_consistent):
                if self.wall_reference_distance is None:
                    self.wall_reference_distance = half_width
                else:
                    self.wall_reference_distance = (0.9 * self.wall_reference_distance
                                                    + 0.1 * half_width)
                center_lateral = (left_lateral + right_lateral) / 2.0
                self.wall_guidance = normal, center_lateral, tangent, 0.0
                self.corridor_last_tangent = tangent
                self.corridor_source = 'both'
                return
        # When one boundary opens or turns away, retain the known corridor
        # width and use whichever continuous wall best matches that corridor.
        options = [(wall, name) for wall, name in [(left, 'left'), (right, 'right')]
                   if wall is not None]
        if not options:
            return
        reference = self.wall_reference_distance
        if reference is None:
            reference = 0.4
        def continuity(option):
            wall, _ = option
            cost = abs(wall[1] - reference)
            if self.corridor_last_tangent is not None:
                cost += 0.4 * (1.0 - float(wall[2] @ self.corridor_last_tangent))
            return cost
        wall, name = min(options, key=continuity)
        normal, offset, tangent = wall
        self.wall_guidance = normal, offset, tangent, reference
        self.corridor_last_tangent = tangent
        self.corridor_source = name

    def update_wall_guidance(self, points):
        self.wall_guidance = None
        self.corridor_source = 'none'
        if self.wall_follow_side == 'none':
            return
        if self.wall_follow_side == 'corridor':
            self.update_corridor_guidance(points)
            return
        side = 1 if self.wall_follow_side == 'left' else -1
        wall = self.fit_side_wall(points, side)
        if wall is None:
            return
        normal, offset, tangent = wall
        other = self.fit_side_wall(points, -side)
        if other is not None and np.dot(tangent, other[2]) > 0.95:
            candidate = (offset + other[1]) / 2.0
            minimum = self.car_width / 2.0 + self.safety_margin
            if minimum < candidate < 0.8:
                # Remember corridor width across an abrupt outer-wall opening.
                if self.wall_reference_distance is None:
                    self.wall_reference_distance = candidate
                elif candidate <= self.wall_reference_distance * 1.15:
                    self.wall_reference_distance = (
                        0.9 * self.wall_reference_distance + 0.1 * candidate
                    )
        target_distance = self.wall_reference_distance
        if target_distance is None:
            target_distance = 0.4
        self.wall_guidance = normal, offset, tangent, target_distance

    def steering_candidates(self):
        # Include straight ahead and respect the asymmetric configured range.
        return np.concatenate((np.linspace(self.min_steer, 0.0, 11)[:-1],
                               np.linspace(0.0, self.max_steer, 11)))

    def simulate_path(self, steering, delayed=None):
        """Predict the path using a kinematic bicycle model.

        delayed=(distance, later_steering): drive `steering` for `distance`, then `later_steering`.
        """
        x, y, yaw = 0.0, 0.0, 0.0
        path = []

        ds = 0.10
        steps = int(self.lookahead / ds)

        for i in range(steps):
            st = steering if delayed is None or i * ds < delayed[0] else delayed[1]
            yaw += ds * math.tan(st) / self.wheelbase
            x += ds * math.cos(yaw)
            y += ds * math.sin(yaw)
            path.append((x, y, yaw))

        return path

    def evaluate_path(self, steering, points, margin=None, delayed=None):
        path = self.simulate_path(steering, delayed)
        margin = self.safety_margin if margin is None else margin
        half_width = self.car_width / 2 + margin
        half_length = self.car_length / 2 + margin

        # Use the same footprint throughout the predicted path.
        min_clearance = float('inf')

        for x, y, yaw in path:
            dx = points[:, 0] - x
            dy = points[:, 1] - y

            c = math.cos(yaw)
            s = math.sin(yaw)

            # Transform obstacles into the predicted car frame (box centre footprint_center_x ahead).
            dx = dx - self.footprint_center_x * c
            dy = dy - self.footprint_center_x * s
            local_x = c * dx + s * dy
            local_y = -s * dx + c * dy

            outside_x = np.maximum(
                np.abs(local_x) - half_length, 0.0
            )
            outside_y = np.maximum(
                np.abs(local_y) - half_width, 0.0
            )

            distances = np.hypot(outside_x, outside_y)
            clearance = float(np.min(distances))

            if clearance <= 0.0:
                return None

            min_clearance = min(min_clearance, clearance)

        # Prefer forward progress, clearance and smooth steering.
        end_x, end_y, _ = path[-1]

        score = (
            1.0 * end_x
            + 0.7 * min(min_clearance, 1.0)
            - 0.20 * abs(steering)
            - 0.15 * abs(steering - self.last_steer)
        )

        if self.wall_guidance is not None:
            normal, offset, tangent, target_distance = self.wall_guidance
            end_distance = offset - float(normal @ np.array([end_x, end_y]))
            target_heading = math.atan2(tangent[1], tangent[0])
            heading_error = math.atan2(
                math.sin(path[-1][2] - target_heading),
                math.cos(path[-1][2] - target_heading)
            )
            lateral_weight = 2.0 if self.wall_follow_side == 'corridor' else 1.2
            score -= lateral_weight * abs(end_distance - target_distance)
            score -= 0.6 * abs(heading_error)
        return score, min_clearance

    def control_loop(self):
        if not self.shadow_mode and not self.drive_enabled():
            self.drive(0.0, 0.0)
            self.last_steer = 0.0
            return

        if self.scan is None or self.last_scan_time is None:
            self.drive(0.0, 0.0)
            return

        if time.monotonic() - self.last_scan_time > self.scan_timeout:
            self.drive(0.0, 0.0)
            return

        stamp = self.scan.header.stamp
        stamp_seconds = stamp.sec + stamp.nanosec * 1e-9
        scan_age = self.get_clock().now().nanoseconds * 1e-9 - stamp_seconds
        if stamp_seconds <= 0 or scan_age < -0.1 or scan_age > self.scan_timeout:
            self.drive(0.0, 0.0)
            return

        points = self.scan_to_points(self.scan)

        if len(points) < 20:
            self.drive(0.0, 0.0)
            return

        self.update_wall_guidance(points)
        if self.wall_follow_side == 'corridor' and self.wall_guidance is None:
            self.drive(0.0, 0.0)
            self.note_planning_pause()
            self.record_blockage(points, 'no_continuous_boundary')
            self.get_logger().warn(
                'No continuous track boundary fitted: stopping',
                throttle_duration_sec=2.0
            )
            return

        candidates = self.steering_candidates()

        margins = [self.safety_margin]
        if self.narrow_safety_margin < self.safety_margin:
            margins.append(self.narrow_safety_margin)
        for margin in margins:
            self.active_safety_margin = margin
            rejected_paths = 0
            safe_paths = 0
            best_score = -float('inf')
            best_steering = None
            for candidate in candidates:
                result = self.evaluate_path(candidate, points, margin=margin)
                if result is None:
                    rejected_paths += 1
                    continue
                safe_paths += 1
                score, clearance = result
                if score > best_score:
                    best_score = score
                    best_steering = candidate
            if best_steering is not None:
                break

        self.delayed_turn = None
        if best_steering is None and self.delayed_turn_distances:
            # "Straight, then turn": keep the current steering for a bit, then any candidate.
            for margin in margins:
                self.active_safety_margin = margin
                for d in self.delayed_turn_distances:
                    for candidate in candidates:
                        result = self.evaluate_path(self.last_steer, points, margin=margin,
                                                    delayed=(d, candidate))
                        if result is not None and result[0] > best_score:
                            best_score, best_steering = result[0], self.last_steer
                            self.delayed_turn = (d, candidate)
                if best_steering is not None:
                    break
            if self.delayed_turn is not None:
                self.get_logger().info(
                    f'No single arc clear; holding {self.last_steer:.3f} rad for '
                    f'{self.delayed_turn[0]:.1f} m, then {self.delayed_turn[1]:.3f} rad',
                    throttle_duration_sec=1.0)

        if best_steering is None:
            self.get_logger().warn(
                f'All paths rejected: {rejected_paths} candidates',
                throttle_duration_sec=2.0
            )
            self.drive(0.0, 0.0)
            self.note_planning_pause()
            self.record_blockage(points, 'no_clear_arc')
            self.get_logger().warn(
                'No safe predicted path: stopping',
                throttle_duration_sec=2.0
            )
            return

        # Limit abrupt steering changes.
        max_change = 0.08
        steering = float(np.clip(
            best_steering,
            self.last_steer - max_change,
            self.last_steer + max_change
        ))

        # If the limited turn is blocked but the target turn is clear,
        # advance steering while stationary rather than freezing at zero steer.
        now = time.monotonic()
        cold_launch = (
            self.motor_speed_mps < 0.25
            and ((self.startup_boost_pending and self.startup_boost_started is None)
                 or self.restart_pending)
        )
        if cold_launch and abs(best_steering - self.last_steer) > self.steering_settle_tolerance:
            self.note_planning_pause()
            self.steering_settle_until = now + 0.2
            command = self.last_steer if self.motor_speed_mps > 0.05 else steering
            self.drive(0.0, command, preserve_startup=True)
            return
        if self.evaluate_path(steering, points, margin=self.active_safety_margin,
                              delayed=self.delayed_turn) is None:
            self.note_planning_pause()
            self.steering_settle_until = now + 0.2
            if self.motor_speed_mps > 0.05:
                self.drive(0.0, self.last_steer, preserve_startup=True)
                return
            self.drive(0.0, steering, preserve_startup=True)
            self.record_blockage(points, 'steering_alignment')
            self.get_logger().info(
                f'Aligning wheels while stopped: {steering:.3f} rad '
                f'toward {best_steering:.3f} rad',
                throttle_duration_sec=2.0
            )
            return

        if self.steering_settle_until > 0.0:
            if abs(steering - self.last_steer) > self.steering_settle_tolerance:
                self.steering_settle_until = now + 0.2
            if now < self.steering_settle_until:
                self.note_planning_pause()
                self.drive(0.0, steering, preserve_startup=True)
                return
            self.steering_settle_until = 0.0

        self.last_steer = steering
        _, actual_clearance = self.evaluate_path(steering, points, margin=self.active_safety_margin,
                                                 delayed=self.delayed_turn)

        # Initial mapping uses a steady crawl. The former scaling requested
        # 0.08 m/s (369 ERPM), which produced zero measured motor rotation.
        # Collision rejection, deadman and stale-input stops still command zero.
        if not self.prepare_motion(now):
            self.drive(0.0, steering, preserve_startup=True)
            return
        speed = self.moving_speed(now)

        self.diagnostic_counter += 1

        if self.diagnostic_counter % 20 == 0:
            self.get_logger().info(
                f'Safe paths: {safe_paths}/21 | '
                f'Steer: {steering:.3f} rad | '
                f'Speed: {speed:.3f} m/s | '
                f'Clearance: {actual_clearance:.3f} m | Margin: {self.active_safety_margin:.3f} m | Boundary: {self.corridor_source}'
            )

        self.drive(speed, steering)

    def stop(self):
        for _ in range(5):
            if not rclpy.ok(context=self.context):
                break
            self.drive(0.0, 0.0)
            time.sleep(0.02)


def main(args=None):
    rclpy.init(args=args)
    node = MappingController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
