"""Scan-to-map localizer: a lidar-first replacement for AMCL on a saved map.

Why: on 12-05 the motor stuttered and then lurched; wheel odometry undercounted the motion by
~35 %, and AMCL (which only updates when odometry says the car moved, and spreads its particles
in proportion to that motion) ended 0.75 m behind the real car. Replaying that bag: AMCL with 5x
more odometry noise was still 0.6 m off, slam_toolbox localization 0.55 m; matching every scan
straight against the map stayed within 6 cm (2 ms per scan).

Every scan:
  1. predict:  pose = last pose + odometry motion since the last scan (odom -> base_link TF)
  2. match:    hill-climb (x, y, yaw) from the prediction to minimise the mean distance from the
               scan's points to the nearest occupied map cell (distance field clipped at 0.3 m),
               plus prior_weight * |xy - prediction|^2 so long featureless corridors do not slide.
               Steps 5 / 2 / 1 / 0.5 cm and the same in rad. If the fit is poor, it also tries a
               +-0.3 m / +-0.2 rad grid of starts.
  3. publish:  TF map -> odom (like AMCL, post-dated by transform_tolerance), the pose on ~/pose
               (PoseWithCovarianceStamped) and ~/quality = [mean point-to-wall distance m,
               fraction of points within 5 cm, seconds since the previous update].

Initial pose from parameters (initial_pose.x/y/yaw, same as AMCL) or /initialpose (RViz).
"""
import math
import os
import signal

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compose(a, b):
    """Pose a (x, y, yaw) followed by relative pose b in a's frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    if data[:2] not in (b'P5', b'P2'):
        from PIL import Image  # other image formats
        return np.array(Image.open(path).convert('L'))
    tokens, i = [], 2
    while len(tokens) < 3:  # width, height, maxval (skip comments)
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(int(data[i:j]))
        i = j
    w, h, maxval = tokens
    i += 1
    if data[:2] == b'P2':
        return np.array(data[i:].split(), dtype=np.int32).reshape(h, w)
    dtype = np.uint8 if maxval < 256 else np.dtype('>u2')
    return np.frombuffer(data, dtype=dtype, count=w * h, offset=i).reshape(h, w)


class MapMatcher:
    """Distance field of a map_server map + the scan matcher (pure numpy, no ROS)."""

    def __init__(self, map_yaml, clip=0.3):
        from scipy import ndimage
        meta = yaml.safe_load(open(os.path.expanduser(map_yaml)))
        img_path = meta['image']
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(os.path.expanduser(map_yaml)), img_path)
        img = read_pgm(img_path).astype(np.float64)
        maxv = 255.0 if img.max() <= 255 else 65535.0
        occ_p = img / maxv if meta.get('negate', 0) else (maxv - img) / maxv
        occupied = occ_p > float(meta.get('occupied_thresh', 0.65))
        self.res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        self.h, self.w = occupied.shape
        self.clip = clip
        self.df = np.minimum(ndimage.distance_transform_edt(~occupied) * self.res, clip).astype(np.float32)

    def distances(self, pts, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        gx = x + c * pts[0] - s * pts[1]
        gy = y + s * pts[0] + c * pts[1]
        j = ((gx - self.ox) / self.res).astype(np.int32)
        i = (self.h - 1 - ((gy - self.oy) / self.res)).astype(np.int32)
        ok = (i >= 0) & (i < self.h) & (j >= 0) & (j < self.w)
        d = np.full(len(gx), self.clip, np.float32)
        d[ok] = self.df[i[ok], j[ok]]
        return d

    def match(self, pts, pred, prior_weight=0.05, wide=False):
        px, py = pred[0], pred[1]

        def cost(x, y, yaw):
            return float(self.distances(pts, x, y, yaw).mean()) + prior_weight * ((x - px) ** 2 + (y - py) ** 2)

        starts = [tuple(pred)]
        if wide:
            for dx in (-0.3, -0.15, 0.0, 0.15, 0.3):
                for dy in (-0.3, -0.15, 0.0, 0.15, 0.3):
                    for dyaw in (-0.2, 0.0, 0.2):
                        c, s = math.cos(pred[2]), math.sin(pred[2])
                        starts.append((px + c * dx - s * dy, py + s * dx + c * dy, pred[2] + dyaw))
            starts.sort(key=lambda p: cost(*p))
            starts = starts[:3]
        best = None
        for st in starts:
            b = (cost(*st), *st)
            for step in (0.05, 0.02, 0.01, 0.005):
                improved = True
                while improved:
                    improved = False
                    for dx, dy, dz in ((step, 0, 0), (-step, 0, 0), (0, step, 0), (0, -step, 0),
                                       (0, 0, step), (0, 0, -step)):
                        cand = (b[1] + dx, b[2] + dy, b[3] + dz)
                        v = cost(*cand)
                        if v < b[0] - 1e-7:
                            b, improved = (v, *cand), True
            if best is None or b[0] < best[0]:
                best = b
        pose = (best[1], best[2], wrap(best[3]))
        d = self.distances(pts, *pose)
        return pose, float(d.mean()), float(np.mean(d < 0.05))


class ScanLocalizer(Node):
    def __init__(self):
        super().__init__('scan_localizer')
        p = self.declare_parameter
        self.map_frame = p('map_frame', 'map').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        map_yaml = p('map_yaml', '').value
        self.beam_step = int(p('beam_step', 3).value)
        self.min_range = float(p('min_range', 0.1).value)
        self.max_range = float(p('max_range', 8.0).value)
        self.prior_weight = float(p('prior_weight', 0.05).value)
        self.good_fit = float(p('good_fit', 0.05).value)   # m mean distance; worse -> wide search
        self.tf_tol = float(p('transform_tolerance', 0.1).value)
        self.laser_x = float(p('laser_x', 0.27).value)    # used only if the laser TF is missing
        self.pose = (float(p('initial_pose.x', 0.0).value), float(p('initial_pose.y', 0.0).value),
                     float(p('initial_pose.yaw', 0.0).value))
        self.matcher = MapMatcher(map_yaml)
        self.laser_pose = None       # laser in base_frame
        self.last_odom = None        # odom -> base at the previous scan
        self.map_odom = None
        self.last_update = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.br = TransformBroadcaster(self)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '~/pose', 10)
        self.q_pub = self.create_publisher(Float32MultiArray, '~/quality', 10)
        self.create_subscription(LaserScan, p('scan_topic', '/scan').value, self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initialpose_cb, 10)
        self.create_timer(0.02, self.publish_tf)
        self.get_logger().info(
            f'Scan localizer on {map_yaml} ({self.matcher.w}x{self.matcher.h} @ {self.matcher.res} m), '
            f'initial pose {self.pose[0]:.3f} {self.pose[1]:.3f} {self.pose[2]:.3f}')

    def initialpose_cb(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_of(q))
        self.last_odom = None
        self.get_logger().info(f'Initial pose set: {self.pose[0]:.3f} {self.pose[1]:.3f} {self.pose[2]:.3f}')

    def lookup(self, target, source, stamp):
        try:
            tf = self.tf_buffer.lookup_transform(target, source, stamp, timeout=Duration(seconds=0.0))
        except Exception:
            try:
                tf = self.tf_buffer.lookup_transform(target, source, Time())
            except Exception:
                return None
        t = tf.transform.translation
        return (t.x, t.y, yaw_of(tf.transform.rotation))

    def scan_cb(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        if self.laser_pose is None:
            lp = self.lookup(self.base_frame, msg.header.frame_id, Time())
            if lp is None:
                self.get_logger().warn(f'No TF {self.base_frame}->{msg.header.frame_id}; assuming '
                                       f'laser_x={self.laser_x}', throttle_duration_sec=5.0)
                lp = (self.laser_x, 0.0, 0.0)
            self.laser_pose = lp
        odom = self.lookup(self.odom_frame, self.base_frame, stamp)
        if odom is None:
            self.get_logger().warn(f'No TF {self.odom_frame}->{self.base_frame}', throttle_duration_sec=2.0)
            return
        pred = self.pose if self.last_odom is None else compose(self.pose, compose(inverse(self.last_odom), odom))
        r = np.asarray(msg.ranges, dtype=np.float32)
        a = msg.angle_min + msg.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > self.min_range) & (r < self.max_range)
        ok &= (np.arange(len(r)) % self.beam_step) == 0
        lx, ly, lyaw = self.laser_pose
        bx = r[ok] * np.cos(a[ok] + lyaw)
        by = r[ok] * np.sin(a[ok] + lyaw)
        if len(bx) < 30:
            self.get_logger().warn('Too few lidar points to localize', throttle_duration_sec=2.0)
            return
        pts = np.vstack((lx + bx, ly + by))
        pose, fit, inliers = self.matcher.match(pts, pred, self.prior_weight)
        if fit > self.good_fit:
            pose2, fit2, inl2 = self.matcher.match(pts, pred, self.prior_weight, wide=True)
            if fit2 < fit:
                pose, fit, inliers = pose2, fit2, inl2
        now = self.get_clock().now()
        dt = 0.0 if self.last_update is None else (now - self.last_update).nanoseconds * 1e-9
        self.pose, self.last_odom, self.last_update = pose, odom, now
        self.map_odom = compose(pose, inverse(odom))
        self.publish_tf()
        out = PoseWithCovarianceStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.map_frame
        out.pose.pose.position.x, out.pose.pose.position.y = pose[0], pose[1]
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        var = max(fit, 0.01) ** 2
        out.pose.covariance[0] = out.pose.covariance[7] = var
        out.pose.covariance[35] = (var / 0.25)
        self.pose_pub.publish(out)
        self.q_pub.publish(Float32MultiArray(data=[fit, inliers, dt]))

    def publish_tf(self):
        if self.map_odom is None:
            return
        t = TransformStamped()
        t.header.stamp = (self.get_clock().now() + Duration(seconds=self.tf_tol)).to_msg()
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.translation.x, t.transform.translation.y = self.map_odom[0], self.map_odom[1]
        t.transform.rotation.z = math.sin(self.map_odom[2] / 2)
        t.transform.rotation.w = math.cos(self.map_odom[2] / 2)
        self.br.sendTransform(t)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = ScanLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
