"""Odometry from VESC wheel speed + RealSense D435i gyro (replaces vesc_to_odom's servo-based yaw).

Reads the gyro directly through pyrealsense2. On car3 that must be the RSUSB build in
f1tenth_ws/rsimu (the Jetson kernel has no HID sensor drivers, so the apt/ROS librealsense never
sees the IMU); car/scripts/start_imu_odom.sh sets PYTHONPATH/LD_LIBRARY_PATH for it. The ROS
realsense2_camera driver must not be running: only one process can own the camera.

Startup: waits until it sees calib_seconds of still gyro (and zero wheel speed) to measure the
gyro bias; it publishes nothing before that.

Parameters (speed_to_erpm_gain/offset come from car/config/vesc_car.yaml via --params-file):
  erpm_sign (+1.0, as car3's patched vesc_to_odom), odom_topic (/odom), odom_frame (odom),
  base_frame (base_link), publish_tf (true),
  yaw_axis (y), yaw_sign (-1.0), gyro_fps (200), calib_seconds (2.0), publish_rate (50.0),
  publish_imu (true), imu_frame (camera_imu)
"""
import math
import threading

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster
from vesc_msgs.msg import VescStateStamped

from ece484_racing.imu_odom_core import (BiasCalibrator, OdomIntegrator, speed_from_erpm,
                                         yaw_rate)


class ImuOdom(Node):
    def __init__(self):
        super().__init__('imu_odom')
        p = self.declare_parameter
        self.gain = p('speed_to_erpm_gain', 4112.8).value
        self.offset = p('speed_to_erpm_offset', 0.0).value
        self.speed_sign = float(p('erpm_sign', 1.0).value)
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        self.publish_tf = p('publish_tf', True).value
        self.axis = p('yaw_axis', 'y').value
        self.sign = float(p('yaw_sign', -1.0).value)
        self.gyro_fps = int(p('gyro_fps', 200).value)
        calib = float(p('calib_seconds', 2.0).value)
        rate = float(p('publish_rate', 50.0).value)
        self.publish_imu = p('publish_imu', True).value
        self.imu_frame = p('imu_frame', 'camera_imu').value
        odom_topic = p('odom_topic', '/odom').value

        self.lock = threading.Lock()
        # 80 % of the expected sample count: the first frames after start can carry stale
        # timestamps that make 2 s of 'camera time' pass in a fraction of a second.
        self.calib = BiasCalibrator(duration=calib, min_samples=int(0.8 * calib * self.gyro_fps))
        self.skip = 10
        self.bias = None
        self.integ = OdomIntegrator()
        self.last_gyro = (0.0, 0.0, 0.0)
        self.moving = False
        self.n_gyro = 0

        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self.imu_pub = self.create_publisher(Imu, '~/imu', 50) if self.publish_imu else None
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(VescStateStamped, '/sensors/core', self.on_core, 10)
        self.create_timer(1.0 / rate, self.on_timer)
        self.create_timer(2.0, self.on_status)

        import pyrealsense2 as rs
        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, self.gyro_fps)
        self.pipe.start(cfg, self.on_frame)
        self.get_logger().info(
            f'imu_odom: gyro {self.gyro_fps} Hz, yaw = {self.sign:+.0f} * gyro_{self.axis}, '
            f'publishing {odom_topic} (tf {"on" if self.publish_tf else "off"}); '
            f'hold the car still for {calib:.1f} s to calibrate')

    def stop(self):
        try:
            self.pipe.stop()
        except Exception:  # noqa: BLE001 - already stopped / camera gone
            pass

    def on_core(self, msg):
        v = speed_from_erpm(msg.state.speed, self.gain, self.offset, sign=self.speed_sign)
        t = self.get_clock().now().nanoseconds * 1e-9
        with self.lock:
            self.moving = v != 0.0
            self.integ.set_speed(t, v)

    def on_frame(self, frame):
        # librealsense thread. Camera timestamps (ms) give exact dt; pose uses the ROS clock
        # only for wheel-speed staleness, so convert gyro time to the ROS clock once.
        m = frame.as_motion_frame()
        d = m.get_motion_data()
        g = (d.x, d.y, d.z)
        tc = m.get_timestamp() * 1e-3
        with self.lock:
            if self.skip > 0:
                self.skip -= 1
                return
            if not hasattr(self, 'clock_off'):
                self.clock_off = self.get_clock().now().nanoseconds * 1e-9 - tc
            t = tc + self.clock_off
            self.last_gyro = g
            self.n_gyro += 1
            if self.bias is None:
                b = self.calib.add(tc, g, moving=self.moving)
                if b is not None:
                    self.bias = b
                    self.get_logger().info(f'gyro bias calibrated from {self.calib.n} samples: '
                                           f'{[round(x, 5) for x in b]} rad/s')
                return
            self.integ.add_gyro(t, yaw_rate(g, self.axis, self.sign, self.bias))

    def on_status(self):
        with self.lock:
            if self.bias is None:
                self.get_logger().info(
                    f'waiting for still car to calibrate gyro ({self.n_gyro} samples so far, '
                    f'{self.calib.restarts} restarts)', throttle_duration_sec=5.0)

    def on_timer(self):
        with self.lock:
            if self.bias is None:
                return
            x, y, yaw, v, w = self.integ.x, self.integ.y, self.integ.yaw, self.integ.v, self.integ.w
            g = self.last_gyro
        now = self.get_clock().now().to_msg()
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, self.odom_frame, self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        pc = [0.0] * 36
        pc[0] = pc[7] = 0.02
        pc[14] = pc[21] = pc[28] = 1e6
        pc[35] = 0.01
        o.pose.covariance = pc
        tc = [0.0] * 36
        tc[0], tc[7] = 0.01, 1e-4
        tc[14] = tc[21] = tc[28] = 1e6
        tc[35] = 1e-4
        o.twist.covariance = tc
        self.odom_pub.publish(o)
        if self.tf_pub:
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = now, self.odom_frame, self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = x, y
            tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
            self.tf_pub.sendTransform(tf)
        if self.imu_pub:
            m = Imu()
            m.header.stamp, m.header.frame_id = now, self.imu_frame
            m.orientation_covariance[0] = -1.0     # no orientation estimate
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = g
            m.angular_velocity_covariance[0] = m.angular_velocity_covariance[4] = \
                m.angular_velocity_covariance[8] = 0.0026 ** 2
            m.linear_acceleration_covariance[0] = -1.0   # accel not streamed
            self.imu_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = ImuOdom()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
