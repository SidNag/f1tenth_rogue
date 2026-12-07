"""Wheel-speed + gyro dead reckoning, without ROS (unit-testable).

Heading comes from the RealSense D435i gyro instead of the commanded servo angle, distance from
the VESC's measured ERPM. Measured on car3 (2026-12-07): the camera is mounted upright, so the
car's yaw rate is -gyro_y (camera y axis points down); still-car gyro_y bias ~+0.0016 rad/s,
noise ~0.0026 rad/s at 200 Hz.
"""
import math

AXES = {'x': 0, 'y': 1, 'z': 2}


def speed_from_erpm(erpm, gain, offset=0.0, deadband=0.05, sign=1.0):
    """Same conversion and deadband as vesc_to_odom: v = (sign * erpm - offset) / gain.

    sign=+1 matches car3's vesc_to_odom since 12-05 (forward = positive ERPM); the upstream
    vesc_to_odom negates the ERPM (sign=-1), which is what our pre-12-05 bags were recorded with.
    """
    v = (sign * erpm - offset) / gain
    return 0.0 if abs(v) < deadband else v


def yaw_rate(gyro_xyz, axis='y', sign=-1.0, bias=(0.0, 0.0, 0.0)):
    i = AXES[axis]
    return sign * (gyro_xyz[i] - bias[i])


class BiasCalibrator:
    """Average the gyro while the car is still. Restarts if it sees motion."""

    def __init__(self, duration=2.0, max_rate=0.15, max_std=0.03, max_bias=0.03, min_samples=20):
        # car3 still: per-axis std <= 0.02 rad/s, |bias| <= 0.005 rad/s, spikes to ~0.05
        self.duration, self.max_rate, self.max_std = duration, max_rate, max_std
        self.max_bias = max_bias
        # min_samples guards against a startup burst of frames with stale camera timestamps
        self.min_samples = min_samples
        self.reset()

    def reset(self):
        self.t0 = None
        self.n = 0
        self.s = [0.0, 0.0, 0.0]
        self.s2 = [0.0, 0.0, 0.0]
        self.restarts = getattr(self, 'restarts', -1) + 1

    def add(self, t, gyro_xyz, moving=False):
        """Feed one sample. Returns the bias (x, y, z) once done, else None."""
        if moving or max(abs(g) for g in gyro_xyz) > self.max_rate:
            self.reset()
            return None
        if self.t0 is None:
            self.t0 = t
        self.n += 1
        for i in range(3):
            self.s[i] += gyro_xyz[i]
            self.s2[i] += gyro_xyz[i] ** 2
        if t - self.t0 < self.duration or self.n < self.min_samples:
            return None
        mean = [s / self.n for s in self.s]
        std = [math.sqrt(max(s2 / self.n - m * m, 0.0)) for s2, m in zip(self.s2, mean)]
        if max(std) > self.max_std or max(abs(m) for m in mean) > self.max_bias:
            self.reset()
            return None
        return tuple(mean)


class OdomIntegrator:
    """Planar pose from gyro yaw rate (integrated at gyro rate) and held wheel speed."""

    def __init__(self, speed_timeout=0.2, max_dt=0.05):
        self.x = self.y = self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self.t = None
        self.v_t = None
        self.speed_timeout, self.max_dt = speed_timeout, max_dt

    def set_speed(self, t, v):
        self.v, self.v_t = v, t

    def add_gyro(self, t, w):
        """Advance the pose to time t using yaw rate w (rad/s) and the latest wheel speed."""
        if self.t is None:
            self.t, self.w = t, w
            return
        dt = t - self.t
        self.t, self.w = t, w
        if dt <= 0.0:
            return
        dt = min(dt, self.max_dt)      # a dropped burst of samples must not jump the pose
        v = self.v if (self.v_t is not None and t - self.v_t <= self.speed_timeout) else 0.0
        mid = self.yaw + 0.5 * w * dt
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))

    @property
    def speed(self):
        return self.v
