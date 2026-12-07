"""Steering model shared by pure_pursuit, raceline_tracker, rogue_mapping_car and the planner.

The car's steering linkage is not symmetric: the same servo travel turns the wheels less to
the right than to the left, and the VESC driver clips the servo to [servo_min, servo_max]
(car/config/vesc_car.yaml). car/config/steering.yaml (written by steer_calibrate) holds the
measured values:

  max_left_steer / max_right_steer   actual wheel angle [rad] the car reaches at full lock
  left_scale / right_scale           commanded angle / actual angle on each side, i.e. what to
                                     send in AckermannDrive.steering_angle to get the wheel angle
                                     the controller wants (1.0 = the VESC model is right)

Controllers plan in actual wheel angles, clamp to [-max_right_steer, max_left_steer], and
send command(angle). Pure Python, no ROS.
"""
import os
from pathlib import Path

import yaml

DEFAULTS = {'max_left_steer': 0.34, 'max_right_steer': 0.23, 'left_scale': 1.0, 'right_scale': 1.0}


def calibration_path():
    car = Path(os.environ.get('F1TENTH_CAR_DIR', Path.home() / 'f1tenth_rogue' / 'f1tenth_ws' / 'car'))
    return car / 'config' / 'steering.yaml'


def load(path=None):
    """The calibration as a dict (DEFAULTS for any missing key or a missing file)."""
    out = dict(DEFAULTS)
    p = Path(path) if path else calibration_path()
    if p.is_file():
        data = yaml.safe_load(p.read_text()) or {}
        for k in DEFAULTS:
            if k in data:
                out[k] = float(data[k])
    return out


class Steering:
    def __init__(self, max_left_steer=0.34, max_right_steer=0.23, left_scale=1.0, right_scale=1.0):
        for name, v in (('max_left_steer', max_left_steer), ('max_right_steer', max_right_steer)):
            if not 0.0 < v <= 0.6:
                raise ValueError(f'{name} must be in (0, 0.6] rad, got {v}')
        for name, v in (('left_scale', left_scale), ('right_scale', right_scale)):
            if not 0.5 <= v <= 3.0:
                raise ValueError(f'{name} must be in [0.5, 3.0], got {v}')
        self.max_left, self.max_right = max_left_steer, max_right_steer
        self.left_scale, self.right_scale = left_scale, right_scale

    def clamp(self, angle):
        """Clamp a desired actual wheel angle to what the car can reach."""
        return max(-self.max_right, min(self.max_left, angle))

    def command(self, angle):
        """AckermannDrive.steering_angle that produces this actual wheel angle (clamped first)."""
        a = self.clamp(angle)
        return a * (self.left_scale if a >= 0.0 else self.right_scale)

    def actual(self, command):
        """Inverse of command(): the wheel angle a commanded steering_angle produces."""
        return command / (self.left_scale if command >= 0.0 else self.right_scale)
