"""Latched safety stop shared by pure_pursuit and raceline_tracker (pure Python, no ROS).

Once tripped, the controller commands speed 0 until the deadman (RB) is released and pressed
again; the reason is logged once. Checks, evaluated every control tick while driving:

  speed_mismatch  the car's speed from localization (map-frame pose over a 0.4 s window) and the
                  motor's speed from the VESC disagree by more than max(0.5 m/s, 50 %) for 0.5 s
                  (12-05 crash: motor ~0 m/s while the car was really moving, then the reverse
                  pattern while the wheels spin). Ignored during the startup kick, when the wheels
                  may spin up before the car moves.
  command_mismatch  while cruising (startup profile finished), the motor is more than
                  0.3 m/s + 30 % away from the commanded speed for 0.75 s. (A stalled motor is
                  handled first by the startup profile's restart logic; this catches a runaway.)
  loc_jump        the localization correction (map -> odom) moves more than 0.25 m or 0.25 rad
                  between two ticks: the pose the controller was using was wrong.
  loc_stale       no localization update for loc_timeout (0.5 s) while the motor turns.
  loc_poor        localization quality is bad for 0.3 s: scan localizer mean point-to-wall
                  distance above 0.06 m, or AMCL position std above 0.25 m / yaw std above 0.25 rad.
"""
import math
from collections import deque


class SafetyMonitor:
    def __init__(self, loc_timeout=0.5, max_jump=0.25, max_jump_yaw=0.25, max_fit=0.06,
                 max_std=0.25, max_yaw_std=0.25, logger=None):
        self.loc_timeout, self.max_jump, self.max_jump_yaw = loc_timeout, max_jump, max_jump_yaw
        self.max_fit, self.max_std, self.max_yaw_std = max_fit, max_std, max_yaw_std
        self.log = logger or (lambda m: None)
        self.last_loc = None          # time of the last localization update
        self.loc_bad_since = None
        self.loc_bad = False
        self.map_odom = None
        self.poses = deque()          # (t, x, y) map-frame poses
        self.mismatch_since = None
        self.cmd_mismatch_since = None
        self.tripped = None

    # ------------------------------------------------------------------ inputs
    def on_loc_quality(self, now, fit=None, std_xy=None, std_yaw=None):
        """A localization update: scan localizer fit [m] or AMCL standard deviations."""
        self.last_loc = now
        bad = (fit is not None and fit > self.max_fit) or \
              (std_xy is not None and std_xy > self.max_std) or \
              (std_yaw is not None and std_yaw > self.max_yaw_std)
        if bad and self.loc_bad_since is None:
            self.loc_bad_since = now
        if not bad:
            self.loc_bad_since = None
        self.loc_bad = bad
        self.loc_desc = (f'fit {fit:.3f} m' if fit is not None else
                         f'std {std_xy or 0:.2f} m / {std_yaw or 0:.2f} rad')

    def reset(self):
        """Deadman released: clear the latch and the history."""
        if self.tripped:
            self.log('Safety stop cleared (RB released); hold RB to drive again')
        self.tripped = None
        self.poses.clear()
        self.mismatch_since = self.cmd_mismatch_since = None
        self.map_odom = None

    def trip(self, reason):
        if not self.tripped:
            self.tripped = reason
            self.log(f'SAFETY STOP: {reason}. Release RB, check the car and localization, then hold RB again')

    # ------------------------------------------------------------------- check
    def check(self, now, pose, map_odom, motor_speed, cmd_speed, profile_state, driving):
        """Returns True if the car may move. pose/map_odom are (x, y, yaw) or None."""
        if self.tripped:
            return False
        if map_odom is not None:
            if self.map_odom is not None:
                d = math.hypot(map_odom[0] - self.map_odom[0], map_odom[1] - self.map_odom[1])
                dyaw = abs((map_odom[2] - self.map_odom[2] + math.pi) % (2 * math.pi) - math.pi)
                if driving and (d > self.max_jump or dyaw > self.max_jump_yaw):
                    self.trip(f'localization jumped {d:.2f} m / {dyaw:.2f} rad')
            self.map_odom = map_odom
        if not driving:
            self.poses.clear()
            self.mismatch_since = self.cmd_mismatch_since = None
            return not self.tripped
        if motor_speed > 0.2 and (self.last_loc is None or now - self.last_loc > self.loc_timeout):
            age = 'never' if self.last_loc is None else f'{now - self.last_loc:.2f} s ago'
            self.trip(f'localization not updating (last update {age}) while moving')
        if self.loc_bad_since is not None and now - self.loc_bad_since >= 0.3:
            self.trip(f'localization quality poor ({self.loc_desc})')
        if pose is not None:
            self.poses.append((now, pose[0], pose[1]))
            while len(self.poses) > 2 and now - self.poses[0][0] > 0.4:
                self.poses.popleft()
            t0, x0, y0 = self.poses[0]
            if now - t0 >= 0.3:
                loc_speed = math.hypot(pose[0] - x0, pose[1] - y0) / (now - t0)
                lim = max(0.5, 0.5 * max(loc_speed, motor_speed))
                if profile_state != 'boost' and abs(loc_speed - motor_speed) > lim:
                    if self.mismatch_since is None:
                        self.mismatch_since = now
                    elif now - self.mismatch_since >= 0.5:
                        self.trip(f'localization says {loc_speed:.2f} m/s but the motor says '
                                  f'{motor_speed:.2f} m/s')
                else:
                    self.mismatch_since = None
        if profile_state == 'cruise' and cmd_speed > 0.0 and \
                abs(motor_speed - cmd_speed) > 0.3 + 0.3 * cmd_speed and motor_speed > cmd_speed:
            if self.cmd_mismatch_since is None:
                self.cmd_mismatch_since = now
            elif now - self.cmd_mismatch_since >= 0.75:
                self.trip(f'motor at {motor_speed:.2f} m/s while commanding {cmd_speed:.2f} m/s')
        else:
            self.cmd_mismatch_since = None
        return not self.tripped
