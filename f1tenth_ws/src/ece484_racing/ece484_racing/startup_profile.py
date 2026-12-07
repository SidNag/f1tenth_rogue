"""Motor-aware speed commands, copied from rogue_mapping_car/mapping_controller.py.

The car's sensorless motor stutters when asked for ~1 m/s from rest (the 12-05 tracker crash:
3 s of near-zero wheel speed, then a lurch that AMCL could not follow). The mapping controller
never stuttered because it shapes the speed command like this, so pure_pursuit and
raceline_tracker use the same logic:

  startup   on a launch from rest (previous command 0, motor below 0.2 m/s), command boost_speed (2.0 m/s)
            for boost_duration (0.8 s), ending early after 0.5 s once the motor has been above
            0.2 m/s for 0.1 s; then decay exponentially to the target speed:
            v = target + (boost_speed - target) * exp(-t / decay_tau), finished within 0.01 m/s.
  restart   while cruising (no profile, commanding >= 90 % of target) with the motor below
            0.15 m/s for 0.35 s, apply the same startup profile again. 2 s cooldown (speed 0 while
            waiting), at most 2 attempts; then hold 0 until the deadman is pressed again. Motor at
            >= 0.3 m/s for 0.8 s resets the attempt budget.
  safety    no motor telemetry (/sensors/core) for motor_timeout, or a VESC fault: speed 0.

Pure Python (no ROS) so it can be unit tested. Times are seconds from any monotonic clock.
"""
import math


class StartupProfile:
    def __init__(self, boost_speed=2.0, boost_duration=0.8, decay_tau=0.6, erpm_gain=4614.0,
                 motor_timeout=0.5, logger=None):
        if not (math.isfinite(decay_tau) and 0.1 <= decay_tau <= 2.0):
            raise ValueError('startup_decay_tau must be within 0.1 to 2.0 seconds')
        if not (math.isfinite(boost_speed) and 0.0 <= boost_speed <= 2.0):
            raise ValueError('startup_boost_speed must be within 0 to 2.0 m/s')
        if not (math.isfinite(boost_duration) and 0.0 <= boost_duration <= 1.0):
            raise ValueError('startup_boost_duration must be within 0 to 1.0 seconds')
        self.boost_speed, self.boost_duration, self.decay_tau = boost_speed, boost_duration, decay_tau
        self.erpm_gain, self.motor_timeout = erpm_gain, motor_timeout
        self.log = logger or (lambda msg: None)
        self.motor_speed = 0.0
        self.motor_fault = False
        self.last_motor_time = None
        self.healthy_since = None
        self.reset(reset_budget=True)

    # ---------------------------------------------------------------- inputs
    def on_motor(self, erpm, fault, now):
        """VescStateStamped: state.speed (ERPM), state.fault_code."""
        self.last_motor_time = now
        self.motor_fault = bool(fault)
        self.motor_speed = abs(float(erpm)) / self.erpm_gain
        if self.motor_fault:
            self.stall_since = None
        elif self.motor_speed >= 0.3:
            if self.healthy_since is None:
                self.healthy_since = now
            elif now - self.healthy_since >= 0.8:
                self.attempts = 0
        else:
            self.healthy_since = None

    def on_engage(self):
        """Deadman freshly pressed."""
        self.reset(reset_budget=True)
        self.boost_pending = self.motor_speed < 0.2

    def cancel(self):
        """Any zero-speed command: cancel the startup profile (restart budget is kept)."""
        self.boost_pending = False
        self.boost_started = None
        self.moving_since = None
        self.decay_started = None
        self.last_cmd = 0.0

    def reset(self, reset_budget=False):
        """Deadman released: also clear stall/restart state (and the budget if asked)."""
        self.cancel()
        self.stall_since = None
        self.restart_pending = False
        if reset_budget:
            self.attempts = 0
            self.next_allowed = 0.0
            self.locked_out = False

    def motor_ok(self, now):
        return (self.last_motor_time is not None and now - self.last_motor_time <= self.motor_timeout
                and not self.motor_fault)

    # --------------------------------------------------------------- command
    def command(self, target, now):
        """Speed to publish when the controller wants `target` (> 0) and driving is allowed."""
        if target <= 0.0 or not self.motor_ok(now) or self.locked_out:
            self.cancel()
            return 0.0
        if not self.restart_pending and self.last_cmd <= 0.0 and self.motor_speed < 0.2 \
                and self.decay_started is None:
            self.boost_pending = True            # every launch from rest gets the startup kick
        profile_active = self.boost_pending or self.decay_started is not None
        if not self.restart_pending and not profile_active \
                and self.last_cmd >= 0.9 * target and self.motor_speed < 0.15:
            if self.stall_since is None:
                self.stall_since = now
            elif now - self.stall_since >= 0.35:
                self.restart_pending = True
        else:
            self.stall_since = None
        if self.restart_pending:
            if self.motor_speed >= 0.25 or profile_active:
                self.restart_pending = False
            elif now < self.next_allowed:
                self.last_cmd = 0.0
                return 0.0                       # cooldown: hold zero, no repeated surging
            elif self.attempts >= 2:
                self.log('Automatic restart limit reached; release RB and inspect motor/track')
                self.locked_out = True             # hold 0 until the deadman is pressed again
                self.cancel()
                return 0.0
            else:
                self.attempts += 1
                self.next_allowed = now + 2.0
                self.restart_pending, self.stall_since = False, None
                self.boost_pending, self.boost_started = True, None
                self.decay_started, self.moving_since = None, None
                self.log(f'Motor stalled: applying the startup profile again (attempt {self.attempts}/2)')
        self.last_cmd = self._profile(target, now)
        return self.last_cmd

    def _profile(self, target, now):
        boost = max(self.boost_speed, target)
        if self.boost_pending:
            if self.boost_started is None:
                self.boost_started = now
            elapsed = now - self.boost_started
            if self.motor_speed >= 0.2:
                if self.moving_since is None:
                    self.moving_since = now
            else:
                self.moving_since = None
            moving = self.moving_since is not None and now - self.moving_since >= 0.1
            if elapsed >= self.boost_duration or (elapsed >= 0.5 and moving):
                self.boost_pending = False
                self.decay_started = now   # start the decay at the boost speed: no step down
            else:
                return boost
        if self.decay_started is not None:
            excess = (boost - target) * math.exp(-(now - self.decay_started) / self.decay_tau)
            if excess <= 0.01:
                self.decay_started = None
                return target
            return target + excess
        return target

    def state(self):
        if self.boost_pending:
            return 'boost'
        if self.decay_started is not None:
            return 'decay'
        return 'cruise'
