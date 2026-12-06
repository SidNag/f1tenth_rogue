import time
import math
from unittest.mock import patch
import tempfile
from pathlib import Path
import unittest
import numpy as np
import rclpy
from sensor_msgs.msg import Joy, LaserScan
from vesc_msgs.msg import VescStateStamped
from rogue_mapping_car.mapping_controller import MappingController


class MappingBehavior(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.n = MappingController()
        self.n.destroy_timer(next(self.n.timers))
        self.n.wall_follow_side = 'none'
        self.tempdir = tempfile.TemporaryDirectory()
        self.n.blocked_scan_path = Path(self.tempdir.name) / 'blocked.npz'

    def tearDown(self):
        self.n.destroy_node()
        self.tempdir.cleanup()

    def joy(self, rb=0, lb=0):
        msg = Joy(); msg.buttons = [0] * 11
        msg.buttons[5] = rb; msg.buttons[4] = lb
        self.n.joy_callback(msg)

    def arm(self):
        self.joy(0); self.joy(1)

    def test_timeout_enters_decay_without_speed_jump(self):
        self.arm()
        self.assertEqual(self.n.moving_speed(10), 2.0)
        self.assertEqual(self.n.moving_speed(10.1), 2.0)
        self.assertEqual(self.n.moving_speed(10.81), 2.0)
        self.assertAlmostEqual(self.n.moving_speed(11.41), .5 + 1.5 * math.exp(-1))
        self.assertEqual(self.n.moving_speed(14), .5)
        self.joy(1)
        self.assertEqual(self.n.moving_speed(15), .5)
        self.arm()
        self.assertEqual(self.n.moving_speed(16), 2.0)

    def test_movement_feedback_starts_decay_after_minimum_hold(self):
        self.arm(); self.assertEqual(self.n.moving_speed(10), 2.0)
        msg = VescStateStamped(); msg.state.speed = 4614 * .3
        self.n.motor_callback(msg)
        self.assertEqual(self.n.moving_speed(10.1), 2.0)
        self.assertEqual(self.n.moving_speed(10.26), 2.0)
        self.assertIsNone(self.n.startup_decay_started)
        self.assertEqual(self.n.moving_speed(10.51), 2.0)
        self.assertIsNotNone(self.n.startup_decay_started)
        msg.state.speed = 0.; self.n.motor_callback(msg)
        self.assertGreater(self.n.moving_speed(11), .5)
        self.assertLess(self.n.moving_speed(11.01), 2.0)
        self.assertEqual(self.n.moving_speed(15), .5)

    def test_twitch_does_not_start_decay_early(self):
        self.arm(); self.n.moving_speed(10)
        self.n.motor_speed_mps = .06
        self.assertEqual(self.n.moving_speed(10.05), 2.0)
        self.n.motor_speed_mps = .3
        self.assertEqual(self.n.moving_speed(10.1), 2.0)
        self.n.motor_speed_mps = 0.
        self.assertEqual(self.n.moving_speed(10.16), 2.0)
        self.assertIsNone(self.n.startup_decay_started)
        self.assertEqual(self.n.moving_speed(10.81), 2.0)
        self.assertIsNotNone(self.n.startup_decay_started)

    def test_decay_is_monotonic_bounded_and_reaches_cruise(self):
        self.arm()
        values = [self.n.moving_speed(t) for t in [10, 10.81, 11, 11.3, 12, 13, 14]]
        self.assertTrue(all(.5 <= v <= 2.0 for v in values))
        self.assertTrue(all(a >= b for a, b in zip(values, values[1:])))
        self.assertEqual(values[-1], .5)

    def test_decay_is_cancelled_immediately_by_release_or_stop(self):
        self.arm(); self.n.moving_speed(10); self.n.moving_speed(10.81)
        self.joy(0)
        self.assertIsNone(self.n.startup_decay_started)
        self.assertEqual(self.n.moving_speed(11), .5)
        self.arm(); self.n.moving_speed(12); self.n.moving_speed(12.81)
        self.n.drive(0, 0)
        self.assertIsNone(self.n.startup_decay_started)
        self.assertFalse(self.n.startup_boost_pending)

    def test_release_lb_and_stop_cancel_boost(self):
        self.arm(); self.n.moving_speed(10); self.joy(0)
        self.assertFalse(self.n.startup_boost_pending)
        self.arm(); self.n.moving_speed(11); self.joy(1, 1)
        self.assertFalse(self.n.startup_boost_pending)
        self.arm(); self.n.moving_speed(12); self.n.drive(0, 0)
        self.assertFalse(self.n.startup_boost_pending)

    def test_startup_held_rb_does_not_arm(self):
        self.joy(1)
        self.assertFalse(self.n.deadman_held)
        self.assertFalse(self.n.startup_boost_pending)

    def corridor(self, slope=0, left=.6, right=.6):
        x = np.linspace(-.05, 3, 100)
        return np.vstack((np.column_stack((x, slope*x + left)),
                          np.column_stack((x, slope*x - right))))

    def best(self, points):
        self.n.update_wall_guidance(points)
        candidates = [(self.n.evaluate_path(a, points), a)
                      for a in self.n.steering_candidates()]
        valid = [(r[0], a) for r, a in candidates if r is not None]
        self.assertTrue(valid)
        return max(valid)[1]

    def test_corridor_tracks_alternating_bends_without_fixed_side(self):
        self.n.wall_follow_side = 'corridor'
        self.assertGreater(self.best(self.corridor(slope=.25)), 0)
        self.assertEqual(self.n.corridor_source, 'both')
        self.assertAlmostEqual(self.best(self.corridor()), 0)
        self.assertLess(self.best(self.corridor(slope=-.25)), 0)
        self.assertEqual(self.n.corridor_source, 'both')

    def test_corridor_recenters_from_either_side(self):
        self.n.wall_follow_side = 'corridor'
        self.assertGreater(self.best(self.corridor(left=.8, right=.4)), 0)
        self.assertLess(self.best(self.corridor(left=.4, right=.8)), 0)

    def test_corridor_handles_openings_on_either_side(self):
        self.n.wall_follow_side = 'corridor'
        self.assertAlmostEqual(self.best(self.corridor()), 0)
        reference = self.n.wall_reference_distance
        self.assertAlmostEqual(self.best(self.corridor(right=1.1)), 0)
        self.assertEqual(self.n.corridor_source, 'left')
        self.assertAlmostEqual(self.n.wall_reference_distance, reference)
        self.assertAlmostEqual(self.best(self.corridor(left=1.1)), 0)
        self.assertEqual(self.n.corridor_source, 'right')

    def test_corridor_switches_between_visible_single_boundaries(self):
        self.n.wall_follow_side = 'corridor'
        self.best(self.corridor())
        x = np.linspace(-.05, 3, 100)
        self.assertAlmostEqual(self.best(np.column_stack((x, np.full(100, .6)))), 0)
        self.assertEqual(self.n.corridor_source, 'left')
        self.assertAlmostEqual(self.best(np.column_stack((x, np.full(100, -.6)))), 0)
        self.assertEqual(self.n.corridor_source, 'right')

    def test_corridor_stops_if_no_boundary_is_observable(self):
        self.n.wall_follow_side = 'corridor'
        self.arm(); self.n.scan = LaserScan()
        self.n.scan.header.stamp = self.n.get_clock().now().to_msg()
        self.n.last_scan_time = time.monotonic()
        self.n.scan_to_points = lambda scan: np.column_stack((np.full(100, 3.), np.linspace(-1, 1, 100)))
        self.n.control_loop()
        self.assertIsNone(self.n.wall_guidance)
        self.assertFalse(self.n.startup_boost_pending)

    def _fresh_recovery_inputs(self, now):
        self.n.shadow_mode = False  # Constructed in shadow mode: no /drive publisher.
        self.n.deadman_held = True
        self.n.last_joy_time = now
        self.n.last_motor_time = now
        self.n.motor_fault = False

    def test_planning_pause_preserves_unstarted_profile_but_rearms_used_profile(self):
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            clock.return_value = 100.; self._fresh_recovery_inputs(100.)
            self.n.startup_boost_pending = True
            self.n.note_planning_pause()
            self.assertTrue(self.n.startup_boost_pending)
            self.n.startup_boost_started = 99.8
            self.n.note_planning_pause()
            self.assertFalse(self.n.startup_boost_pending)
            self.assertIsNone(self.n.startup_decay_started)
            self.assertTrue(self.n.restart_pending)
            self.assertFalse(self.n.prepare_motion(100.))
            clock.return_value = 100.26; self._fresh_recovery_inputs(100.26)
            self.assertTrue(self.n.prepare_motion(100.26))
            self.assertEqual(self.n.moving_speed(100.26), 2.)

    def _run_steering_jitter_recovery(self, targets):
        points=self.corridor(left=1.,right=1.)
        self.n.scan=LaserScan();self.n.scan_to_points=lambda scan:points
        original=self.n.evaluate_path; target=[targets[0]]
        def rank(steer,points,margin=None,delayed=None):
            result=original(steer,points,margin=margin)
            return None if result is None else (result[0]-1000*abs(steer-target[0]),result[1])
        self.n.evaluate_path=rank
        first_motion=None
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            clock.return_value=100.;self._fresh_recovery_inputs(100.)
            self.n.cancel_startup_boost();self.n.restart_pending=True
            self.n.last_steer=targets[0];self.n.steering_settle_until=100.2
            for i in range(20):
                now=100+i*.05;clock.return_value=now;self._fresh_recovery_inputs(now)
                target[0]=targets[i%len(targets)]
                self.n.last_scan_time=now
                self.n.scan.header.stamp=self.n.get_clock().now().to_msg()
                self.n.control_loop()
                if self.n.last_command_speed>0:
                    self.assertIsNotNone(original(self.n.last_steer,points,margin=self.n.active_safety_margin))
                    first_motion=i*.05;break
        return first_motion

    def test_adjacent_steering_bin_jitter_does_not_block_restart(self):
        delay=self._run_steering_jitter_recovery([.170,.204])
        self.assertIsNotNone(delay)
        self.assertLessEqual(delay,.6)
        self.assertEqual(self.n.restart_attempts,1)

    def test_large_steering_changes_still_hold_restart(self):
        self.assertIsNone(self._run_steering_jitter_recovery([.034,.238]))
        self.assertEqual(self.n.last_command_speed,0.)

    def test_restart_requires_continuously_clear_interval(self):
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            clock.return_value = 100.; self._fresh_recovery_inputs(100.)
            self.n.cancel_startup_boost(); self.n.note_planning_pause()
            self.assertFalse(self.n.prepare_motion(100.))
            clock.return_value = 100.2; self._fresh_recovery_inputs(100.2)
            self.n.note_planning_pause()  # Another blocked frame resets the interval.
            self.assertFalse(self.n.prepare_motion(100.2))
            clock.return_value = 100.46; self._fresh_recovery_inputs(100.46)
            self.assertTrue(self.n.prepare_motion(100.46))
            self.assertEqual(self.n.moving_speed(100.46), 2.)
            self.assertEqual(self.n.restart_attempts, 1)

    def test_blocked_scan_never_triggers_automatic_boost(self):
        wall = np.column_stack((np.full(100, .5), np.linspace(-1, 1, 100)))
        self.n.scan = LaserScan(); self.n.scan_to_points = lambda scan: wall
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            for now in [100., 100.3, 101.]:
                clock.return_value = now; self._fresh_recovery_inputs(now)
                self.n.scan.header.stamp = self.n.get_clock().now().to_msg()
                self.n.last_scan_time = now; self.n.control_loop()
                self.assertEqual(self.n.last_command_speed, 0.)
                self.assertFalse(self.n.startup_boost_pending)
                self.assertEqual(self.n.restart_attempts, 0)
                self.assertIsNone(self.n.restart_clear_since)

    def test_restart_cooldown_and_failed_attempt_budget(self):
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            clock.return_value = 100.; self._fresh_recovery_inputs(100.)
            self.n.restart_pending = True; self.n.restart_clear_since = 99.7
            self.n.restart_attempts = 1; self.n.restart_next_allowed = 101.
            self.assertFalse(self.n.prepare_motion(100.))
            clock.return_value = 101.; self._fresh_recovery_inputs(101.)
            self.assertTrue(self.n.prepare_motion(101.))
            self.assertEqual(self.n.restart_attempts, 2)
            self.n.cancel_startup_boost(); self.n.restart_pending = True
            self.n.restart_clear_since = 101.1
            clock.return_value = 103.5; self._fresh_recovery_inputs(103.5)
            self.assertFalse(self.n.prepare_motion(103.5))
            self.assertFalse(self.n.startup_boost_pending)

    def test_sustained_motor_rotation_resets_failed_attempt_budget(self):
        msg = VescStateStamped(); msg.state.speed = 4614 * .4
        self.n.restart_attempts = 2
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            clock.return_value = 100.; self.n.motor_callback(msg)
            self.assertEqual(self.n.restart_attempts, 2)
            clock.return_value = 100.81; self.n.motor_callback(msg)
            self.assertEqual(self.n.restart_attempts, 0)

    def test_motor_stall_requests_one_bounded_recovery(self):
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            clock.return_value = 100.; self._fresh_recovery_inputs(100.)
            self.n.cancel_startup_boost(); self.n.last_command_speed = .5
            self.assertTrue(self.n.prepare_motion(100.))
            clock.return_value = 100.36; self._fresh_recovery_inputs(100.36)
            self.assertFalse(self.n.prepare_motion(100.36))
            clock.return_value = 100.62; self._fresh_recovery_inputs(100.62)
            self.assertTrue(self.n.prepare_motion(100.62))
            self.assertEqual(self.n.restart_attempts, 1)
            self.assertEqual(self.n.moving_speed(100.62), 2.)

    def test_moving_restart_does_not_apply_unnecessary_boost(self):
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            clock.return_value = 100.; self._fresh_recovery_inputs(100.)
            self.n.cancel_startup_boost(); self.n.restart_pending = True
            self.n.motor_speed_mps = .4
            self.assertTrue(self.n.prepare_motion(100.))
            self.assertEqual(self.n.moving_speed(100.), .5)
            self.assertEqual(self.n.restart_attempts, 0)

    def test_restart_cancelled_by_release_stale_feedback_or_fault(self):
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            clock.return_value = 100.; self._fresh_recovery_inputs(100.)
            self.n.restart_pending = True; self.joy(0)
            self.assertFalse(self.n.restart_pending)
            self._fresh_recovery_inputs(100.); self.n.restart_pending = True
            self.n.last_motor_time = 99.
            self.assertFalse(self.n.prepare_motion(100.))
            self.assertFalse(self.n.restart_pending)
            self._fresh_recovery_inputs(100.); self.n.restart_pending = True
            msg = VescStateStamped(); msg.state.fault_code = 1
            self.n.motor_callback(msg)
            self.assertFalse(self.n.restart_pending)
            self.assertFalse(self.n.prepare_motion(100.))

    def test_guidance_follows_left_and_right_wall_tangents(self):
        self.n.wall_follow_side = 'left'
        self.assertGreater(self.best(self.corridor(slope=.25)), 0)
        self.n.wall_follow_side = 'right'
        self.n.wall_reference_distance = None
        self.assertLess(self.best(self.corridor(slope=-.25)), 0)

    def test_outer_opening_preserves_inner_reference(self):
        self.n.wall_follow_side = 'left'
        self.assertAlmostEqual(self.best(self.corridor()), 0)
        reference = self.n.wall_reference_distance
        self.assertAlmostEqual(reference, .6, places=2)
        self.assertAlmostEqual(self.best(self.corridor(right=1.1)), 0)
        self.assertAlmostEqual(self.n.wall_reference_distance, reference)

    def test_startup_aligns_selected_turn_before_boost_even_if_partial_turn_is_clear(self):
        self.arm()
        points = self.corridor(slope=.25)
        self.n.scan = LaserScan(); self.n.scan_to_points = lambda scan: points
        commands=[]; original=self.n.drive
        def capture(speed,steer,**kwargs):
            commands.append((speed,steer)); original(speed,steer,**kwargs)
        self.n.drive=capture
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            for i in range(12):
                now=100+i*.05;clock.return_value=now
                self.n.last_scan_time=now
                self.n.scan.header.stamp=self.n.get_clock().now().to_msg()
                self.n.control_loop()
        self.assertEqual(commands[0][0],0.)
        moving=[(v,a) for v,a in commands if v>0]
        self.assertTrue(moving)
        self.assertGreater(moving[0][1],0.)
        self.assertTrue(all(v==0 for v,a in commands[:4]))
        self.assertEqual(moving[0][0],2.)

    def test_straight_start_can_boost_without_turn_alignment(self):
        self.arm()
        self.n.scan=LaserScan();self.n.scan.header.stamp=self.n.get_clock().now().to_msg()
        self.n.last_scan_time=time.monotonic()
        self.n.scan_to_points=lambda scan:self.corridor()
        self.n.control_loop()
        self.assertEqual(self.n.last_command_speed,2.)
        self.assertAlmostEqual(self.n.last_steer,0.)

    def test_narrow_corner_presteers_before_forward_motion(self):
        points = np.load(Path(__file__).parent / 'data/narrow_corner_points.npz')['points']
        self._assert_narrow_recovery(points)

    def test_forward_narrow_position_recovers_with_left_range(self):
        points = np.load(Path(__file__).parent / 'data/narrow_corner_forward_points.npz')['points']
        self.assertTrue(all(self.n.evaluate_path(a, points) is None
                            for a in np.linspace(-.23, .23, 21)))
        self._assert_narrow_recovery(points)

    def test_steering_candidates_include_zero_and_obey_bounds(self):
        a = self.n.steering_candidates()
        self.assertEqual(len(a), 21)
        self.assertIn(0., a)
        self.assertAlmostEqual(min(a), -.23)
        self.assertAlmostEqual(max(a), .34)

    def _assert_narrow_recovery(self, points):
        self.arm()
        self.n.scan = LaserScan()
        self.n.scan.header.stamp = self.n.get_clock().now().to_msg()
        self.n.scan_to_points = lambda scan: points
        commands = []; original = self.n.drive
        def capture(speed, steer, **kwargs):
            commands.append((speed, steer))
            original(speed, steer, **kwargs)
        self.n.drive = capture
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            for i in range(12):
                now = 100 + .05 * i
                clock.return_value = now
                self.n.last_scan_time = now
                self.n.control_loop()
        self.assertEqual(commands[0][0], 0)
        self.assertAlmostEqual(commands[0][1], .08)
        moving = [(v, a) for v, a in commands if v > 0]
        self.assertTrue(moving)
        self.assertAlmostEqual(moving[0][0], 2.0)
        for v, a in moving:
            self.assertIsNotNone(self.n.evaluate_path(a, points, margin=self.n.active_safety_margin))
        self.assertTrue(all(v == 0 for v, a in commands[:4]))
        self.assertTrue(all(abs(b[1] - a[1]) <= .080001
                            for a, b in zip(commands, commands[1:])))

    def test_saved_stop_uses_narrow_clearance_fallback(self):
        points = np.load(Path(__file__).parent / 'data/latest_track_stop_points.npz')['points']
        self.assertTrue(all(self.n.evaluate_path(a, points) is None
                            for a in self.n.steering_candidates()))
        self._assert_narrow_recovery(points)
        self.assertAlmostEqual(self.n.active_safety_margin, .03)

    def test_clear_corridor_keeps_preferred_margin(self):
        self.n.scan = LaserScan()
        self.n.scan.header.stamp = self.n.get_clock().now().to_msg()
        self.n.last_scan_time = time.monotonic()
        self.n.scan_to_points = lambda scan: self.corridor()
        self.n.control_loop()
        self.assertAlmostEqual(self.n.active_safety_margin, .05)

    def test_minimum_margin_still_blocks_too_tight_corridor(self):
        self.arm()
        self.n.scan = LaserScan()
        self.n.scan.header.stamp = self.n.get_clock().now().to_msg()
        self.n.last_scan_time = time.monotonic()
        self.n.scan_to_points = lambda scan: self.corridor(left=.17, right=.17)
        self.n.control_loop()
        self.assertFalse(self.n.startup_boost_pending)
        self.assertAlmostEqual(self.n.active_safety_margin, .03)

    def test_recorded_turn_stop_uses_configured_left_range(self):
        points=np.load(Path(__file__).parent / 'data/recorded_turn_range_points.npz')['points']
        old=np.r_[np.linspace(-.23,0,11)[:-1],np.linspace(0,.28,11)]
        self.assertTrue(all(self.n.evaluate_path(a,points,margin=.03) is None for a in old))
        self._assert_narrow_recovery(points)

    def test_recorded_no_arc_pose_uses_delayed_turn(self):
        # No constant-steering arc is clear here (formerly 'infeasible, remains stopped'), but
        # holding the current steering for 0.3 m and then turning left is (footprint + margin checked).
        points=np.load(Path(__file__).parent / 'data/recorded_infeasible_stop_points.npz')['points']
        for c in self.n.steering_candidates():
            self.assertIsNone(self.n.evaluate_path(c, points, margin=self.n.narrow_safety_margin))
        self.arm();self.n.scan=LaserScan()
        self.n.scan.header.stamp=self.n.get_clock().now().to_msg()
        self.n.last_scan_time=time.monotonic()
        self.n.scan_to_points=lambda scan:points
        self.n.control_loop()
        self.assertIsNotNone(self.n.delayed_turn)
        self.assertGreater(self.n.delayed_turn[1], 0.0)
        self.assertIsNotNone(self.n.evaluate_path(self.n.last_steer, points, margin=self.n.active_safety_margin,
                                                  delayed=self.n.delayed_turn))

    def test_wall_ahead_remains_stopped(self):
        # A wall 0.45 m ahead spanning the whole view: no arc and no delayed turn fits.
        ys = np.linspace(-2.0, 2.0, 400)
        points = np.column_stack((np.full_like(ys, 0.45), ys))
        self.arm();self.n.scan=LaserScan()
        self.n.scan.header.stamp=self.n.get_clock().now().to_msg()
        self.n.last_scan_time=time.monotonic()
        self.n.scan_to_points=lambda scan:points
        self.n.control_loop()
        self.assertEqual(self.n.last_command_speed,0.)
        self.assertIsNone(self.n.delayed_turn)

    def test_stationary_steering_waits_for_motor_to_stop(self):
        points = np.load(Path(__file__).parent / 'data/narrow_corner_points.npz')['points']
        self.arm(); self.n.motor_speed_mps = .4
        self.n.scan = LaserScan()
        self.n.scan.header.stamp = self.n.get_clock().now().to_msg()
        self.n.last_scan_time = time.monotonic()
        self.n.scan_to_points = lambda scan: points
        commands = []; original = self.n.drive
        def capture(speed, steer, **kwargs):
            commands.append((speed, steer)); original(speed, steer, **kwargs)
        self.n.drive = capture
        self.n.control_loop()
        self.assertEqual(commands[-1], (0., 0.))
        self.n.motor_speed_mps = 0.
        self.n.control_loop()
        self.assertEqual(commands[-1][0], 0.)
        self.assertAlmostEqual(commands[-1][1], .08)

    def test_safety_stop_clears_stationary_alignment_and_startup(self):
        self.arm(); self.n.steering_settle_until = time.monotonic() + 1
        self.n.drive(0, .16, preserve_startup=True)
        self.assertTrue(self.n.startup_boost_pending)
        self.assertAlmostEqual(self.n.last_steer, .16)
        self.n.drive(0, 0)
        self.assertFalse(self.n.startup_boost_pending)
        self.assertEqual(self.n.steering_settle_until, 0)
        self.assertEqual(self.n.last_steer, 0)

    def test_front_wall_and_too_narrow_corridor_remain_blocked(self):
        wall = np.column_stack((np.full(100, .5), np.linspace(-1, 1, 100)))
        for points in [wall, self.corridor(left=.19, right=.19)]:
            self.n.update_wall_guidance(points)
            self.assertTrue(all(self.n.evaluate_path(a, points) is None
                                for a in self.n.steering_candidates()))
        self.assertIsNone(self.n.fit_side_wall(wall, 1))

    def test_blocked_and_stale_scans_cancel_boost(self):
        self.arm()
        self.n.scan = LaserScan()
        self.n.scan.header.stamp = self.n.get_clock().now().to_msg()
        self.n.last_scan_time = time.monotonic()
        wall = np.column_stack((np.full(100, .5), np.linspace(-1, 1, 100)))
        self.n.scan_to_points = lambda scan: wall
        self.n.control_loop()
        self.assertFalse(self.n.startup_boost_pending)
        self.arm(); self.n.last_scan_time = time.monotonic() - 1
        self.n.control_loop()
        self.assertFalse(self.n.startup_boost_pending)

    def test_fault_and_joystick_timeout_disable_live_output(self):
        self.n.shadow_mode = False
        self.arm(); self.n.last_motor_time = time.monotonic()
        self.assertTrue(self.n.drive_enabled())
        self.n.last_joy_time -= 1
        self.assertFalse(self.n.drive_enabled())
        self.n.control_loop()
        self.assertFalse(self.n.startup_boost_pending)
        self.arm(); msg = VescStateStamped(); msg.state.fault_code = 1
        self.n.motor_callback(msg)
        self.assertFalse(self.n.drive_enabled())
        self.assertFalse(self.n.startup_boost_pending)


if __name__ == '__main__':
    unittest.main()
