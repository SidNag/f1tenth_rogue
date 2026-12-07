"""Replay saved narrow-section points without subscribing to or driving a car."""
from pathlib import Path
import sys
import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan
from unittest.mock import patch
from rogue_mapping_car.mapping_controller import MappingController

rclpy.init(args=['--ros-args', '-r', '__node:=saved_narrow_replay',
                 '-p', 'shadow_mode:=true', '-p', 'wall_follow_side:=corridor'])
n = MappingController()
n.destroy_timer(next(n.timers))
n.record_blockage = lambda points, reason: None
original_drive = n.drive
paths = sys.argv[1:] or ['car/runtime/narrow_section_scans.npz',
                         'car/runtime/narrow_section_current_scans.npz',
                         'car/runtime/latest_track_stop_scans.npz']
try:
    for filename in paths:
        data = np.load(filename)
        started = 0
        delays = []
        for key in data.files:
            points = data[key]
            n.last_steer = 0.
            n.steering_settle_until = 0.
            n.wall_reference_distance = None
            n.cancel_startup_boost()
            n.startup_boost_pending = True
            n.scan = LaserScan()
            n.scan_to_points = lambda scan, points=points: points
            commands = []
            def capture(speed, steer, **kwargs):
                commands.append((speed, steer))
                original_drive(speed, steer, **kwargs)
            n.drive = capture
            with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
                for i in range(12):
                    now = 100 + i * .05
                    clock.return_value = now
                    n.last_scan_time = now
                    n.scan.header.stamp = n.get_clock().now().to_msg()
                    n.control_loop()
                    speed, steer = commands[-1]
                    if speed > 0:
                        assert n.evaluate_path(steer, points, margin=n.active_safety_margin) is not None
                        started += 1
                        delays.append(i * .05)
                        break
        print('REPLAY', Path(filename).name, 'CAN_START', started,
              'OF', len(data.files), 'ALIGNMENT_SECONDS',
              [round(min(delays), 2), round(max(delays), 2)] if delays else None,
              'LAST_ACTIVE_MARGIN', n.active_safety_margin, flush=True)
        assert started == len(data.files), 'Some saved poses still cannot start'
finally:
    n.destroy_node()
    rclpy.shutdown()
