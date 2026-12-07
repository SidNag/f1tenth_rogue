# raceline_tracker

A second path-tracking controller for the car, next to pure pursuit (`ece484_racing`), which it
does not change. It tracks the raceline from `raceline_planner/` using the planner's own curvature:

```
delta = atan(L * kappa_ref(s + ff_preview))       feedforward: steer the curvature the raceline was designed with
      - k_heading * e_psi                          feedback: heading error vs the raceline
      - atan(k_cte * e / (k_soft + v))             feedback: cross-track error (Stanley-style)
clamped to [-0.23, +0.34] rad (right / left servo limits, max_right_steer / max_left_steer)
```

`e` and `e_psi` are measured at `base_link` (rear axle) against the closest point of the raceline,
where `atan(L*kappa)` is the exact kinematic steering. On the line with no error only the
feedforward is left. Fully autonomous: it only uses the waypoint file and AMCL localization on the
SLAM map.

Interfaces are the same as pure pursuit: pose from TF `map -> base_link` (AMCL), output
`AckermannDriveStamped` on `/drive` (mux navigation input), drives only while RB (button 5) is
held, speed 0 if the pose is missing or stale. Extra safety: speed 0 when more than `max_cte`
(1.0 m) off the line. Speed comes from the CSV (`vx_mps` / `v` column) or `speed`, times `speed_scale`.

Input: the planner's `*_raceline_tum.csv` (uses `kappa_radpm` and `vx_mps`), or any `x,y[,v]` CSV
(curvature is then computed from x,y and smoothed).

## Run on the car

```bash
cd ~/f1tenth_rogue/f1tenth_ws
car/scripts/start_bringup.sh
car/scripts/start_rt.sh                         # track_v2 map + raceline_planner/examples/track_v2/track_v2_raceline_tum.csv
car/scripts/start_rt.sh car/maps/track_v2.yaml /path/to/other_raceline_tum.csv speed_scale:=0.8
tail -f car/runtime/logs/rt.log
car/scripts/stop_rt.sh                          # or stop_rt.sh rt to keep bringup running
```

Localization defaults to `scan_localizer` (ece484_racing, matches every lidar scan to the map; after the
12-05 crash replay it tracked within ~5 cm where AMCL was 0.75 m off). `localizer:=amcl` brings back AMCL.
Both controllers latch a safety stop (speed 0 until RB is pressed again) when localization and motor speed
disagree, the motor runs away, or localization jumps, stops updating or fits poorly; the reason is in the log.

Append `nobag rt:=false` for localization only, or `drive_topic:=/rt_dryrun/drive` to watch
the commands without driving. Gains: `k_cte:=`, `k_heading:=`, `ff_preview:=` on the command line,
the rest in `config/rt_car.yaml`. Debug topics: `/raceline_tracker/debug`
(cte, e_psi, kappa, ff, fb_head, fb_cte, steer, speed), `/raceline_tracker/ref`, `/raceline_tracker/path`.

Build only this package:

```bash
source /opt/ros/jazzy/setup.bash && source install/car/local_setup.bash
colcon --log-base log/car build --base-paths src --build-base build/car --install-base install/car \
  --symlink-install --packages-select raceline_tracker
```

## One command: map, plan, drive

```bash
car/scripts/map_plan_race.sh rt            # or pp; optional NAME, --from plan|drive, controller launch args
```

1. Starts bringup + bag + SLAM and the `rogue_mapping_car mapping_controller` (corridor mode). Release RB
   once, then hold RB for the lap. Press Enter when done: the map is saved as `car/maps/NAME` and SLAM stops.
2. Press Enter: `raceline_planner/plan_raceline.py` writes `car/maps/raceline_NAME/`. If it fails, nothing
   drives and the script prints how to re-plan and resume with `--from drive`.
3. Press Enter (car where mapping ended) or `s` (car back on the start line): starts AMCL + the chosen
   controller on the new line. Hold RB to drive.

Ctrl-C stops whatever controller the script started. Bringup keeps running; `stop_pp.sh` / `stop_rt.sh` stop all.

## Offline check (no ROS)

```bash
python3 tools/check_tracker.py --csv ../../../raceline_planner/examples/track_v2/track_v2_raceline_tum.csv \
    --map <track_v2.yaml> --compare-pp
python3 -m pytest test
```

Kinematic bicycle at 50 Hz with 0.1 s steering lag, the car's asymmetric servo limits, 50 ms
pose latency and AMCL-like noise, starting 0.2 m and 0.15 rad off the line. track_v2, lap 2 at 1 m/s:

| controller | cte max | cte mean | heading err max | centre to wall min |
|---|---|---|---|---|
| raceline_tracker | 0.010 m | 0.003 m | 0.7 deg | 0.34 m |
| pure pursuit (Ld 0.8 + 0.3 v) | 0.029 m | 0.009 m | 2.1 deg | 0.30 m |

With a slow servo (0.25 s lag) or 2 m/s plus 0.1 s latency, pure pursuit's long lookahead is the
more forgiving of the two; raise `ff_preview` (e.g. 0.2-0.3 m) if the car lags into corners.
