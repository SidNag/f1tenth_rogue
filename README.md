# f1tenth_rogue: car3 code (ECE484 Team Rogue)

## Layout
- `f1tenth_ws/src`: course F1TENTH stack, as on car3. The laptop snapshot of car3's workspace matches this exactly. The 11/14 edit to `vesc_ackermann/src/vesc_to_odom.cpp` (odom sign fix) and its `.bak_1114_1733` backup are only on the car and are **not** in this branch yet.
- `sid/`: our car-side files from car3 (`~/sid` snapshot taken 11/14 17:56):
  - bringup, mapping and pure pursuit start/stop scripts
  - `slam_car.yaml`, `vesc_car.yaml` (plus backups), `joy_slow.yaml`
  - `maps/`: `track`, `track_fixed` and `track_v2` (pgm/yaml, plus posegraph/data where they're 25 MB or smaller)
  - `maps/car_track_fixed.csv`: waypoints
  - `ws/src/ece484_racing`: the pure pursuit package, with its config, launch files and waypoints
- `car_data/`: laptop-only files.
  - `analysis/`: centerline and waypoint scripts and CSVs
  - `sid/map_replay/`: the offline SLAM replay and odom calibration work (scripts, results, `track_v2`, `pp_prep` AMCL config)
  - `sid/vesc_car.yaml`: an earlier version
  - `track.pgm/yaml`

## How to run (on the car)
```
~/sid/start_bringup.sh
~/sid/start_pp.sh <map.yaml> <wpts.csv>   # e.g. ~/sid/maps/track_fixed.yaml ~/sid/maps/car_track_fixed.csv
~/sid/stop_pp.sh
```

## Not in the repo
- Bags (rosbag2 mcap) are not in the repo. They live on Sid's laptop under `~/ece484/car_data`.
- `sid/maps/track_fixed.posegraph` (26.7 MB, over the 25 MB limit) is also only on the laptop. `track_fixed.pgm/yaml`, which AMCL and pure pursuit use, are included.
- The SLAM replay variant folders in `car_data/sid/map_replay` (`fix_*`, `fix2_*`, `orig_strict`, `map_1351_fixodom*`) are on the laptop only.
