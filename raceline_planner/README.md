# Raceline planner (min curvature from a SLAM map)

Team handoff (how it works, QP formulation, parameters, limits): [HANDOFF.md](HANDOFF.md).

Takes a slam_toolbox / map_server map (`.yaml` + `.pgm`) and writes a minimum-curvature racing
line for pure pursuit. No waypoint CSV, no ROS: runs on the car or on the laptop.

```bash
python3 plan_raceline.py --map ~/f1tenth_rogue/sid/maps/track_v2.yaml
# -> ~/f1tenth_rogue/sid/maps/raceline_track_v2/track_v2_raceline.csv   (+ _tum.csv, _map.png, _profiles.png, _summary.yaml)
python3 check_pp.py --map <map.yaml> --csv <..._raceline.csv>   # optional offline pure-pursuit sanity check
```
Exit code 0 = drivable line written, 2 = infeasible with the current limits (plots + summary only,
**no CSV**), 1 = the map is not a usable closed loop.

## What it does
1. **Map -> track** (`map_to_track.py`). Threshold the map (unknown = wall), seal wall gaps up to
   `seal_wall_gaps_m` (lidar sees through gaps in SLAM walls), keep the free region the start pose is in,
   find the island it loops around, and take the centerline as the curve halfway between the island
   and the outer wall. Smooth it, orient it along the start heading, start it at the start pose, and
   measure left/right widths on the map along each normal.
2. **Raceline**: TUMFTM minimum curvature, iterative QP (`mincurv_iqp`: `trajectory_planning_helpers`
   `opt_min_curv` + the `iqp_handler` loop). Decision variable = lateral offset per point; cost =
   sum of squared curvature; constraints = stay inside the track minus `vehicle_width/2 + wall_margin`
   and |curvature| <= `kappa_max = tan(max_steer_rad) / wheelbase`.
   Two additions for small, tight SLAM tracks: widths are measured so that the car centre keeps the
   clearance to *any* wall (TUMFTM's normal-only bounds let the line clip convex corners), and if the
   final line is still too close to a wall the widths are re-measured around it and the IQP re-run.
3. **Checks**: the line is rejected (exit 2) if its real curvature exceeds `kappa_max` (+5 %) or the
   car centre gets closer than `vehicle_width/2 + wall_margin - 1 map cell` to a wall. If the QP itself
   is infeasible, it solves again without the curvature limit and reports the steering the track needs.

## Parameters (`config/default.yaml`; override with `--config my.yaml` or the CLI flags)
| key | default | meaning |
|---|---|---|
| `start_pose` / `--start X Y YAW` | `[0, 0, 0]` | map-frame start pose. slam_toolbox's map origin is where mapping started, so the default is the start line facing +x. Sets driving direction. |
| `max_steer_rad` / `--max-steer` | 0.20 | steering used for the curvature limit (right lock is only ~0.23 rad) -> kappa_max 0.59 1/m, R 1.7 m |
| `wall_margin` / `--margin` | 0.25 | gap between the car's side and the wall (car centre >= 0.40 m from walls) |
| `vehicle_width`, `wheelbase` | 0.30, 0.34 | car |
| `seal_wall_gaps_m` | 0.6 | close wall gaps up to this width; keep below the narrowest corridor |
| `speed_profile.speed` / `--speed` | 1.0 | constant speed written to the CSVs |

## Outputs
- `<name>_raceline.csv`: `x,y,v` every 0.1 m, closed loop, for `pure_pursuit` (`waypoint_file`; `use_csv_speed: true` uses `v`).
- `<name>_raceline_tum.csv`: TUMFTM format `s_m; x_m; y_m; psi_rad; kappa_radpm; vx_mps; ax_mps2`
  (first point repeated at the end with s = lap length; **psi is TUMFTM's: 0 = +y (north)**, so map yaw = psi + pi/2;
  kappa > 0 = turning left). For speed scheduling, RL and data analysis later.
- `<name>_reftrack.csv`: the centerline track `x, y, w_tr_right, w_tr_left` that went into the QP.
- `<name>_map.png`, `<name>_profiles.png` (curvature, wall clearance, speed vs s), `<name>_summary.yaml`.

## Adding a velocity profile later
Only `speed_profile()` in `plan_raceline.py` changes: add a mode that calls TUMFTM's
`tph.calc_vel_profile.calc_vel_profile` (needs `ax_max`, `ay_max` measured on the car) and
`tph.calc_ax_profile.calc_ax_profile`. Both CSVs already carry the speed/acceleration columns.

## Install
Laptop (WSL) or car (Jetson, Ubuntu 24.04 needs a venv because system pip is "externally managed"):
```bash
python3 -m venv --system-site-packages ~/venvs/raceline && source ~/venvs/raceline/bin/activate
pip install -r requirements.txt && pip install --no-deps trajectory-planning-helpers==0.79
```
`--system-site-packages` reuses the system numpy/scipy/matplotlib that ROS already installed. If
`quadprog` has no wheel for the Jetson, pip builds it from source (needs `build-essential`).

## Tested (2026-12-02)
| map | result |
|---|---|
| `sid/maps/track_v2` (clockwise rectangle) | OK, lap 52.6 m, peak curvature 0.57 1/m, min clearance 0.35 m. `examples/track_v2/` |
| `sid/maps/track_fixed` | OK, lap 53.0 m, peak 0.50 1/m |
| `sid/maps/track` (older, warped) | rejected: free space does not close around the island |
| synthetic 6 m stadium, 1.6 m corridor, tight ends | infeasible at 0.20 rad: needs 0.32 rad (18 deg) |
| synthetic wavy oval | OK, curvature limit active |

Third-party: `trajectory_planning_helpers` (TUM FTM, LGPL-3.0) is used as an installed library, not copied.
