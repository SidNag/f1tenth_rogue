# Raceline planner: handoff for the team

Last updated 2026-12-02. Code: `raceline_planner/` in [SidNag/f1tenth_rogue](https://github.com/SidNag/f1tenth_rogue)
(PR #1, branch `claude/project-thread-vkel7k`, not merged yet).

## 1. What it is
A Python tool that takes a SLAM map (`.yaml` + `.pgm` from slam_toolbox / map_server) and writes a
**minimum-curvature racing line** the car can follow with our pure pursuit node. It does not use
ROS and does not need any waypoint CSV. It works on any map where the drivable area is a closed
loop around an island. It runs on the car (Jetson) or on a laptop.

Planned workflow on the car:
1. Do a mapping lap (teleop now; wall following or follow-the-gap later) and save the map.
2. Run the planner over ssh, on the car or the laptop.
3. Point pure pursuit at the CSV it writes and drive the line.

## 2. Files
| file | what's in it |
|---|---|
| `plan_raceline.py` | CLI entry point: config, IQP loop, feasibility checks, speed profile, CSV/plot output |
| `map_to_track.py` | map loading and map → centerline + track widths |
| `config/default.yaml` | every parameter, with comments |
| `check_pp.py` | offline check: drives the CSV with our pure pursuit law on a kinematic bicycle model |
| `requirements.txt` | pip dependencies |
| `examples/track_v2/` | full output for the track_v2 map (CSVs, plots, summary) |
| `README.md` | short usage |

## 3. Run it
```bash
# one-time install (Ubuntu 24.04 blocks system pip, so use a venv that also sees ROS's numpy)
python3 -m venv --system-site-packages ~/venvs/raceline && source ~/venvs/raceline/bin/activate
pip install -r raceline_planner/requirements.txt
pip install --no-deps trajectory-planning-helpers==0.79   # --no-deps: it pins quadprog 0.1.7, which won't build

# plan
python3 raceline_planner/plan_raceline.py --map sid/maps/track_v2.yaml
#   options: --start X Y YAW   --max-steer 0.20   --margin 0.25   --speed 1.0   --config my.yaml   --out DIR

# optional offline check of the result
python3 raceline_planner/check_pp.py --map sid/maps/track_v2.yaml \
    --csv sid/maps/raceline_track_v2/track_v2_raceline.csv --speed 1.0
```
It takes about 3 s on a laptop. **Exit codes:** 0 means a drivable line was written. 2 means the line
is infeasible with the current limits: you get plots and a summary but **no CSV**. 1 means the map
isn't a usable closed loop (an error message says why).

To drive the line, set `waypoint_file` in `pp_car.yaml` (or pass it to `start_pp.sh`) to
`<name>_raceline.csv`. Pure pursuit reads `x,y,v` and skips the header row.

## 4. Pipeline
### 4.1 Map → track (`map_to_track.py`)
1. **Threshold.** The usual map_server rule: p = (255 − pixel)/255. A cell is free if p < `free_thresh`.
   Unknown cells count as walls.
2. **Seal wall gaps.** The lidar sees through gaps in our walls, so free space "leaks" into the room
   outside. A morphological closing of the not-free cells (`seal_wall_gaps_m`, 0.6 m) seals gaps up to
   that width. Not-free specks smaller than `min_obstacle_area_m2` inside the track are treated as noise.
3. **Drivable region.** Keep the 4-connected free region that holds `start_pose`, default (0, 0, 0).
   slam_toolbox puts the map origin where mapping started, so that's the start line.
4. **Inner island vs outer wall.** Every not-free blob that the region fully encloses (it doesn't
   touch the image border) is a hole. The largest hole is the island, and it must be at least
   `min_island_area_m2`, otherwise you get error 1. Everything else that isn't free is the outer wall.
5. **Centerline.** Compute two distance transforms, d_in (distance to the island) and d_out
   (distance to the outer wall). The centerline is the zero contour of d_in − d_out, the curve halfway
   between the walls (`skimage.measure.find_contours`). It comes out ordered, closed and sub-pixel.
6. **Orient and smooth.** Reverse the centerline if it runs against the start yaw, and roll it so it
   starts at the point nearest the start pose. That's how the driving direction is chosen. Then fit a
   periodic cubic smoothing spline (RMS deviation `smoothing_sigma_m`) and resample every
   `stepsize_reg` = 0.20 m.
7. **Widths for the QP.** Cast rays along each point's right and left normal. The rays don't stop at
   the wall: they stop where the car centre would get closer than `vehicle_width/2 + wall_margin`
   (0.40 m) to *any* wall. Then 0.40 m is added back, because TUMFTM subtracts w_veh/2 again. A ray
   straight to the wall misses convex corners (the island corner is diagonal to the normal), and the
   line would clip them. If a centerline point is itself too close to a wall, the bounds are one-sided
   so the QP has to move the line into the safe zone.

### 4.2 Raceline: TUMFTM minimum curvature, iterative QP (`plan_raceline.py`)
This is TUMFTM's `mincurv_iqp` (Heilmeier et al. 2019, DOI 10.1080/00423114.2019.1631455), using
`trajectory_planning_helpers` (`tph`) installed from pip.

- **Variables:** one lateral offset αᵢ per reference point, along its normal (positive = right).
  The race line is pᵢ = refᵢ + αᵢ·nᵢ.
- **Cost:** Σ κᵢ², the sum of squared curvature. Cubic splines go through the points, and the normals
  are held fixed, so x″ and y″ are linear in α. With the first derivatives linearised around the
  reference, κ ≈ A·α + b, which makes the cost a QP: αᵀHα + fᵀα.
- **Constraints (linear):** −(w_left − w_veh/2) ≤ αᵢ ≤ w_right − w_veh/2, with w_veh = vehicle_width +
  2·wall_margin = 0.80 m, and |κᵢ| ≤ κ_max = tan(`max_steer_rad`)/`wheelbase` = tan(0.20)/0.34 = 0.59 1/m
  (R ≈ 1.7 m), using the linearised κ.
- **Solver:** `quadprog` inside `tph.opt_min_curv`, with about 270 variables on our 53 m track.
- **Iteration ("i" in IQP):** the linearisation only holds near the reference. So: solve, shrink the
  step on the first `iqp_iters_min` = 3 iterations, move the reference onto the solution, rebuild the
  splines and normals, and solve again. Stop when the curvature linearisation error is below
  `iqp_curverror_allowed` (0.01 rad/m) or after `iqp_iters_max` = 20. Track widths move with the
  reference as in TUMFTM: w_r −= α, w_l += α, then interpolated.
- **Corner fix (ours):** if the final line is closer than 0.40 m − 1 map cell to a wall, the widths
  are re-measured on the map around the line and the IQP runs again, up to 4 passes. On track_fixed
  this took 2 passes.
- The final line is interpolated every `stepsize_interp_after_opt` = 0.10 m. Heading and curvature
  are computed analytically from its splines.

### 4.3 Feasibility checks (no undrivable line is ever written)
The line is rejected (exit 2) if any of these happen:
- The QP is infeasible ("constraints are inconsistent"). The planner then re-solves with no curvature
  limit and reports the steering the track really needs, e.g. "needs 0.98 1/m (steer 0.322 rad = 18.4 deg)".
- The real peak curvature is above κ_max by more than `kappa_tolerance` (5 %).
- The car centre comes closer to a wall than 0.40 m − 1 cell.

### 4.4 Speed
Constant for now (`speed_profile.speed`, 1.0 m/s). See section 7.

## 5. Outputs (default folder `<map dir>/raceline_<map name>/`)
| file | format | use |
|---|---|---|
| `<name>_raceline.csv` | `x,y,v`, every 0.1 m, closed loop (last point ≠ first) | pure pursuit `waypoint_file` |
| `<name>_raceline_tum.csv` | `s_m; x_m; y_m; psi_rad; kappa_radpm; vx_mps; ax_mps2`, `; ` separated, first point repeated at the end with s = lap length | TUMFTM format: speed scheduling, RL, data analysis |
| `<name>_reftrack.csv` | `x,y,w_tr_right,w_tr_left` (widths include the +0.40 m, see 4.1 step 7) | what went into the QP |
| `<name>_map.png` | map, sealed drivable region, allowed car-centre band, centerline, raceline coloured by \|κ\|, start arrow | check it visually |
| `<name>_profiles.png` | κ vs s (raceline and centerline, ±limit), car-centre-to-wall distance vs s, speed vs s | check limits |
| `<name>_summary.yaml` | lap length, peak κ and steer, min wall clearance, passes, feasible / reason | logging |

Conventions: the map frame is in metres. In the TUM file, **psi = 0 points along +y** (TUMFTM
convention), so map yaw = psi + π/2. **κ > 0 means a left turn.** Our track is clockwise, so κ is
mostly negative there.

## 6. Parameters you'll actually change
| key / flag | default | notes |
|---|---|---|
| `max_steer_rad` / `--max-steer` | 0.20 | Sets κ_max. Kept conservative because car3's right lock is only ~0.23 rad (~13°) vs ~20° left. Raise it only after the right side is fixed. |
| `wall_margin` / `--margin` | 0.25 | Gap from the car's side to the wall |
| `vehicle_width`, `wheelbase` | 0.30, 0.34 | car3 |
| `start_pose` / `--start` | 0 0 0 | Set this if mapping didn't start on the start line, or to flip the direction (yaw + π) |
| `seal_wall_gaps_m` | 0.6 | Raise it if you get "does not loop around an island". Keep it below the narrowest corridor. |
| `smoothing_sigma_m` | 0.10 | Smoother initial centerline (helps the IQP converge) |
| `speed_profile.speed` / `--speed` | 1.0 | Constant speed in the CSVs |

## 7. Adding a velocity profile later
Only `speed_profile(line, cfg)` in `plan_raceline.py` changes. Add a mode that calls
`tph.calc_vel_profile.calc_vel_profile(...)` with `kappa=line['kappa']`, `el_lengths=line['el']`,
`closed=True` and acceleration limits (`loc_gg` = [ax_max, ay_max] per point, `ax_max_machines`,
`m_veh`, `drag_coeff`), then `tph.calc_ax_profile.calc_ax_profile(...)` for ax. Both CSVs already
carry v / vx / ax, so nothing else changes. First we need ax_max and ay_max measured on the car (tyre
grip and motor).

## 8. Results so far (2026-12-02)
| map | result |
|---|---|
| `sid/maps/track_v2` (clockwise rectangle, 1.3–1.9 m corridor) | OK: lap 52.6 m (centerline 53.7), peak κ 0.57 1/m (steer 0.19 rad), min wall clearance 0.35 m; offline PP replay max cross-track error 6 cm at 1 m/s, 7 cm at 2 m/s |
| `sid/maps/track_fixed` | OK: lap 53.0 m, peak κ 0.50 |
| `sid/maps/track` (old, warped) | Correctly rejected: no closed loop |
| synthetic tight stadium | Correctly reported infeasible: needs 0.32 rad |
| synthetic wavy oval | OK, curvature limit active |

## 9. Limits and open items
- **Untested on curve3_1119** (map only on the car), **in the ROS sim**, and **on the car**. It isn't
  installed on the Jetson yet, and quadprog may need to build from source there (`build-essential`).
- The minimum wall clearance comes out at 0.35 m instead of 0.40 m: 1 map cell (5 cm) of rounding is
  allowed.
- Pure pursuit cuts corners. In the offline replay the car centre got to 0.30 m from the island
  corner. Keep the margin unless the lookahead gets smaller.
- If SLAM sees out through a wall gap wider than `seal_wall_gaps_m`, the drivable region includes
  space outside the track. Check the grey outline in `_map.png`. The optimiser could in principle cut
  through such a gap.
- On long straights the cost is flat (zero curvature anywhere), so the line's lateral position there
  is arbitrary within the band. That's harmless.
- Min curvature stands in for min lap time. It's not the true time-optimal line.
- The map must not have a rotated origin (yaw ≠ 0). slam_toolbox maps don't.
- License: `trajectory_planning_helpers` is LGPL-3.0, used as a pip dependency, not copied.
