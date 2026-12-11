---
title: ECE484 Final Presentation Content (team Rogue)
updated: 2026-12-11
source: "ECE484 final project skeleton for claude", run data in attachments/run_metrics.md
---

# ECE484 Final Presentation Content

> Content for the website, in the order of the skeleton (steps 1 to 8). Each step is tagged with the website section it feeds: **[Approach]**, **[Results]**, **[Metrics]**, **[Robustness]**. Figures live in `attachments/`. The full metric tables and per-run stories are in [[run_metrics]]; the bag/map list is in [[run_inventory]].
> Video slots are marked 🎥 for later.

## Intro (website opener)

- **Goal:** an F1TENTH car (car3, Jetson Orin, ROS 2 Jazzy) that maps an unknown track, plans a minimum-curvature racing line on that map, and drives it autonomously.
- **Course rule:** the controller is fully autonomous. Its only inputs are waypoints/raceline + SLAM-based localization. No mocap, no replay of manual inputs.
- **Sensors:** Hokuyo 2D lidar, VESC motor telemetry (ERPM), and (from 12-07) the RealSense D435i gyro.

## System overview

```mermaid
flowchart LR
  LIDAR[Lidar] --> SLAM[slam_toolbox]
  ODOM[Odometry: ERPM speed + heading] --> SLAM
  LIDAR --> MC[Mapping controller]
  SLAM --> MAP[(Occupancy map)]
  MAP --> PLAN[Min-curvature raceline QP]
  MAP --> LOC[Localization on saved map]
  LIDAR --> LOC
  ODOM --> LOC
  PLAN --> CTRL[Pure Pursuit / Curvature FF + Stanley FB]
  LOC --> CTRL
  CTRL --> SAFE[Startup kick + safety stop] --> VESC[VESC / servo]
```

One script runs it all on the car: `map_plan_race.sh {pp|rt}` = **map lap → save + plan → localize + race**.

**What we changed vs the course stack:** odometry (sign fix, calibration, gyro heading), new mapping controller, new raceline planner, new scan-to-map localizer, new pure pursuit and curvature tracker, startup speed profile and safety monitor.

---

## 1. Mapping the track with SLAM + teleop (no IMU)  [Approach] [Results]

- slam_toolbox (online async, default parameters except frames/topics), driven by hand (LB deadman) for 2 or more slow laps, map saved as `.pgm`/`.yaml`.
- Track: closed rectangle, inner island measured **18.9 × 5.8 m**, corridor ~1.6 m, lap ~53 m.

| Run (11-14) | Laps | Lap time | Map result |
|---|---|---|---|
| 13:38 / 13:45 / 13:49 | partial | – | failed in the first 5–20 m, odometry drifted 7–12 m |
| 13:51 | 4 | ~50.5 s | **failed**: island came out 19.4 × 15.5 m, SLAM off by 35 m |
| 17:47 (after fixes) | 3 | ~51 s | **good** (`track_v2`): island 18.85 × 5.91 m, 90° corners, SLAM error ≤ 1.7 m |

![[1114_map1351_teleop-mapping.png]]
*Before the odometry fix (11-14 13:51): map, driven path, lidar "true" pose vs odometry.*

![[1114_map1747_teleop-mapping.png]]
*After the fix (11-14 17:47): the map that became `track_v2`.*

🎥 Teleop mapping lap with the live SLAM map in RViz.

### Why our SLAM maps were good (the TA's comment)

It wasn't SLAM tuning. **slam_toolbox only searches about ±25 cm around the odometry guess**, so a map is only as good as the odometry. We fixed the odometry at the source:

| Fix | Before | After |
|---|---|---|
| Speed sign in `vesc_to_odom` | `v = -erpm/gain`: the car "reversed" and turned the wrong way | sign removed |
| Wheelbase | 0.25 (vesc.yaml), 0.325 (course PP), 0.33 (sim) | **0.340 m**, measured |
| Servo trim (no steering encoder, so odometry integrates the *commanded* angle) | 0.5304, ~2° phantom turn on straights | 0.5728 |
| Speed scale, fit against lidar ICP | 4614 ERPM/(m/s), reads 8–11 % short | ~4361, later **4112.8** |
| Heading per real lap | about **+700°** per real −360° lap | ≈ −360° |

- **Diagnosed offline:** we replayed the bag and compared odometry with lidar scan matching, then rebuilt the *same bag* with corrected odometry: island **18.97 × 5.91 m**, corners 89.7–90.3°.
- **Careful driving:** slow (~1.1 m/s), smooth laps, 2 or more laps so the loop closes, and no lifting of the car.

![[1114_map_before_after.png]]
*Same track, same driving: stock odometry (left) vs corrected odometry. The measured island is 18.9 × 5.8 m.*

![[1114_odom_fix.png]]
*Odometry heading and distance vs the lidar reference, before and after the correction.*

![[1114_distorted_map_measured.png]]
*The first map, measured: a 7-sided polygon with a ~68 m centerline (1.55× too long) and a ghost corridor.*

## 2. Waypoints from teleop + first autonomous pure pursuit lap  [Approach] [Results]

- Drove the mapped track by hand to get waypoints, then rebuilt them as a smooth centerline on the map (the recorded lap was offset ~1 m). Waypoints `car_track_v2.csv`: 0.7–1.0 m/s, 2 m corner radius (sized to the right-steering limit).
- **11-16: first fully autonomous lap**: pure pursuit + AMCL on our SLAM map at 0.6 m/s. It completed the lap but **oscillated on the straights**. (No bag on the laptop yet, so there's no pose plot. See step 8.)

![[car_waypoints_v2.png]]
*Map `track_v2` with the waypoints.*

### Odometry and steering calibration

- **The steering servo has no encoder.** Odometry heading = ∫ v·tan(δ_cmd)/L, i.e. it trusts that the wheels turn exactly as commanded. Any servo offset/gain error or tire slip goes straight into heading → SLAM/AMCL drift.
- Calibration (11-14 servo trim; 12-05 full refit with `steer_calibrate`, which measures turn radius with **lidar-only** scan matching):

| Parameter | 11-14 | 12-05 |
|---|---|---|
| servo gain | −1.2135 | −0.9017 |
| servo offset | 0.5728 | 0.57 |
| speed_to_erpm_gain | 4614 | 4112.8 |
| full lock left / right | ~0.34 / 0.23 rad | **0.467 / 0.307 rad** (R 0.68 / 1.07 m) |

- **This is only a temporary fix:** calibration fixes the *average* model, not slip or servo lag. The real fix (step 7) is to measure heading with a gyro instead of trusting the steering command.

### 11-19: curved track (failure)

- New curved track (CCW oval, 0.76 m-radius ends). Waypoints were too tight for the steering limits → **2 pure pursuit crashes**. A second map (`curve2`) came out warped.

![[1119_curve1_waypoints.png]]
*11-19 oval waypoints: the ends are tighter than the car could turn with the software steering limit at the time.*

![[1119_curve2_warped_map.png]]
*Warped 11-19 map (double outline): odometry drift again.*

## 3. Mapping controller: map, localize and drive at the same time  [Approach] [Results]

> Written from the team code repo and our logs. **Muaadh/Aarav: please check the description.**

- **No map yet**, so the car drives from the current scan, with slam_toolbox building the map behind it.
- Each tick: fit both walls (RANSAC lines) → roll out candidate steering arcs with the bicycle model (1.2 m ahead) → reject any arc whose car footprint hits a lidar point → score by forward progress, clearance, corridor centering and smoothness → command the best one at ~0.4–0.5 m/s. (The newer version replaces the single arcs with a beam search over steering sequences.)

| Run | Result | Lap time | Stops | Note |
|---|---|---|---|---|
| 12-02 19:51 | 2 autonomous laps | 11.9 / 18.0 s | 2 | min body clearance 3 cm |
| 12-05 17:15 | 1 clean lap | 19.4 s | 0 | the good map (SLAM error ≤ 0.17 m) |
| 12-05 18:06 / 18:09 / 18:20 | stuck repeatedly | – | 14 / 14 / 22 | uncommanded reverse up to 0.74 m/s |

![[1205_171504_mapping-controller.png]]
*12-05 17:15: clean autonomous mapping lap.*

![[1202_map195150_mapping-controller.png]]
*12-02: two laps, both stops at the same 0.72 m-wide left bend.*

🎥 Autonomous mapping lap.

### Motor stutter → startup boost

- The motor is sensorless. From standstill below ~1 m/s it **cogs/stutters** (70 A current limit, wheel slip) and may not move at all.
- **Fix:** a kick from rest at **2.0 m/s for ≤ 0.8 s**, then an exponential decay to the target speed (τ = 0.6 s). A stall while cruising triggers a re-kick (at most 2×), then the car holds 0. This is now shared by the mapping controller, PP and rt.
- On 12-07 a weaker kick (1.2 m/s, 0.35 s) brought the stall back, and once the VESC **spun the car backwards** at ~0.9 m/s. The kick is now restored in the team repo. A reverse guard is still missing.

### Why it struggled with sharp turns

- **"All paths rejected":** in 0.7–1.0 m corridors, constant-steering 1.2 m arcs with a 0.41 m-wide checked footprint leave almost no arc that clears both walls → the car stops.
- **The collision box is centred on the rear axle**, but the real body sticks out ~0.45 m in front, so the box is in the wrong place in tight bends.
- All **44 stops** on 12-05 happened at bends 0.72–1.21 m wide with a 1.3–2.5 m radius, mostly the same spot again and again.

![[1205_mapping_blocked_scan.png]]
*A blocked scan: every candidate arc (coloured) hits a wall within 1.2 m.*

### Why it struggled with right-hand turns

- The software steering limits were **0.34 rad left / 0.23 rad right** (min radius 0.96 m left vs **1.45 m right**). The car's real lock is 0.467 L / 0.307 R, because the servo_max 0.85 cap limits the right side.
- So, in software, right turns needed ~50 % more room than left turns. Teleop could turn right fine, because it isn't limited by that clamp.
- ⚠️ **Not yet shown in data:** every track we have bags for ran counter-clockwise (no right-turning bends), so this explanation comes from the limits, not from a logged failure. → test in step 8.

## 4. Racing line planner (minimum curvature)  [Approach] [Results]

- **Input:** only the SLAM occupancy grid + car parameters (width 0.31 m, margin 0.05 m, wheelbase 0.34 m, asymmetric steering 0.467 L / 0.307 R rad).
- **Map → track:** threshold, seal lidar gaps, find the island, take the centerline as the midline between the island and outer wall distance fields, then cast track widths along the normals.
- **Optimization:** TUMFTM iterative QP (Heilmeier et al. 2019): minimize Σκ² over lateral offsets, subject to track bounds and the **asymmetric curvature limit** κ ≤ 0.95·tan(δ_max)/L. Re-linearize until converged; re-check corners.
- **Feasibility gate:** no CSV is written if the line can't satisfy the steering limit or clearance; the tool then reports the steering the track would need.
- Runs in ~3 s on the car.

| Track | Lap | Peak κ (1/m) | Result |
|---|---|---|---|
| track_v2 rectangle | 52.6 m | 0.57 | feasible; offline PP replay: 6–7 cm max XTE |
| 12-02 small loop | 8.7 m | 1.03 | feasible only with the real 0.35 rad limit; 0.20 rad → infeasible |
| 12-05 13 m loop | ~13 m | – | feasible, planned on the car |

![[raceline_track_v2_map.png]]
![[raceline_track_v2_profiles.png]]
![[raceline_1202_map.png]]
![[raceline_1202_infeasible_map.png]]
*Same map, conservative steering limit: the planner refuses instead of producing a line the car can't drive.*

- Limitation: constant speed so far (velocity profile hook not filled yet). Minimum curvature approximates minimum lap time; it isn't time-optimal.

## 5. Racing line controllers  [Approach]

### Pure pursuit (not the textbook version)

- **Speed-scheduled lookahead:** L_d = 0.8 m + 0.3 s · v (~1.1 m at 1 m/s), plus optional **per-waypoint lookahead** (shorter in curves) from a 4th CSV column.
- Goal point = exact intersection of the lookahead circle with the path segments. Nearest-point search runs in a forward window, wraps around the loop, and re-searches globally after a >1 m pose jump.
- Steering δ = atan(L · 2y/L_d²), clamped to the asymmetric limits and mapped to the servo through the calibrated model.
- Sim: 1.6–2.7 cm mean XTE at 1–2 m/s. Car: autonomous lap (11-16), oscillation on straights.

### Curvature feedforward + Stanley feedback ("rt")

δ = atan(L · κ_ref(s + 0.1 m)) − 0.6 · e_ψ − atan(1.0 · e / (0.5 + v))

- **Feedforward** steers exactly the planned curvature; **feedback** only corrects heading and cross-track error. It stops if > 1 m off the line.
- Offline replay tool `check_tracker.py`; no clean car lap yet.

## 6. Full pipeline: map → plan → race (12-05)  [Results] [Robustness]

| Stage | What happened | Why |
|---|---|---|
| Map lap | 1 clean lap (17:15), then 3 runs stuck (50 stops) | narrow left bends + steering limits/footprint (step 3) |
| Maps | 17:15 map good; later maps had **ghost walls / duplicate track** | car lifted/repositioned during mapping; odometry steering model 1.3–1.6× off |
| Plan | raceline on the good 13 m map ✔ | – |
| Race (rt + AMCL, 17:17) | **crash into the island** | motor stalled 1.4 s, then lurched to 1.14 m/s → wheel odometry counted only **59 %** of the real distance → AMCL fell **0.58 m** behind. The tracker's own error was only 0.23 m: a **localization failure, not a tracking failure** |

![[1205_rt_crash_map.png]]
*The crash: where localization thought the car was (red) vs where the lidar says it really was (black).*

![[1205_171720_rt-tracker.png]]
*Same run, time series: stall, lurch, odometry vs lidar distance, AMCL error.*

![[1205_ghost_track_map.png]]
![[1205_live_slam_vs_reference.png]]
*Ghost track: the later 12-05 maps vs the good reference map.*

**What we changed in response:**

1. **Scan-to-map localizer** (replaces AMCL by default): matches every scan to a distance field of the map, so it doesn't depend on odometry moving. Crash bag replay: **~5 cm error vs 0.6–0.8 m for AMCL**.
2. **Full steering/speed recalibration** with lidar-only measurement (table in step 2).
3. **Startup kick** in PP and rt (step 3).
4. **Safety stop** (step 7).
5. Mapping controller: real steering limits plus "straight-then-turn" candidates (would have cleared 18 of 24 stops).

## 7. IMU in the odometry (12-07)  [Approach] [Results] [Robustness]

- **VESC IMU:** publishes, but every value is 0 → unusable.
- **RealSense D435i gyro:** the stock driver disables it (Orin kernel lacks HID modules), so we built librealsense with the plain-USB backend. Gyro 200 Hz, bias 0.0016 rad/s, noise 0.0026 rad/s.
- **imu_odom:** speed from ERPM, **heading from the gyro only** (midpoint integration, 2 s still-car bias calibration). It no longer depends on the steering command at all.

| Test | Result |
|---|---|
| Hand rotation ~90° | +86° |
| Car still | ~0.01°/s drift |
| 12-05 mapping bag replay, heading error | **≤ 3.6° (gyro) vs up to 399° (stock odometry)** |

- **What it fixed:** heading drift from steering-model error and slip → no more phantom turning.
- **What it didn't fix:** distance. Wheel slip/stutter undercount (the 12-05 crash cause) is still in the ERPM speed; the accelerometer drifts too fast to integrate. The car must also sit still ~5 s at start.
- **What went wrong that day:** the partner's new mapping controller had a weaker kick → motor stalled at the current limit → the VESC spun the car **backwards** (~0.9 m/s for 3 s) with no reverse ever commanded; the controller didn't notice because it uses |ERPM|.

### Safety stop  [Robustness]

Latches speed to 0 until the RB deadman is pressed again, if:
- localization speed and motor speed disagree by > max(0.5 m/s, 50 %) for 0.5 s (**catches the 12-05 crash case**);
- localization jumps > 0.25 m or 0.25 rad, or is stale (> 0.5 s);
- scan fit is poor (mean > 6 cm) or AMCL std > 0.25;
- the motor runs away from the command, there's no telemetry for 0.5 s, or the VESC faults.

Plus: RB deadman (must be released once to arm), LB teleop override (priority 100), stop if > 1 m off the line.

## 8. Plan for 12/11 (to fill in after the session)  [Results]

1. Map a track with teleop (slow, 2+ laps, don't lift the car).
2. Plan a raceline (check steering limits/margins first).
3. Run the controller(s) on it: **include sharp bends and right-hand bends**; multiple laps, plan on each map, run each controller several times.

**Record so the metrics can prove it:**
- bag every run (`/scan /tf /tf_static /sensors/core /drive /joy /imu_odom` + localizer pose) and **copy the bags to the laptop**;
- a **clockwise or S-shaped track** (needed to show the right-turn behaviour; we have no right-turn data yet);
- tape-measure the track (widths, island) and the **car footprint** (for the collision box);
- 🎥 film every lap from a fixed spot.
- Also copy `~/f1tenth_rogue/f1tenth_ws/car/recordings/` (11-16 PP lap, 11-19 runs, 12-07 runs) so those get plots too.

---

## Results: milestones  [Results]

| Milestone | Status | Evidence |
|---|---|---|
| SLAM map of the track | ✅ | `track_v2` island 18.85 × 5.91 m vs 18.9 × 5.8 m measured |
| Autonomous pure pursuit lap on SLAM localization | ✅ (11-16) | 0.6 m/s, oscillation on straights; 🎥 |
| Autonomous mapping lap (no map, no human) | ✅ partly | 12-02 2 laps, 12-05 clean lap; stuck in narrow bends |
| Minimum-curvature raceline from the SLAM map | ✅ | 3 maps planned, feasibility gate |
| Curvature-FF tracker on the car | ⏳ | crash on 12-05 (localization); fixes in place |
| Full map → plan → race pipeline | ⏳ | one script; to be shown 12-11 |
| Gyro odometry | ✅ | heading error 3.6° vs 399° |

## Evaluation and metrics  [Metrics] [Robustness]

**How we measure ground truth without mocap:** every lidar scan is matched to a reference map, independent of SLAM, AMCL and odometry. That gives a "true" pose for every run.

| Metric | What it proves | Example |
|---|---|---|
| Map island size / corner angles vs tape measure | map accuracy | 18.85 × 5.91 m vs 18.9 × 5.8 m; 90 ± 0.3° |
| SLAM pose error at loop closure / map wall error vs reference | mapping consistency | ≤ 0.17 m (12-05 17:15); 13–18 % of walls > 15 cm off on bad maps |
| Heading per lap: odometry vs lidar | odometry quality | +700° vs −360° before fix; gyro ≤ 3.6° error |
| **Odometry / lidar distance ratio** | speed calibration and slip | 0.89–0.92 before calibration; **0.59 in the crash** |
| **Localization error vs lidar pose** (and controller error vs true error) | separates localization failures from tracking failures | AMCL 0.58 m behind; tracker 0.23 m vs real 0.34 m |
| Laps completed / lap time | task success | 12-02: 11.9 / 18.0 s; 12-05: 19.4 s |
| Mean / max cross-track error | tracking quality | sim PP 1.6–2.7 cm mean; offline raceline check 6–7 cm max |
| **Body clearance from lidar** (min) | safety margin | 3 cm on 12-02 |
| Stops per lap + **track width and curvature at each stop** vs turning radius | why the mapping controller gets stuck | 44 stops, all bends 0.72–1.21 m wide |
| Stall / reverse events | motor robustness | reverse up to 0.74 m/s (12-05), 0.9 m/s (12-07) |
| % time steering saturated (L / R) | whether the limits are the bottleneck | per run in [[run_metrics]] |
| % moving time autonomous (RB) vs teleop (LB) | how autonomous the run really was | per run in [[run_metrics]] |
| Safety stops and their causes | robustness layer works | to be logged 12-11 |

**Do these metrics tell the full story?**
- ✅ Mapping successes and failures (11-14, 12-05 17:15): explained by the heading/distance odometry metrics.
- ✅ The 12-05 crash: explained only after adding the **odometry/lidar distance ratio** and **localization error vs lidar pose**.
- ✅ Mapping-controller stops: explained only after adding **track width/curvature at each stop**.
- ❌ **Right-hand turns:** no data (every logged track ran counter-clockwise). Needs a right-turn track on 12-11.
- ❌ **Collision box placement:** needs the measured car footprint.
- ❌ **11-16, 11-19, 12-07 runs:** bags still on the car.
