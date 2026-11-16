# map_1351 offline rebuild

Best map: best/track_fixed.{pgm,yaml,posegraph,data}  (= fix2_default/)

Reproduce (laptop, ROS 2 Jazzy):
  source /opt/ros/jazzy/setup.bash
  cd ~/ece484/car_data/sid/map_replay
  ./venv/bin/python extract.py ../bags/map_1351          # -> raw.npz
  ./venv/bin/python fixbag.py map_1351_fixodom_v2 1.058 1.0301 -0.04328022618276148
      # v = +1.058*erpm/4614 ; delta = 1.0301*(delta_cmd - (-0.04328 rad)) ; L = 0.34
  ./run_variant.sh fix2_default $PWD/map_1351_fixodom_v2 '{}' 64
      # = async_slam_toolbox_node, params = ../slam_car.yaml unchanged (+use_sim_time, interactive off),
      #   lifecycle configure+activate, ros2 bag play --clock 100 --rate 1,
      #   map_saver_cli -f fix2_default/map, serialize_map fix2_default/map
  ./venv/bin/python island.py fix2_default                # measurement

## Pure pursuit prep (11/14 evening) -- results in pp_prep/
Verified:
- Waypoints (make_track_wp.py, R=2.0 m corners, bias 0.15 m): steer 0.168-0.175 rad (< 0.23 right limit), wall clearance >= 0.44 m,
  0.7 m/s corners / 1.0 m/s straights. car_track_fixed.csv (track_fixed) and car_track_v2.csv (track_v2, chosen; maps equal in size).
- AMCL (config/amcl_car.yaml) on track_fixed, laptop replay of map_1351_fixodom_v2 waypoint lap (290-350 s): cross-track vs SLAM pose
  median 0.02 m, p90 0.09, max 0.23 (pp_prep/runC). First-lap replay showed ~0.16 m median, attributed to pre-loop-closure SLAM reference.
  pp_prep/amcl_v1.yaml = earlier looser params (z_hit 0.5, sigma 0.2, 90 beams), same result on first lap.
- Car motors-off check (no bringup): start_pp.sh with track_v2 + car_track_v2.csv -> map_server, AMCL (pose 0,0,0), lifecycle active,
  PP loaded 529 wps (drive redirected to /pp_dryrun/drive). Stopped cleanly with stop_pp.sh.
NOT verified:
- AMCL on track_v2 (map_1747 replay not run; bag copy was still landing). No real driving yet.
- .start = 0,0,0 assumes the car is placed exactly at the mapping-run start pose.
Uncommitted in ~/ece484/f1tenth_simulator/ece484_racing (not pushed):
  M config/pp_car.yaml; new config/amcl_car.yaml, launch/car_pp.launch.py, scripts/analysis/make_track_wp.py,
  scripts/car/{start_bringup,start_pp,stop_pp}.sh, waypoints/car_track_fixed.{csv,png}, waypoints/car_track_v2.{csv,png}
Car: ~/sid/ws (ece484_racing, symlink-install), ~/sid/{start_bringup,start_pp,stop_pp}.sh, ~/sid/maps/{track_v2,track_fixed}.start + CSVs.
