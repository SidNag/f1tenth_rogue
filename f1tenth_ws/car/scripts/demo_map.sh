#!/usr/bin/env bash
# DEMO STEP 1: teleop mapping lap. Starts bringup + imu_odom + slam_toolbox + a bag, you drive
# with LB held (manual), press Enter when the lap is closed -> map saved as car/maps/NAME.*,
# SLAM and the bag stop, bringup keeps running for the next steps.
#
# Usage: car/scripts/demo_map.sh [NAME] [odom:=wheel]
#   NAME  default track_YYYYmmdd_HHMMSS. Remembered in car/maps/LAST_MAP for demo_plan/demo_race.
# Put the car on the start line pointing the driving direction first: that pose is the map origin
# (0,0,0) and sets the direction the raceline is driven.
source "$(dirname -- "${BASH_SOURCE[0]}")/demo_common.sh"
[[ ${1:-} == -h || ${1:-} == --help ]] && { sed -n '2,10p' "$0" | sed 's/^# \{0,1\}//'; exit 0; }
name="track_$(date +%Y%m%d_%H%M%S)"
if [[ ${1:-} =~ ^[[:alnum:]][[:alnum:]_-]*$ ]]; then name=$1; shift; fi
parse_odom "$@"
map="$MAPS/$name.yaml"
[[ -e $map ]] && die "$map already exists; pick another NAME."
setup_ros || exit 1
stop_leftovers mapping_auto pp ppbag rt rtbag slam bag

trap 'echo; echo "Ctrl-C: stopping SLAM + bag (bringup keeps running; demo_stop.sh stops all)."; locked stop_job slam; locked stop_job bag; exit 130' INT TERM

say "Mapping $name  (odometry: $ODOM)"
echo "Car on the start line, pointing the driving direction, wheels on the ground, NOT moving."
ensure_bringup
locked start_job bag ros2 bag record -o "$BAGS/map_${name}_$(date +%H%M%S)" \
  /scan /odom /imu_odom /imu_odom/imu /tf /tf_static /sensors/core /joy \
  /drive /teleop /ackermann_cmd /commands/motor/speed /commands/servo/position /rosout /map
locked start_job slam ros2 launch slam_toolbox online_async_launch.py \
  "slam_params_file:=$CONFIG/slam_car.yaml" use_sim_time:=false
wait_topic /map 30 || { echo "No /map after 30 s. See $LOGS/slam.log" >&2; locked stop_job slam; locked stop_job bag; exit 1; }

say "SLAM is up. HOLD LB and drive one lap (slow and smooth, ~0.5-1 m/s)"
echo "Drive the line you want mapped, close the loop and go ~2 m past the start line, then stop."
echo "Tips: no sudden spins, don't lift the car, keep the RealSense plugged in."
printf '\n\033[1m>> Press Enter when the lap is done and the car is stopped (saves the map)\033[0m '
read -r _ || exit 1
end_pose=$(slam_pose)
echo "Final SLAM pose: ${end_pose:-unknown}"
"$SCRIPTS/save_map.sh" "$name" || { echo "Saving failed; SLAM still running. Retry: car/scripts/save_map.sh $name" >&2; exit 1; }
[[ -f $map ]] || die "Map $map was not written."
[[ -n $end_pose ]] && echo "$end_pose" > "$MAPS/$name.end"
echo "x:=0.0 y:=0.0 yaw:=0.0" > "$MAPS/$name.start"
echo "$name" > "$LAST"
trap - INT TERM
locked stop_job slam
locked stop_job bag
say "Saved $map  (bringup + odometry still running)"
echo "Next: car/scripts/demo_plan.sh $name"
