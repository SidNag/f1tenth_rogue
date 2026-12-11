#!/usr/bin/env bash
# Stop EVERYTHING the car scripts started (controllers, localizer, SLAM, bags, imu_odom, bringup).
# Usage: car/scripts/demo_stop.sh            everything
#        car/scripts/demo_stop.sh keep        stop controllers/SLAM/bags but keep bringup + imu_odom
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
jobs=(mapping_auto pp rt ppbag rtbag slam bag)
[[ ${1:-} == keep ]] || jobs+=(imuodom bringup)
lock_jobs || exit 1
status=0
for j in "${jobs[@]}"; do
  if [[ -f $RUN/$j.pid ]]; then stop_job "$j" || status=1; fi
done
# Stray nodes from runs started by hand (not via the scripts). Only our own process names.
left=$(pgrep -af 'pure_pursuit|raceline_tracker|scan_localizer|slam_toolbox|imu_odom|mapping_controller|ros2 bag record|vesc_driver_node|ackermann_to_vesc|urg_node' | grep -v pgrep || true)
if [[ -n $left ]]; then
  echo "Still running (not started by these scripts):"
  echo "$left"
  echo "Kill them with: pkill -INT -f '<name>'  (or rerun this script)"
  status=1
fi
((status == 0)) && echo "All stopped."
exit "$status"
