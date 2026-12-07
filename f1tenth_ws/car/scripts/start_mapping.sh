#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
lock_jobs || exit 1
for name in bringup bag slam pp ppbag; do
  if job_running "$name"; then
    echo "$name already running. Stop the active stack before starting mapping." >&2
    exit 1
  fi
done
setup_ros || exit 1
start_bringup
sleep 8
if ! job_running bringup; then
  echo "bringup exited. See $LOGS/bringup.log." >&2
  exit 1
fi
start_job bag ros2 bag record -o "$BAGS/map_$(date +%Y%m%d_%H%M%S)" \
  /scan /odom /tf /tf_static /sensors/core /joy \
  /drive /ackermann_cmd /commands/motor/speed /rosout /map /commands/servo/position
start_job slam ros2 launch slam_toolbox online_async_launch.py \
  "slam_params_file:=$CONFIG/slam_car.yaml" use_sim_time:=false
