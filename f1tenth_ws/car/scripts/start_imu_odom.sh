#!/usr/bin/env bash
# Wheel-speed + RealSense-gyro odometry (ece484_racing imu_odom). Runs in the foreground; Ctrl-C
# stops it and releases the camera. Hold the car still for ~2 s at start (gyro bias calibration).
#
# Usage: start_imu_odom.sh [shadow|replace] [extra --ros-args params...]
#   shadow  (default) publishes /imu_odom with no TF, next to the existing /odom. Safe to run
#           with bringup as is, for comparing headings.
#   replace publishes /odom and the odom->base_link TF. Only with bringup's vesc_to_odom
#           publish_tf set to false (car/config/vesc_car.yaml, vesc_to_odom_node:
#           publish_tf: false), otherwise two nodes fight over the same TF. vesc_to_odom still
#           publishes its own /odom topic then; nothing in our stack reads that topic directly
#           (SLAM / AMCL / the controllers use the TF), but don't run both on /odom for long.
#
# Needs the RSUSB librealsense build in f1tenth_ws/rsimu (see rsimu/build.sh), and the ROS
# realsense2_camera driver NOT running (only one process can own the camera).
set -e
WS=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
RS=$WS/rsimu/install
[[ -d $RS/python && -d $RS/lib ]] || { echo "Missing $RS (build librealsense in rsimu first)" >&2; exit 1; }
if pgrep -f 'lib/realsense2_camera/realsense2_camera_node' > /dev/null; then
  echo "realsense2_camera is running and holds the camera; stop it first." >&2
  exit 1
fi
mode=shadow
if [[ $1 == shadow || $1 == replace ]]; then mode=$1; shift; fi
if [[ -f $WS/car/scripts/common.sh ]]; then
  source "$WS/car/scripts/common.sh"; setup_ros
else
  source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"
  export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-53}
fi
export PYTHONPATH=$RS/python${PYTHONPATH:+:$PYTHONPATH}
export LD_LIBRARY_PATH=$RS/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
if [[ $mode == shadow ]]; then
  args=(-p odom_topic:=/imu_odom -p publish_tf:=false)
else
  args=(-p odom_topic:=/odom -p publish_tf:=true)
fi
exec ros2 run ece484_racing imu_odom --ros-args \
  --params-file "$WS/car/config/vesc_car.yaml" "${args[@]}" "$@"
