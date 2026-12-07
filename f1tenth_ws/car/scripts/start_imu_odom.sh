#!/usr/bin/env bash
# Wheel-speed + RealSense-gyro odometry (ece484_racing imu_odom). Runs in the foreground; Ctrl-C
# stops it and releases the camera. Hold the car still for ~2 s at start (gyro bias calibration).
#
# Usage: start_imu_odom.sh [shadow|replace] [extra --ros-args params...]
#   shadow  (default) publishes /imu_odom with no TF, next to the existing /odom. Safe to run
#           with bringup as is, for comparing headings.
#   replace publishes the odom->base_link TF (plus /imu_odom). SLAM, AMCL and our controllers
#           take odometry only from that TF, so this makes the gyro heading the one they use.
#           Only with bringup's vesc_to_odom TF off: car/config/vesc_car.yaml,
#           vesc_to_odom_node: publish_tf: false (then restart bringup); otherwise two nodes fight
#           over the same TF. vesc_to_odom keeps publishing its wheel-only /odom topic, which
#           only steer_calibrate reads (and wants), so the two never share a topic.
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
  if timeout 10 ros2 param get /vesc_to_odom_node publish_tf 2>/dev/null | grep -q True; then
    echo "vesc_to_odom is publishing the odom->base_link TF. Set publish_tf: false for" >&2
    echo "vesc_to_odom_node in car/config/vesc_car.yaml and restart bringup first." >&2
    exit 1
  fi
  args=(-p odom_topic:=/imu_odom -p publish_tf:=true)
fi
exec ros2 run ece484_racing imu_odom --ros-args \
  --params-file "$WS/car/config/vesc_car.yaml" "${args[@]}" "$@"
