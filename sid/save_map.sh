#!/bin/bash
source /opt/ros/jazzy/setup.bash; source ~/f1tenth_ws/install/setup.bash
NAME=${1:-track}
ros2 run nav2_map_server map_saver_cli -f ~/sid/maps/$NAME --ros-args -p save_map_timeout:=20.0
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/orin/sid/maps/$NAME'}"
ls -l ~/sid/maps
