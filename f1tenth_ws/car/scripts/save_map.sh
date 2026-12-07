#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
name=${1:-track}
[[ $name =~ ^[[:alnum:]_-]+$ ]] || { echo "Invalid map name." >&2; exit 1; }
setup_ros || exit 1
ros2 run nav2_map_server map_saver_cli -f "$MAPS/$name" --ros-args -p save_map_timeout:=20.0 &&
  ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '$MAPS/$name'}"
