#!/bin/bash
# Start bringup (slow joystick) + bag + slam_toolbox as detached background jobs.
# Logs: ~/sid/logs/*.log   PIDs: ~/sid/run/*.pid   Stop with ~/sid/stop_mapping.sh
source /opt/ros/jazzy/setup.bash; source ~/f1tenth_ws/install/setup.bash
mkdir -p ~/sid/run ~/sid/logs ~/sid/bags ~/sid/maps
start() { # name, command...
  local name=$1; shift
  setsid bash -c "source /opt/ros/jazzy/setup.bash; source ~/f1tenth_ws/install/setup.bash; exec $*" < /dev/null > ~/sid/logs/$name.log 2>&1 &
  echo $! > ~/sid/run/$name.pid; echo "started $name (pid $!)"
}
start bringup ros2 launch f1tenth_stack bringup_launch.py vesc_config:=$HOME/sid/vesc_car.yaml joy_config:=$HOME/sid/joy_slow.yaml
sleep 8
start bag ros2 bag record -o $HOME/sid/bags/map_$(date +%H%M) /scan /odom /tf /tf_static /sensors/core /joy
start slam ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$HOME/sid/slam_car.yaml use_sim_time:=false
