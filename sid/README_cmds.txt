# Sid's car-day commands (car3, ROS_DOMAIN_ID=53). Every new terminal:
source /opt/ros/jazzy/setup.bash && source ~/f1tenth_ws/install/setup.bash

# 1) Teleop + VESC + lidar (urg_node) + base_link->laser static TF, with odom->base_link TF ON:
#    (hold the deadman on the joystick to drive)
ros2 launch f1tenth_stack bringup_launch.py vesc_config:=$HOME/sid/vesc_car.yaml

# 1b) ONLY if you use f1tenth_control's teleop instead (it has NO lidar), start the lidar separately:
#    ros2 launch f1tenth_control teleop.launch.py vesc_config:=$HOME/sid/vesc_car.yaml
#    ros2 run urg_node urg_node_driver --ros-args --params-file ~/f1tenth_ws/install/f1tenth_stack/share/f1tenth_stack/config/sensors.yaml
#    ros2 run tf2_ros static_transform_publisher --x 0.27 --z 0.11 --frame-id base_link --child-frame-id laser

# Checks:
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_link

# 2) Record a bag (Ctrl-C to stop):
ros2 bag record -o ~/sid/bags/run_$(date +%H%M%S) /scan /odom /tf /tf_static /sensors/core /joy

# 3) SLAM (mapping) with Sid's params:
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$HOME/sid/slam_car.yaml use_sim_time:=false

# 4) Save the map, both formats (while SLAM is still running):
ros2 run nav2_map_server map_saver_cli -f ~/sid/maps/track
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/orin/sid/maps/track'}"
ls -l ~/sid/maps

# Not installed yet (needed for AMCL localization later) -- paste once:
# sudo apt update && sudo apt install -y ros-jazzy-nav2-amcl ros-jazzy-nav2-lifecycle-manager
