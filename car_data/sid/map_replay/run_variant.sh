#!/bin/bash
# usage: run_variant.sh <name> <bagdir> <json-overrides> <domain_id> [rate] [node]

NAME=$1; BAG=$2; OVR=$3; DOM=$4; RATE=${5:-1.0}; NODE=${6:-async_slam_toolbox_node}
D=$HOME/ece484/car_data/sid/map_replay/$NAME; mkdir -p $D; cd $D
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=$DOM ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 ../mkparams.py $D/slam_params.yaml "$OVR"
/opt/ros/jazzy/lib/slam_toolbox/$NODE --ros-args --params-file $D/slam_params.yaml -p use_sim_time:=true > slam.log 2>&1 &
SP=$!
/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher --x 0.27 --z 0.11 --frame-id base_link --child-frame-id laser --ros-args -p use_sim_time:=true > stf.log 2>&1 &
TP=$!
sleep 3
ros2 lifecycle set /slam_toolbox configure > lc.log 2>&1
ros2 lifecycle set /slam_toolbox activate >> lc.log 2>&1
ros2 bag record -o $D/slam_out -s mcap --use-sim-time /tf /pose /map_metadata > rec.log 2>&1 &
RP=$!
sleep 4
ros2 bag play $BAG --clock 100 --rate $RATE --topics /scan /tf /tf_static /odom > play.log 2>&1
sleep 8
ros2 run nav2_map_server map_saver_cli -f $D/map --ros-args -p use_sim_time:=true -p save_map_timeout:=20.0 > saver.log 2>&1
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$D/map'}" > ser.log 2>&1
kill -INT $RP; sleep 3; kill $SP $TP; pkill -P $SP; pkill -P $TP; sleep 1; pkill -9 -P $RP; wait
echo "done $NAME"; ls $D
