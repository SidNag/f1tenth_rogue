#!/bin/bash
# usage: replay_test.sh <name> <bag offset s> <duration s> <launch args...>
S=/tmp/claude-1000/-home-sid2404-ece484/f167714c-fcc6-5337-b475-4ec162be0ee6/scratchpad
NAME=$1 OFF=$2 DUR=$3; shift 3
source /opt/ros/jazzy/setup.bash; source $S/ws/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
rm -rf $S/$NAME; mkdir -p $S/logs
ros2 launch ece484_racing car_pp.launch.py use_sim_time:=true map:=$S/fake/track_fixed.yaml waypoint_file:=$S/fake/car_track_fixed.csv "$@" > $S/logs/$NAME.launch.log 2>&1 &
LP=$!
ros2 topic pub -r 20 /joy sensor_msgs/msg/Joy "{buttons: [0,0,0,0,0,1,0,0,0,0,0]}" > /dev/null 2>&1 &
JP=$!
/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher --x 0.27 --z 0.11 --frame-id base_link --child-frame-id laser > /dev/null 2>&1 &
TP=$!
sleep 6
ros2 bag record -o $S/$NAME -s sqlite3 --use-sim-time /amcl_pose /drive /tf > $S/logs/$NAME.rec.log 2>&1 &
RP=$!
sleep 2
timeout $((DUR+5)) ros2 bag play ~/ece484/car_data/sid/map_replay/map_1351_fixodom_v2 --clock 100 --start-offset $OFF --playback-duration $DUR --topics /scan /tf /tf_static /odom > $S/logs/$NAME.play.log 2>&1
sleep 2
kill -INT $RP $JP; for k in $(seq 20); do kill -0 $RP 2>/dev/null || break; sleep 0.5; done; kill -INT $LP; sleep 5; pkill -9 -f "ece484_racing/pure_pursuit|lib/nav2_amcl/amcl|lib/nav2_map_server/map_server|lib/nav2_lifecycle_manager/lifecycle_manager"; kill -9 $LP $JP $RP $TP 2>/dev/null
echo done $NAME
