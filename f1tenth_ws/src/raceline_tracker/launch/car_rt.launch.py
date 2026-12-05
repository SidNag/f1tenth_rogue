"""Real car: AMCL localization on the track map + raceline tracker (curvature + feedback).

Mirrors ece484_racing/car_pp.launch.py (same map_server/AMCL/lifecycle nodes and the same
amcl_car.yaml from ece484_racing), with raceline_tracker in place of pure_pursuit.
Bringup (VESC, lidar, joy, mux, odom TF) must already be running.

  ros2 launch raceline_tracker car_rt.launch.py [map:=/abs/map.yaml] [waypoint_file:=/abs/raceline_tum.csv]
        [x:=0.0 y:=0.0 yaw:=0.0] [speed:=1.0 use_csv_speed:=true speed_scale:=1.0]
        [k_cte:=1.0 k_heading:=0.6 ff_preview:=0.1] [rt:=true] [drive_topic:=/drive]

rt:=false starts localization only. drive_topic:=/rt_dryrun/drive for a no-drive test.
The tracker only drives while RB (button 5) is held; it publishes speed 0 otherwise.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    amcl_params = os.path.join(get_package_share_directory('ece484_racing'), 'config', 'amcl_car.yaml')
    rt_params = os.path.join(get_package_share_directory('raceline_tracker'), 'config', 'rt_car.yaml')
    car_root = Path(os.environ.get('F1TENTH_CAR_DIR', Path.home() / 'f1tenth_rogue' / 'f1tenth_ws' / 'car'))
    raceline = car_root.parent.parent / 'raceline_planner' / 'examples' / 'track_v2' / 'track_v2_raceline_tum.csv'
    f = lambda name: ParameterValue(LC(name), value_type=float)  # noqa: E731
    b = lambda name: ParameterValue(LC(name), value_type=bool)  # noqa: E731

    args = [
        DeclareLaunchArgument('map', default_value=str(car_root / 'maps' / 'track_v2.yaml')),
        DeclareLaunchArgument('waypoint_file', default_value=str(raceline)),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('speed', default_value='1.0'),
        DeclareLaunchArgument('use_csv_speed', default_value='true'),
        DeclareLaunchArgument('speed_scale', default_value='1.0'),
        DeclareLaunchArgument('k_cte', default_value='1.0'),
        DeclareLaunchArgument('k_heading', default_value='0.6'),
        DeclareLaunchArgument('ff_preview', default_value='0.1'),
        DeclareLaunchArgument('rt', default_value='true', description='start the raceline tracker'),
        DeclareLaunchArgument('drive_topic', default_value='/drive',
                              description='e.g. /rt_dryrun/drive for a no-drive test'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true only for bag replay tests on the laptop'),
    ]
    sim = {'use_sim_time': b('use_sim_time')}
    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server', output='screen',
        parameters=[amcl_params, sim, {'yaml_filename': LC('map')}])
    amcl = Node(
        package='nav2_amcl', executable='amcl', name='amcl', output='screen',
        parameters=[amcl_params, sim, {'initial_pose.x': f('x'), 'initial_pose.y': f('y'),
                                       'initial_pose.yaw': f('yaw')}])
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization', output='screen', parameters=[amcl_params, sim])
    tracker = Node(
        package='raceline_tracker', executable='raceline_tracker', name='raceline_tracker',
        output='screen', condition=IfCondition(LC('rt')),
        parameters=[rt_params, sim, {
            'waypoint_file': LC('waypoint_file'),
            'drive_topic': LC('drive_topic'),
            'speed': f('speed'),
            'use_csv_speed': b('use_csv_speed'),
            'speed_scale': f('speed_scale'),
            'k_cte': f('k_cte'),
            'k_heading': f('k_heading'),
            'ff_preview': f('ff_preview'),
        }])
    return LaunchDescription(args + [map_server, amcl, lifecycle, tracker])
