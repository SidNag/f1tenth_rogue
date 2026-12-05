"""Localization nodes shared by car_pp.launch.py and raceline_tracker's car_rt.launch.py.

localizer:=scan (default)  map_server + scan_localizer (lidar-first, see scan_localizer.py)
localizer:=amcl            map_server + AMCL (config/amcl_car.yaml), the previous setup
Both publish TF map -> odom; the controllers read map -> base_link either way.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch.substitutions import PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def localization_args():
    return [DeclareLaunchArgument('localizer', default_value='scan', choices=['scan', 'amcl'],
                                  description='scan = scan-to-map localizer, amcl = nav2 AMCL')]


def localization_nodes():
    """Needs launch arguments map, x, y, yaw, use_sim_time and localizer."""
    share = get_package_share_directory('ece484_racing')
    amcl_params = os.path.join(share, 'config', 'amcl_car.yaml')
    loc_params = os.path.join(share, 'config', 'scan_localizer_car.yaml')
    f = lambda name: ParameterValue(LC(name), value_type=float)  # noqa: E731
    sim = {'use_sim_time': ParameterValue(LC('use_sim_time'), value_type=bool)}
    is_amcl = IfCondition(PythonExpression(["'", LC('localizer'), "' == 'amcl'"]))
    is_scan = IfCondition(PythonExpression(["'", LC('localizer'), "' == 'scan'"]))
    pose = {'initial_pose.x': f('x'), 'initial_pose.y': f('y'), 'initial_pose.yaw': f('yaw')}
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[amcl_params, sim, {'yaml_filename': LC('map')}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', condition=is_amcl,
             parameters=[amcl_params, sim, pose]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen', condition=is_amcl,
             parameters=[amcl_params, sim]),
        Node(package='ece484_racing', executable='scan_localizer', name='scan_localizer',
             output='screen', condition=is_scan,
             parameters=[loc_params, sim, pose, {'map_yaml': LC('map')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen', condition=is_scan,
             parameters=[amcl_params, sim, {'node_names': ['map_server']}]),
    ]
