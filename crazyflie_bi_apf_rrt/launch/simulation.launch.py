"""Start a complete simulated obstacle mission.

The default is the three-vehicle avoidance demo.  Select any of the four
installed executables and pass the matching mission/fleet YAML when changing
mode.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('crazyflie_bi_apf_rrt')
    crazyflie_share = get_package_share_directory('crazyflie')
    default_fleet = os.path.join(
        package_share, 'config', 'crazyflies_sim_multi.yaml')
    default_mission = os.path.join(
        package_share, 'config', 'mission_sim_multi.yaml')
    default_rviz_config = os.path.join(
        package_share, 'config', 'bi_apf_rrt.rviz')

    executable = LaunchConfiguration('executable')
    fleet_config = LaunchConfiguration('crazyflies_yaml_file')
    mission_config = LaunchConfiguration('mission_config_file')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config_file')

    server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(crazyflie_share, 'launch', 'launch.py')),
        launch_arguments={
            'backend': 'sim',
            'crazyflies_yaml_file': fleet_config,
            'mocap': 'False',
            'teleop': 'False',
            'rviz': rviz,
            'rviz_config_file': rviz_config,
        }.items(),
    )
    mission = Node(
        package='crazyflie_bi_apf_rrt',
        executable=executable,
        name='obstacle_mission',
        output='screen',
        parameters=[{
            'config_file': mission_config,
            'use_sim_time': True,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('executable', default_value='avoid_multi'),
        DeclareLaunchArgument(
            'crazyflies_yaml_file', default_value=default_fleet),
        DeclareLaunchArgument(
            'mission_config_file', default_value=default_mission),
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument(
            'rviz_config_file', default_value=default_rviz_config),
        server,
        mission,
    ])
