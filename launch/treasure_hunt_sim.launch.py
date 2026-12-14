"""Everything for the simulation: erl1 treasure_world, lidar bridge and the hunt."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    here = get_package_share_directory('treasure_hunter')
    erl1 = get_package_share_directory('erl1')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(erl1, 'launch', 'spawn_assignment2.launch.py')),
        launch_arguments={'rviz': LaunchConfiguration('rviz')}.items(),
    )
    # spawn_assignment2.launch.py leaves the lidar out of its bridge
    scan_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='scan_bridge',
        arguments=['/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    hunt = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(here, 'launch', 'hunt.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'roadmap_file': os.path.join(here, 'config', 'treasure_world_roadmap.yaml'),
            'clues_file': LaunchConfiguration('clues_file'),
        }.items(),
    )
    oracle_pkg = get_package_share_directory('treasure_hunt')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('clues_file',
                              default_value=os.path.join(oracle_pkg, 'config', 'clues.yaml')),
        simulation,
        scan_bridge,
        hunt,
    ])
