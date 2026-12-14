"""The hunt on a real ROSbot, with printed markers placed in the lab."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    here = get_package_share_directory('treasure_hunter')
    robot = LaunchConfiguration('robot')
    hunt = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(here, 'launch', 'hunt.launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            'locations_file': LaunchConfiguration('locations_file'),
            'roadmap_file': '',
            'odom_topic': ['/', robot, '/odometry/filtered'],
            'cmd_vel_topic': ['/', robot, '/cmd_vel'],
            'image_topic': ['/', robot, '/camera/rgb/image_raw'],
            'image_transport': LaunchConfiguration('image_transport'),
            'scan_topic': ['/', robot, '/scan'],
            'scan_front_angle': '3.14159',   # the ROSbot laser frame is turned by 180 deg
            'max_speed': '0.2',
            'max_turn': '0.6',
            'search_turn_speed': '0.35',
            'min_marker_side': '10.0',       # 320x240 camera
            # odometry comes at 5 Hz and over Wi-Fi gaps of 1-2 s happen
            'sensor_timeout': '2.0',
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='rosbot_1',
                              description='rosbot_1, rosbot_2 or rosbot_3'),
        DeclareLaunchArgument('locations_file',
                              default_value=os.path.join(here, 'config', 'lab_locations.yaml')),
        DeclareLaunchArgument('image_transport', default_value='raw',
                              description='compressed saves Wi-Fi bandwidth'),
        hunt,
    ])
