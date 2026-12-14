"""
PlanSys2, the oracle, the action executors and the mission controller.

Robot independent: treasure_hunt_sim.launch.py and treasure_hunt_rosbot.launch.py
include it with the topics and locations of the simulation or of the ROSbot.
"""

import os
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    here = get_package_share_directory('treasure_hunter')
    oracle_pkg = get_package_share_directory('treasure_hunt')
    executor_pkg = get_package_share_directory('plansys2_executor')

    def arg(name):
        return LaunchConfiguration(name)

    def number(name):
        return ParameterValue(arg(name), value_type=float)

    def flag(name):
        return ParameterValue(arg(name), value_type=bool)

    arguments = [
        ('use_sim_time', 'false', 'true with Gazebo'),
        ('locations_file', os.path.join(oracle_pkg, 'config', 'locations.yaml'), ''),
        ('roadmap_file', '', 'extra waypoints and segments; empty: straight lines'),
        ('clues_file', os.path.join(oracle_pkg, 'config', 'clues.yaml'), 'hunt for the oracle'),
        ('domain_file', os.path.join(here, 'pddl', 'treasure_domain.pddl'), ''),
        ('odom_topic', '/odometry/filtered', ''),
        ('cmd_vel_topic', '/cmd_vel', ''),
        ('image_topic', '/camera/image', ''),
        ('image_transport', 'raw', 'raw or compressed'),
        ('scan_topic', '/scan', ''),
        ('use_scan', 'true', 'stop in front of obstacles'),
        ('scan_front_angle', '0.0', 'scan angle pointing forward (rad)'),
        ('start_yaw', '0.0', 'yaw of the robot in the start location'),
        ('sensor_timeout', '1.0', 's without odometry or camera before stopping'),
        ('max_speed', '0.4', 'm/s'),
        ('max_turn', '0.8', 'rad/s'),
        ('search_turn_speed', '0.5', 'rad/s'),
        ('min_marker_side', '12.0', 'px'),
    ]
    sim_time = {'use_sim_time': flag('use_sim_time')}

    plansys2 = Node(
        package='plansys2_bringup',
        executable='plansys2_node',
        output='screen',
        arguments=['--use-real-time', 'false', '--startup-timeout', '5'],
        parameters=[{
            'model_file': arg('domain_file'),
            'problem_file': '',
            'default_action_bt_xml_filename':
                os.path.join(executor_pkg, 'behavior_trees', 'plansys2_action_bt.xml'),
            'default_start_action_bt_xml_filename':
                os.path.join(executor_pkg, 'behavior_trees', 'plansys2_start_action_bt.xml'),
            'default_end_action_bt_xml_filename':
                os.path.join(executor_pkg, 'behavior_trees', 'plansys2_end_action_bt.xml'),
            'bt_builder_plugin': 'STNBTBuilder',
            'state_file': os.path.join(tempfile.gettempdir(), 'treasure_hunter',
                                       time.strftime('%Y%m%d_%H%M%S'), 'problem.pddl'),
            **sim_time,
        }, os.path.join(here, 'config', 'plansys2.yaml')],
    )
    oracle = Node(
        package='treasure_hunt', executable='oracle', name='oracle', output='screen',
        parameters=[arg('clues_file'), sim_time],
    )
    actions = Node(
        package='treasure_hunter', executable='hunt_actions', output='screen',
        parameters=[{
            **sim_time,
            'locations_file': arg('locations_file'),
            'roadmap_file': arg('roadmap_file'),
            'odom_topic': arg('odom_topic'),
            'cmd_vel_topic': arg('cmd_vel_topic'),
            'image_topic': arg('image_topic'),
            'image_transport': arg('image_transport'),
            'scan_topic': arg('scan_topic'),
            'use_scan': flag('use_scan'),
            'scan_front_angle': number('scan_front_angle'),
            'start_yaw': number('start_yaw'),
            'sensor_timeout': number('sensor_timeout'),
            'max_speed': number('max_speed'),
            'max_turn': number('max_turn'),
            'turn_speed': number('search_turn_speed'),
            'min_marker_side': number('min_marker_side'),
        }],
    )
    controller = Node(
        package='treasure_hunter', executable='mission_controller', output='screen',
        parameters=[{**sim_time, 'locations_file': arg('locations_file')}],
    )
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=v, description=d) for n, v, d in arguments]
        + [plansys2, oracle, actions, controller])
