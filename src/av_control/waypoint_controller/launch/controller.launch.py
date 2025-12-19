#!/usr/bin/env python3
"""
Launch file for waypoint controller node
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    target_speed_arg = DeclareLaunchArgument(
        'target_speed',
        default_value='5.0',
        description='Target speed in m/s'
    )
    
    enable_dbw_arg = DeclareLaunchArgument(
        'enable_dbw',
        default_value='true',
        description='Enable DBW output'
    )
    
    # Config file path
    config_file = PathJoinSubstitution([
        FindPackageShare('waypoint_controller'),
        'config',
        'controller_params.yaml'
    ])
    
    # Controller node
    controller_node = Node(
        package='waypoint_controller',
        executable='waypoint_controller_node.py',
        name='waypoint_controller_node',
        output='screen',
        parameters=[
            config_file,
            {
                'target_speed': LaunchConfiguration('target_speed'),
                'enable_dbw': LaunchConfiguration('enable_dbw'),
            }
        ]
    )
    
    return LaunchDescription([
        target_speed_arg,
        enable_dbw_arg,
        controller_node,
    ])
