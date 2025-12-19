#!/usr/bin/env python3
"""
Launch file for occupancy grid node
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    resolution_arg = DeclareLaunchArgument(
        'resolution',
        default_value='0.1',
        description='Grid resolution in meters'
    )
    
    max_range_arg = DeclareLaunchArgument(
        'max_range',
        default_value='10.0',
        description='Maximum range to consider'
    )
    
    # Config file path
    config_file = PathJoinSubstitution([
        FindPackageShare('occupancy_grid'),
        'config',
        'grid_params.yaml'
    ])
    
    # Occupancy grid node
    grid_node = Node(
        package='occupancy_grid',
        executable='occupancy_grid_node.py',
        name='occupancy_grid_node',
        output='screen',
        parameters=[
            config_file,
            {
                'resolution': LaunchConfiguration('resolution'),
                'max_range': LaunchConfiguration('max_range'),
            }
        ]
    )
    
    return LaunchDescription([
        resolution_arg,
        max_range_arg,
        grid_node,
    ])
