#!/usr/bin/env python3
"""
Launch file for DBW interface
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    use_mock_arg = DeclareLaunchArgument(
        'use_mock',
        default_value='true',
        description='Use mock CAN bus'
    )
    
    use_emulator_arg = DeclareLaunchArgument(
        'use_emulator',
        default_value='true',
        description='Launch vehicle emulator'
    )
    
    # Config file path
    config_file = PathJoinSubstitution([
        FindPackageShare('dbw_interface'),
        'config',
        'dbw_params.yaml'
    ])
    
    # DBW Bridge node
    bridge_node = Node(
        package='dbw_interface',
        executable='dbw_bridge_node.py',
        name='dbw_bridge_node',
        output='screen',
        parameters=[
            config_file,
            {'use_mock': LaunchConfiguration('use_mock')}
        ]
    )
    
    # Vehicle emulator node
    emulator_node = Node(
        package='dbw_interface',
        executable='dbw_emulator_node.py',
        name='dbw_emulator_node',
        output='screen',
        parameters=[config_file],
        condition=IfCondition(LaunchConfiguration('use_emulator'))
    )
    
    return LaunchDescription([
        use_mock_arg,
        use_emulator_arg,
        bridge_node,
        emulator_node,
    ])
