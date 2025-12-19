#!/usr/bin/env python3
"""
Simulation Launch File
Launches full stack with vehicle emulator
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Full bringup with simulation mode
    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('av_bringup'),
                'launch',
                'bringup.launch.py'
            ])
        ]),
        launch_arguments={
            'use_sim': 'true',
            'enable_rviz': 'true',
            'target_speed': '3.0',
        }.items()
    )
    
    return LaunchDescription([
        bringup_launch,
    ])
