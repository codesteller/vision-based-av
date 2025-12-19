#!/usr/bin/env python3
"""
Perception-only Launch File
Launches camera, detection, and segmentation
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    # Arguments
    enable_detection_arg = DeclareLaunchArgument(
        'enable_detection',
        default_value='true',
        description='Enable YOLO detection'
    )
    
    enable_segmentation_arg = DeclareLaunchArgument(
        'enable_segmentation',
        default_value='true',
        description='Enable segmentation'
    )
    
    # Camera driver
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('oak_camera_driver'),
                'launch',
                'camera.launch.py'
            ])
        ])
    )
    
    # YOLO detector
    detector_launch = TimerAction(
        period=2.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('yolo_detector'),
                        'launch',
                        'detector.launch.py'
                    ])
                ])
            ),
        ]
    )
    
    # Segmentation
    segmentation_launch = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('segmentation'),
                        'launch',
                        'segmentation.launch.py'
                    ])
                ])
            ),
        ]
    )
    
    return LaunchDescription([
        enable_detection_arg,
        enable_segmentation_arg,
        camera_launch,
        detector_launch,
        segmentation_launch,
    ])
