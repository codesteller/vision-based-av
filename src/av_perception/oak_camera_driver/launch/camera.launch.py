#!/usr/bin/env python3
"""
Launch file for OAK-D Lite camera node
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    fps_arg = DeclareLaunchArgument(
        'fps',
        default_value='30',
        description='Camera frame rate'
    )
    
    enable_rgb_arg = DeclareLaunchArgument(
        'enable_rgb',
        default_value='true',
        description='Enable RGB camera'
    )
    
    enable_depth_arg = DeclareLaunchArgument(
        'enable_depth',
        default_value='true',
        description='Enable depth camera'
    )
    
    enable_imu_arg = DeclareLaunchArgument(
        'enable_imu',
        default_value='true',
        description='Enable IMU'
    )
    
    depth_align_arg = DeclareLaunchArgument(
        'depth_align',
        default_value='true',
        description='Align depth to RGB'
    )
    
    use_rgbd_sync_arg = DeclareLaunchArgument(
        'use_rgbd_sync',
        default_value='false',
        description='Use hardware synchronized RGB-D node'
    )
    
    # Config file path
    config_file = PathJoinSubstitution([
        FindPackageShare('oak_camera_driver'),
        'config',
        'camera_params.yaml'
    ])
    
    # Standard camera node
    oak_camera_node = Node(
        package='oak_camera_driver',
        executable='oak_camera_node.py',
        name='oak_camera_node',
        output='screen',
        parameters=[
            config_file,
            {
                'fps': LaunchConfiguration('fps'),
                'enable_rgb': LaunchConfiguration('enable_rgb'),
                'enable_depth': LaunchConfiguration('enable_depth'),
                'enable_imu': LaunchConfiguration('enable_imu'),
                'depth_align': LaunchConfiguration('depth_align'),
            }
        ],
        remappings=[
            # Add any topic remappings here
        ]
    )
    
    return LaunchDescription([
        fps_arg,
        enable_rgb_arg,
        enable_depth_arg,
        enable_imu_arg,
        depth_align_arg,
        use_rgbd_sync_arg,
        oak_camera_node,
    ])
