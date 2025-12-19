#!/usr/bin/env python3
"""
Launch file for YOLO detector node
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value='yolov11s.pt',
        description='Path to YOLO model'
    )
    
    confidence_arg = DeclareLaunchArgument(
        'confidence_threshold',
        default_value='0.5',
        description='Detection confidence threshold'
    )
    
    use_tensorrt_arg = DeclareLaunchArgument(
        'use_tensorrt',
        default_value='true',
        description='Use TensorRT for inference'
    )
    
    enable_tracking_arg = DeclareLaunchArgument(
        'enable_tracking',
        default_value='true',
        description='Enable object tracking'
    )
    
    use_depth_arg = DeclareLaunchArgument(
        'use_depth',
        default_value='true',
        description='Use depth for 3D position estimation'
    )
    
    # Config file path
    config_file = PathJoinSubstitution([
        FindPackageShare('yolo_detector'),
        'config',
        'detector_params.yaml'
    ])
    
    # YOLO detector node
    yolo_detector_node = Node(
        package='yolo_detector',
        executable='yolo_detector_node.py',
        name='yolo_detector_node',
        output='screen',
        parameters=[
            config_file,
            {
                'model_path': LaunchConfiguration('model_path'),
                'confidence_threshold': LaunchConfiguration('confidence_threshold'),
                'use_tensorrt': LaunchConfiguration('use_tensorrt'),
                'enable_tracking': LaunchConfiguration('enable_tracking'),
                'use_depth': LaunchConfiguration('use_depth'),
            }
        ],
        remappings=[
            ('/camera/rgb/image_raw', '/camera/rgb/image_raw'),
            ('/camera/depth/image_raw', '/camera/depth/image_raw'),
            ('/camera/rgb/camera_info', '/camera/rgb/camera_info'),
        ]
    )
    
    return LaunchDescription([
        model_path_arg,
        confidence_arg,
        use_tensorrt_arg,
        enable_tracking_arg,
        use_depth_arg,
        yolo_detector_node,
    ])
