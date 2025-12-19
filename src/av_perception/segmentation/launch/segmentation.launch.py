#!/usr/bin/env python3
"""
Launch file for segmentation node
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    model_type_arg = DeclareLaunchArgument(
        'model_type',
        default_value='deeplabv3',
        description='Segmentation model type'
    )
    
    input_size_arg = DeclareLaunchArgument(
        'input_size',
        default_value='512',
        description='Model input size'
    )
    
    use_tensorrt_arg = DeclareLaunchArgument(
        'use_tensorrt',
        default_value='true',
        description='Use TensorRT acceleration'
    )
    
    # Config file path
    config_file = PathJoinSubstitution([
        FindPackageShare('segmentation'),
        'config',
        'segmentation_params.yaml'
    ])
    
    # Segmentation node
    segmentation_node = Node(
        package='segmentation',
        executable='segmentation_node.py',
        name='segmentation_node',
        output='screen',
        parameters=[
            config_file,
            {
                'model_type': LaunchConfiguration('model_type'),
                'input_size': LaunchConfiguration('input_size'),
                'use_tensorrt': LaunchConfiguration('use_tensorrt'),
            }
        ],
        remappings=[
            ('/camera/rgb/image_raw', '/camera/rgb/image_raw'),
        ]
    )
    
    return LaunchDescription([
        model_type_arg,
        input_size_arg,
        use_tensorrt_arg,
        segmentation_node,
    ])
