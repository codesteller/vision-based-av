#!/usr/bin/env python3
"""
Full AV Stack Bringup Launch File
Launches all components: perception, mapping, planning, and control
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    GroupAction,
    TimerAction
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ========== Launch Arguments ==========
    use_sim_arg = DeclareLaunchArgument(
        'use_sim',
        default_value='true',
        description='Use simulation mode'
    )
    
    enable_rviz_arg = DeclareLaunchArgument(
        'enable_rviz',
        default_value='true',
        description='Launch RViz for visualization'
    )
    
    target_speed_arg = DeclareLaunchArgument(
        'target_speed',
        default_value='5.0',
        description='Target speed in m/s'
    )
    
    # ========== Config Files ==========
    av_bringup_share = FindPackageShare('av_bringup')
    
    # ========== Perception Launch ==========
    perception_group = GroupAction([
        PushRosNamespace('perception'),
        
        # Camera driver
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('oak_camera_driver'),
                    'launch',
                    'camera.launch.py'
                ])
            ])
        ),
        
        # YOLO detector (delayed to allow camera to start)
        TimerAction(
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
        ),
        
        # Segmentation
        TimerAction(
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
        ),
    ])
    
    # ========== Mapping Launch ==========
    mapping_group = GroupAction([
        PushRosNamespace('mapping'),
        
        TimerAction(
            period=4.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([
                        PathJoinSubstitution([
                            FindPackageShare('occupancy_grid'),
                            'launch',
                            'grid.launch.py'
                        ])
                    ])
                ),
            ]
        ),
    ])
    
    # ========== Planning Launch ==========
    planning_group = GroupAction([
        PushRosNamespace('planning'),
        
        TimerAction(
            period=5.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([
                        PathJoinSubstitution([
                            FindPackageShare('rrt_planner'),
                            'launch',
                            'planner.launch.py'
                        ])
                    ])
                ),
            ]
        ),
    ])
    
    # ========== Control Launch ==========
    control_group = GroupAction([
        PushRosNamespace('control'),
        
        # DBW Interface
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('dbw_interface'),
                    'launch',
                    'dbw.launch.py'
                ])
            ]),
            launch_arguments={
                'use_mock': LaunchConfiguration('use_sim'),
                'use_emulator': LaunchConfiguration('use_sim'),
            }.items()
        ),
        
        # Waypoint Controller
        TimerAction(
            period=6.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([
                        PathJoinSubstitution([
                            FindPackageShare('waypoint_controller'),
                            'launch',
                            'controller.launch.py'
                        ])
                    ]),
                    launch_arguments={
                        'target_speed': LaunchConfiguration('target_speed'),
                    }.items()
                ),
            ]
        ),
    ])
    
    # ========== RViz ==========
    rviz_config = PathJoinSubstitution([
        av_bringup_share,
        'rviz',
        'av_stack.rviz'
    ])
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('enable_rviz'))
    )
    
    return LaunchDescription([
        # Arguments
        use_sim_arg,
        enable_rviz_arg,
        target_speed_arg,
        
        # Launch groups
        perception_group,
        mapping_group,
        planning_group,
        control_group,
        
        # RViz
        rviz_node,
    ])
