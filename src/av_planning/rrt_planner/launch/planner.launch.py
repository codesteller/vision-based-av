#!/usr/bin/env python3
"""
Launch file for RRT* planner node
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    max_time_arg = DeclareLaunchArgument(
        'max_planning_time',
        default_value='0.5',
        description='Maximum planning time in seconds'
    )
    
    replan_rate_arg = DeclareLaunchArgument(
        'replan_rate',
        default_value='5.0',
        description='Replanning rate in Hz'
    )
    
    publish_tree_arg = DeclareLaunchArgument(
        'publish_tree',
        default_value='false',
        description='Publish RRT tree for debugging'
    )
    
    # Config file path
    config_file = PathJoinSubstitution([
        FindPackageShare('rrt_planner'),
        'config',
        'planner_params.yaml'
    ])
    
    # RRT Planner node
    planner_node = Node(
        package='rrt_planner',
        executable='rrt_planner_node.py',
        name='rrt_planner_node',
        output='screen',
        parameters=[
            config_file,
            {
                'max_planning_time': LaunchConfiguration('max_planning_time'),
                'replan_rate': LaunchConfiguration('replan_rate'),
                'publish_tree': LaunchConfiguration('publish_tree'),
            }
        ]
    )
    
    return LaunchDescription([
        max_time_arg,
        replan_rate_arg,
        publish_tree_arg,
        planner_node,
    ])
