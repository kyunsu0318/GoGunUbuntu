#!/usr/bin/env python3
"""Launch the remapped K-City Planning-to-Control trajectory relay."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Build a launch description without starting either existing endpoint node."""
    source_topic = LaunchConfiguration('source_topic')
    target_topic = LaunchConfiguration('target_topic')

    return LaunchDescription([
        DeclareLaunchArgument(
            'source_topic',
            default_value='/kcity_autoware/motion_trajectory',
            description='Motion Planner Trajectory output topic.',
        ),
        DeclareLaunchArgument(
            'target_topic',
            default_value='/planning/trajectory',
            description='Controller Trajectory input topic.',
        ),
        Node(
            package='kcity_planning_control_relay',
            executable='trajectory_relay',
            name='planning_to_control_trajectory_relay',
            output='screen',
            remappings=[
                ('~/input/trajectory', source_topic),
                ('~/output/trajectory', target_topic),
            ],
        ),
    ])
