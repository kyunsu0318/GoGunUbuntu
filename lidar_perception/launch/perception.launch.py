# SPDX-License-Identifier: Apache-2.0
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('kcity_lidar_perception')
    perception = Node(
        package='kcity_lidar_perception', executable='perception_node',
        namespace='/kcity/lidar_perception', name='perception', output='screen',
        parameters=[LaunchConfiguration('params_file')],
        remappings=[('input', LaunchConfiguration('input_topic'))],
    )
    return LaunchDescription([
        DeclareLaunchArgument('input_topic', default_value='/lidar/points'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            share, 'config', 'porter2.param.yaml'])),
        DeclareLaunchArgument('rviz', default_value='false'),
        RegisterEventHandler(OnProcessExit(
            target_action=perception,
            on_exit=[EmitEvent(event=Shutdown(reason='LiDAR perception exited'))],
        )),
        perception,
        Node(
            condition=IfCondition(LaunchConfiguration('rviz')),
            package='rviz2', executable='rviz2', name='kcity_lidar_rviz',
            arguments=['-d', PathJoinSubstitution([share, 'rviz', 'perception.rviz'])],
            output='screen',
        ),
    ])
