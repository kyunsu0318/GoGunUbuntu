from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gogun_obstacle_demo',
            executable='detector',
            name='obstacle_detector',
            output='screen'
        ),

        Node(
            package='gogun_obstacle_demo',
            executable='planner',
            name='avoidance_planner',
            output='screen'
        ),

        Node(
            package='gogun_obstacle_demo',
            executable='controller',
            name='path_controller',
            output='screen'
        ),
    ])
