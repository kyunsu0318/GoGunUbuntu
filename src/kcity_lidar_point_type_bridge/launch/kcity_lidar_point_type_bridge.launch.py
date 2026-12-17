# Copyright 2026 K-City Autoware Project
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Launch the isolated MORAI XYZI to Autoware PointXYZIRC bridge."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    """Create the bridge launch description without starting other nodes."""
    parameter_file = LaunchConfiguration("parameter_file")
    input_topic = LaunchConfiguration("input_topic")
    output_topic = LaunchConfiguration("output_topic")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "parameter_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("kcity_lidar_point_type_bridge"),
                        "config",
                        "bridge.param.yaml",
                    ]
                ),
            ),
            DeclareLaunchArgument(
                "input_topic",
                default_value="/lidar/points",
            ),
            DeclareLaunchArgument(
                "output_topic",
                default_value="/kcity/lidar/points_xyzirc",
            ),
            Node(
                package="kcity_lidar_point_type_bridge",
                executable="lidar_point_type_bridge_node",
                name="kcity_lidar_point_type_bridge",
                output="screen",
                parameters=[parameter_file],
                remappings=[
                    ("input", input_topic),
                    ("output", output_topic),
                ],
            ),
        ]
    )
