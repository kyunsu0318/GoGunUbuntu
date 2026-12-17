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

"""Launch only the strict MORAI-to-Autoware TF relay."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Create a relay-only launch description; no existing node is changed."""
    parameter_file = LaunchConfiguration("parameter_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "parameter_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("kcity_autoware_tf_relay"),
                        "config",
                        "tf_relay.param.yaml",
                    ]
                ),
            ),
            Node(
                package="kcity_autoware_tf_relay",
                executable="tf_relay_node",
                name="kcity_autoware_tf_relay",
                output="screen",
                parameters=[parameter_file],
            ),
        ]
    )
