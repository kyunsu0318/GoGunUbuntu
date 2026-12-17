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

"""Launch the relay and an explicitly approved Autoware launch in an isolated TF scope."""

import json
import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare


AUTOWARE_TF_TOPIC = "/kcity/autoware/tf"
AUTOWARE_TF_STATIC_TOPIC = "/kcity/autoware/tf_static"


def _as_bool(value):
    normalized = value.strip().lower()
    if normalized in {"1", "true", "yes", "on"}:
        return True
    if normalized in {"0", "false", "no", "off"}:
        return False
    raise RuntimeError(f"invalid boolean value: {value!r}")


def _validate_wrapper_inputs(launch_file, publisher_disabled, launch_arguments):
    launch_file = launch_file.strip()
    if not launch_file or not os.path.isabs(launch_file):
        raise RuntimeError("autoware_launch_file must be an absolute path")
    if not os.path.isfile(launch_file):
        raise RuntimeError(f"Autoware launch file does not exist: {launch_file}")
    if os.path.realpath(launch_file) == os.path.realpath(__file__):
        raise RuntimeError("the TF wrapper cannot include itself")
    if not _as_bool(publisher_disabled):
        raise RuntimeError(
            "blocked: first disable every Autoware map -> base_link TF publisher, "
            "verify /tf publishers, then set "
            "autoware_map_to_base_link_publisher_disabled:=true"
        )

    try:
        parsed_arguments = json.loads(launch_arguments)
    except json.JSONDecodeError as error:
        raise RuntimeError("autoware_launch_arguments must be a JSON object") from error
    if not isinstance(parsed_arguments, dict):
        raise RuntimeError("autoware_launch_arguments must be a JSON object")
    if not all(isinstance(key, str) and isinstance(value, str)
               for key, value in parsed_arguments.items()):
        raise RuntimeError("all Autoware launch argument keys and values must be strings")
    return launch_file, parsed_arguments


def _validated_launch_actions(context):
    launch_file, launch_arguments = _validate_wrapper_inputs(
        LaunchConfiguration("autoware_launch_file").perform(context),
        LaunchConfiguration(
            "autoware_map_to_base_link_publisher_disabled"
        ).perform(context),
        LaunchConfiguration("autoware_launch_arguments").perform(context),
    )
    parameter_file = LaunchConfiguration("parameter_file").perform(context)

    # The relay remains outside the scoped remap group so it can only read raw /tf.
    relay = Node(
        package="kcity_autoware_tf_relay",
        executable="tf_relay_node",
        name="kcity_autoware_tf_relay",
        output="screen",
        parameters=[parameter_file],
    )
    isolated_autoware = GroupAction(
        scoped=True,
        actions=[
            SetRemap(src="/tf", dst=AUTOWARE_TF_TOPIC),
            SetRemap(src="/tf_static", dst=AUTOWARE_TF_STATIC_TOPIC),
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(launch_file),
                launch_arguments=launch_arguments.items(),
            ),
        ],
    )
    return [relay, isolated_autoware]


def generate_launch_description():
    """Validate the authority contract before creating either relay or Autoware actions."""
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
                description="Absolute path to the TF relay parameter file",
            ),
            DeclareLaunchArgument(
                "autoware_launch_file",
                description="Absolute path to the Autoware launch file to include",
            ),
            DeclareLaunchArgument(
                "autoware_launch_arguments",
                default_value="{}",
                description="JSON object containing string-valued Autoware launch arguments",
            ),
            DeclareLaunchArgument(
                "autoware_map_to_base_link_publisher_disabled",
                default_value="false",
                description=(
                    "Explicit acknowledgement that Autoware will not publish map -> base_link"
                ),
            ),
            OpaqueFunction(function=_validated_launch_actions),
        ]
    )
