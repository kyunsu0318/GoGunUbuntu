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

"""Offline contract tests for the K-City LiDAR point type bridge."""

from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE_ROOT / "launch" / "kcity_lidar_point_type_bridge.launch.py"
PARAMETER_FILE = PACKAGE_ROOT / "config" / "bridge.param.yaml"


def test_launch_has_safe_topic_contract():
    source = LAUNCH_FILE.read_text(encoding="utf-8")

    assert 'default_value="/lidar/points"' in source
    assert 'default_value="/kcity/lidar/points_xyzirc"' in source
    assert '("input", input_topic)' in source
    assert '("output", output_topic)' in source
    assert "/ctrl_cmd" not in source
    assert "/vehicle/command" not in source


def test_parameter_file_has_explicit_mapping_policy_and_sensor_qos():
    document = yaml.safe_load(PARAMETER_FILE.read_text(encoding="utf-8"))
    parameters = document["/**"]["ros__parameters"]

    assert parameters["input_intensity_min"] == 0.0
    assert parameters["input_intensity_max"] == 255.0
    assert parameters["out_of_range_policy"] in {"clamp", "drop"}
    assert parameters["coordinate_transform.enabled"] is True
    assert parameters["coordinate_transform.extrinsics_verified"] is True
    assert parameters["coordinate_transform.expected_input_frame"] == "/map"
    assert (
        parameters["coordinate_transform.source_coordinates_frame"]
        == "morai_lidar"
    )
    assert parameters["coordinate_transform.output_frame"] == "base_link"
    assert parameters["coordinate_transform.translation.x"] == 2.58
    assert parameters["coordinate_transform.translation.y"] == 0.0
    assert parameters["coordinate_transform.translation.z"] == 1.59
    assert parameters["coordinate_transform.rotation.x"] == 0.0
    assert parameters["coordinate_transform.rotation.y"] == 0.0
    assert parameters["coordinate_transform.rotation.z"] == 0.0
    assert parameters["coordinate_transform.rotation.w"] == 1.0
    assert parameters["qos_depth"] == 5
    assert parameters["report_every_n_messages"] > 0


def test_manifest_declares_only_required_runtime_dependencies():
    root = ET.parse(PACKAGE_ROOT / "package.xml").getroot()
    dependencies = {element.text for element in root.findall("depend")}
    runtime_dependencies = {
        element.text for element in root.findall("exec_depend")
    }

    assert dependencies == {"rclcpp", "sensor_msgs"}
    assert runtime_dependencies == {"launch", "launch_ros"}
