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

"""Offline safety and launch contract tests for the isolated TF relay."""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
NODE_SOURCE = PACKAGE_ROOT / "src" / "tf_relay_node.cpp"
RELAY_LAUNCH = PACKAGE_ROOT / "launch" / "kcity_autoware_tf_relay.launch.py"
WRAPPER_LAUNCH = PACKAGE_ROOT / "launch" / "autoware_tf_remap_wrapper.launch.py"
PARAMETER_FILE = PACKAGE_ROOT / "config" / "tf_relay.param.yaml"


def _load_wrapper_module():
    spec = importlib.util.spec_from_file_location("autoware_tf_wrapper", WRAPPER_LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_parameter_file_has_fail_closed_freshness_and_quaternion_limits():
    document = yaml.safe_load(PARAMETER_FILE.read_text(encoding="utf-8"))
    parameters = document["/**"]["ros__parameters"]

    assert parameters["valid_transform_timeout_sec"] > 0.0
    assert parameters["startup_grace_period_sec"] >= 0.0
    assert parameters["diagnostic_period_sec"] > 0.0
    assert 0.0 <= parameters["quaternion_norm_tolerance"] < 1.0


def test_node_uses_installed_tf2_qos_and_fixed_isolated_topics():
    source = NODE_SOURCE.read_text(encoding="utf-8")

    assert 'constexpr char kInputTopic[] = "/tf"' in source
    assert 'constexpr char kOutputTopic[] = "/kcity/autoware/tf"' in source
    assert "tf2_ros::DynamicListenerQoS()" in source
    assert "tf2_ros::DynamicBroadcasterQoS()" in source
    assert "subscription_options.ignore_local_publications = true" in source
    assert "validate_relay_topics(input_topic, output_topic)" in source
    assert "DiagnosticStatus::ERROR" in source
    assert 'create_publisher<tf2_msgs::msg::TFMessage>(\n      kOutputTopic' in source
    assert 'create_publisher<tf2_msgs::msg::TFMessage>(\n      kInputTopic' not in source


def test_relay_only_launch_does_not_start_or_change_other_systems():
    source = RELAY_LAUNCH.read_text(encoding="utf-8")

    assert source.count("Node(") == 1
    assert 'package="kcity_autoware_tf_relay"' in source
    assert "/ctrl_cmd" not in source
    assert "morai" not in source.lower().replace("morai-to-autoware", "")


def test_wrapper_scopes_both_tf_remaps_away_from_relay():
    source = WRAPPER_LAUNCH.read_text(encoding="utf-8")

    assert 'SetRemap(src="/tf", dst=AUTOWARE_TF_TOPIC)' in source
    assert 'SetRemap(src="/tf_static", dst=AUTOWARE_TF_STATIC_TOPIC)' in source
    assert 'AUTOWARE_TF_TOPIC = "/kcity/autoware/tf"' in source
    assert 'AUTOWARE_TF_STATIC_TOPIC = "/kcity/autoware/tf_static"' in source
    assert "scoped=True" in source
    assert "return [relay, isolated_autoware]" in source
    assert source.index("relay = Node(") < source.index("isolated_autoware = GroupAction(")


def test_wrapper_blocks_until_duplicate_tf_publisher_is_explicitly_disabled(tmp_path):
    wrapper = _load_wrapper_module()
    included_launch = tmp_path / "autoware.launch.xml"
    included_launch.write_text("<launch></launch>\n", encoding="utf-8")

    with pytest.raises(RuntimeError, match="blocked"):
        wrapper._validate_wrapper_inputs(str(included_launch), "false", "{}")

    launch_file, arguments = wrapper._validate_wrapper_inputs(
        str(included_launch),
        "true",
        '{"map_path": "/tmp/read_only_map"}',
    )
    assert launch_file == str(included_launch)
    assert arguments == {"map_path": "/tmp/read_only_map"}


def test_wrapper_rejects_unsafe_or_ambiguous_include_inputs(tmp_path):
    wrapper = _load_wrapper_module()
    included_launch = tmp_path / "autoware.launch.xml"
    included_launch.write_text("<launch></launch>\n", encoding="utf-8")

    with pytest.raises(RuntimeError, match="absolute path"):
        wrapper._validate_wrapper_inputs("relative.launch.xml", "true", "{}")
    with pytest.raises(RuntimeError, match="does not exist"):
        wrapper._validate_wrapper_inputs("/tmp/does-not-exist.launch.xml", "true", "{}")
    with pytest.raises(RuntimeError, match="JSON object"):
        wrapper._validate_wrapper_inputs(str(included_launch), "true", "[]")
    with pytest.raises(RuntimeError, match="keys and values"):
        wrapper._validate_wrapper_inputs(str(included_launch), "true", '{"count": 1}')


def test_manifest_declares_required_runtime_and_test_dependencies():
    root = ET.parse(PACKAGE_ROOT / "package.xml").getroot()
    dependencies = {element.text for element in root.findall("depend")}
    runtime_dependencies = {element.text for element in root.findall("exec_depend")}
    test_dependencies = {element.text for element in root.findall("test_depend")}

    assert dependencies == {
        "diagnostic_msgs",
        "geometry_msgs",
        "rclcpp",
        "tf2_msgs",
        "tf2_ros",
    }
    assert runtime_dependencies == {"launch", "launch_ros"}
    assert {
        "ament_cmake_gtest",
        "ament_cmake_pytest",
        "python3-pytest",
        "python3-yaml",
    } <= test_dependencies
