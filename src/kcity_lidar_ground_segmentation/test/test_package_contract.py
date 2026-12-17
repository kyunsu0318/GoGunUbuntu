"""Offline contract checks for the ground segmentation launch package."""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_FILE = (
    PACKAGE_ROOT / "launch" / "kcity_lidar_ground_segmentation.launch.py"
)
PARAMETER_FILE = PACKAGE_ROOT / "config" / "scan_ground_filter.param.yaml"


def _load_launch_module():
    spec = importlib.util.spec_from_file_location(
        "kcity_ground_launch", LAUNCH_FILE
    )
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_launch_declares_expected_interface():
    description = _load_launch_module().generate_launch_description()
    arguments = {
        entity.name
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }

    assert arguments == {
        "input_topic",
        "output_topic",
        "parameter_file",
        "vehicle_info_param_file",
    }
    assert sum(
        isinstance(entity, IncludeLaunchDescription)
        for entity in description.entities
    ) == 1


def test_launch_source_contains_safe_topic_contract():
    source = LAUNCH_FILE.read_text(encoding="utf-8")

    assert 'default_value="/lidar/points"' in source
    expected_output = (
        'default_value="/perception/obstacle_segmentation/pointcloud"'
    )
    assert expected_output in source
    assert 'FindPackageShare("autoware_ground_segmentation")' in source
    assert '"scan_ground_filter.launch.xml"' in source
    assert "/ctrl_cmd" not in source
    assert "/vehicle/command" not in source


def test_parameter_file_has_required_scan_filter_parameters():
    document = yaml.safe_load(PARAMETER_FILE.read_text(encoding="utf-8"))
    parameters = document["/**"]["ros__parameters"]

    assert parameters["input_frame"] == "base_link"
    assert parameters["output_frame"] == "base_link"
    assert parameters["use_indices"] is False

    required_scan_parameters = {
        "elevation_grid_mode",
        "radial_divider_angle_deg",
        "global_slope_max_angle_deg",
        "local_slope_max_angle_deg",
        "split_points_distance_tolerance",
        "use_virtual_ground_point",
        "split_height_distance",
        "use_recheck_ground_cluster",
        "recheck_start_distance",
        "use_lowest_point",
        "detection_range_z_max",
        "low_priority_region_x",
        "center_pcl_shift",
        "non_ground_height_threshold",
        "grid_size_m",
        "gnd_grid_buffer_size",
        "publish_processing_time_detail",
    }
    assert required_scan_parameters <= parameters.keys()


def test_manifest_declares_runtime_dependencies():
    root = ET.parse(PACKAGE_ROOT / "package.xml").getroot()
    runtime_dependencies = {
        element.text for element in root.findall("exec_depend")
    }

    assert "autoware_ground_segmentation" in runtime_dependencies
    assert "autoware_sample_vehicle_description" in runtime_dependencies
    assert "launch" in runtime_dependencies
    assert "launch_ros" in runtime_dependencies
