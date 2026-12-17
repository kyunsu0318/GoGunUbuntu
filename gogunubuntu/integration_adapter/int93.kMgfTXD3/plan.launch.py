"""Use hyojun's planning group with its original safety parameters."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch_ros.actions import SetRemap


def generate_launch_description():
    stage = Path(__file__).resolve().parent
    disabled = ("vehicle", "vehicle_interface", "system", "map", "sensing",
                "sensing_driver", "localization", "perception", "control", "api")
    args = {f"launch_{name}": "false" for name in disabled}
    args.update(launch_planning="true", map_path=str(stage), rviz="false")
    return LaunchDescription([
        SetRemap(src="/planning/turn_indicators_cmd", dst="/int93/blocked/turn_indicators"),
        SetRemap(src="/planning/behavior_path_planner/hazard_lights_cmd", dst="/int93/blocked/hazard_lights"),
        IncludeLaunchDescription(XMLLaunchDescriptionSource(str(stage / "erp42_planning_group.launch.xml")),
                                 launch_arguments=args.items()),
    ])
