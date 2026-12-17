"""Connect the MORAI LiDAR topic to Autoware scan ground segmentation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    parameter_file = LaunchConfiguration("parameter_file")
    vehicle_info_param_file = LaunchConfiguration("vehicle_info_param_file")
    input_topic = LaunchConfiguration("input_topic")
    output_topic = LaunchConfiguration("output_topic")

    scan_ground_filter_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("autoware_ground_segmentation"),
                    "launch",
                    "scan_ground_filter.launch.xml",
                ]
            )
        ),
        launch_arguments={
            "ground_segmentation_param_file": parameter_file,
            "vehicle_info_param_file": vehicle_info_param_file,
            "input/pointcloud": input_topic,
            "output/pointcloud": output_topic,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "parameter_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("kcity_lidar_ground_segmentation"),
                        "config",
                        "scan_ground_filter.param.yaml",
                    ]
                ),
                description="Scan ground filter parameter YAML",
            ),
            DeclareLaunchArgument(
                "vehicle_info_param_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare(
                            "autoware_sample_vehicle_description"
                        ),
                        "config",
                        "vehicle_info.param.yaml",
                    ]
                ),
                description=(
                    "Vehicle geometry YAML. The default matches the existing "
                    "K-City planning launch but is not validated for the "
                    "MORAI Porter vehicle."
                ),
            ),
            DeclareLaunchArgument(
                "input_topic",
                default_value="/lidar/points",
                description="MORAI PointCloud2 input topic",
            ),
            DeclareLaunchArgument(
                "output_topic",
                default_value="/perception/obstacle_segmentation/pointcloud",
                description="Ground-removed PointCloud2 output topic",
            ),
            scan_ground_filter_launch,
        ]
    )
