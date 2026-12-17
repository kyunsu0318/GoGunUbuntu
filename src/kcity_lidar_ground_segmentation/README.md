# K-City LiDAR Ground Segmentation

This package supplies an isolated launch and parameter layer for the following connection:

```text
/lidar/points
  -> autoware_ground_segmentation/scan_ground_filter_node
  -> /perception/obstacle_segmentation/pointcloud
```

It does not modify the existing MORAI, Autoware, map, RViz, Docker, or control configuration.

## Verified installation contract

The running `autoware-morai` image was inspected without starting a ROS node. The installed
package metadata reports `autoware_ground_segmentation` version `0.53.0`, and the following
executables exist:

- `scan_ground_filter_node`
- `ray_ground_filter_node`
- `ransac_ground_filter_node`

The installed standalone launch remaps the node's `input` and `output` topics and loads a ground
segmentation YAML plus a vehicle information YAML. The underlying filter uses Sensor Data QoS
(best effort, volatile) for both PointCloud2 subscription and publication.

The package intentionally includes the installed
`autoware_ground_segmentation/launch/scan_ground_filter.launch.xml` instead of duplicating its
Agnocast setup.

## Unverified runtime requirements

No preserved K-City rosbag containing `/lidar/points` was found. Consequently, the following
conditions are **unverified** and must be checked before this launch is connected to the running
ROS graph:

1. The actual `/lidar/points` PointCloud2 field layout, `point_step`, `row_step`, density, stamp,
   and QoS.
2. A timestamp-compatible standard TF chain `porter_lidar -> base_link -> map` on `/tf` or
   `/tf_static`.
3. The sample vehicle geometry used by the existing K-City planning commands accurately represents
   the MORAI Porter vehicle.
4. The installed default slope and grid parameters are suitable for the K-City surface and LiDAR
   mounting geometry.

Autoware Universe 0.53.1 source checks the Scan Ground Filter input layout before processing. It
accepts Autoware `PointXYZIRC` or `PointXYZIRCAEDT` layouts; a legacy `PointXYZI` cloud is rejected.
Existing local MORAI helper scripts read `x`, `y`, `z`, and `intensity`, but that is not a captured
message schema and does not prove compatibility. No missing fields are synthesized by this package.

The filter parameter file sets both input and output frames to `base_link`, matching the installed
Autoware launch configuration and scan algorithm assumption. This makes the standard TF chain a
hard runtime prerequisite.

## Launch arguments

- `input_topic` (default: `/lidar/points`)
- `output_topic` (default: `/perception/obstacle_segmentation/pointcloud`)
- `parameter_file` (default: this package's `config/scan_ground_filter.param.yaml`)
- `vehicle_info_param_file` (default: existing `autoware_sample_vehicle_description` parameters)

After the runtime prerequisites are verified, the intended command is:

```bash
ros2 launch kcity_lidar_ground_segmentation kcity_lidar_ground_segmentation.launch.py
```

This command was not run during offline validation.
