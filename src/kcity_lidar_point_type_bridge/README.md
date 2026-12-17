# K-City LiDAR Point Type Bridge

This package converts the verified MORAI PointCloud2 XYZI byte layout to the Autoware
PointXYZIRC byte layout and corrects the derived cloud's coordinate semantics:

```text
/lidar/points (XYZI, FLOAT32 intensity; header /map but sensor-local XYZ)
  -> kcity_lidar_point_type_bridge
  -> verified rigid transform base_link <- morai_lidar
  -> /kcity/lidar/points_xyzirc (PointXYZIRC; header base_link)
```

It does not launch Ground Segmentation and does not publish vehicle commands.

## Input contract

The bridge rejects messages that do not match all of these conditions:

- little-endian PointCloud2 with `point_step: 16`
- exactly `x`, `y`, `z`, `intensity`, each with count 1
- `x/y/z`: FLOAT32 at offsets 0/4/8
- `intensity`: FLOAT32 at offset 12
- `row_step >= width * point_step`
- `data.size == height * row_step`

Non-finite coordinates and non-finite intensity values are dropped. The output is compacted to an
unorganized (`height: 1`) cloud. It preserves `header.stamp` exactly. `header.frame_id` changes only
after the configured rigid transform has been applied to every retained XYZ point.

## Verified coordinate contract

The installed MORAI Simulator `v.R1.260527.H2` configuration was inspected read-only at:

```text
/home/a/Downloads/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/SaveFile/
  Sensor/26.R1.H2/SensorInfo_2013_Hyundai_Porter2.json
```

Its current `Lidar3DList[0]` entry has target ID 0, sensor ID 2, position
`(2.580, 0.000, 1.590) m`, and rotation `(roll, pitch, yaw)=(0, 0, 0) deg`. The same entry configures
ROS 2 topic `/lidar/points` and `frameID: /map`. The observed XYZ values are sensor-relative, so the
header is not a truthful coordinate-frame declaration. The older adjacent `.backup` contains
different position values and is deliberately not used.

The supplied parameter file therefore applies:

```text
p_base_link = R_base_link_from_morai_lidar * p_morai_lidar + [2.58, 0.0, 1.59]
R_base_link_from_morai_lidar = identity
```

Only then does it set the derived output frame to `base_link`. The semantic name `morai_lidar` is
local configuration metadata; this package does not publish a TF frame or modify the simulator.

MORAI's current network file configures `/tf` as `/map -> /base_link`, while the inspected runtime
graph also contains a conflicting reverse relationship. This bridge intentionally does not query,
filter, or publish TF. A sensor-to-vehicle static mounting transform does not need that conflicted
global chain.

### Fail-closed checks

The executable refuses to start without coordinate transformation enabled. It also rejects the
configuration or an individual cloud when any of these conditions is true:

- `coordinate_transform.extrinsics_verified` is false
- expected, semantic source, or output frame is empty or malformed
- translation/quaternion has a non-finite value, or the quaternion is not unit length
- input `header.frame_id` is not exactly the configured `/map`
- a transformed coordinate is non-finite or cannot be represented as FLOAT32

The executable's built-in default for `extrinsics_verified` is false, and its source/output frame
defaults are empty. Thus running it without the reviewed parameter file fails at startup instead of
relabeling untransformed data. If the MORAI vehicle, simulator version, sensor entry, or a runtime
`/sensor_pos_control` setting changes, set verification back to false until the mounting transform
is checked again.

## Intensity conversion

`input_intensity_min` and `input_intensity_max` define a linear mapping to UINT8 `[0, 255]`.
`out_of_range_policy` is either `clamp` or `drop`. The node reports the observed finite intensity
range in its first message and periodically thereafter.

The supplied `[0, 255]` default is a provisional configuration, not a measured MORAI intensity
range. It must be checked against captured data before connecting the bridge to a live ROS graph.
For normalized source data, set the bounds to `[0.0, 1.0]`.

## Missing return and channel metadata

MORAI XYZI does not provide return type or laser channel. The bridge therefore writes explicit
unknown sentinels:

- `return_type: 0`, Autoware `ReturnType::INVALID`
- `channel: 65535`, a project-defined UINT16 unknown sentinel

These values are not sensor measurements. The inspected `scan_ground_filter` implementation uses
x/y/z for its classification and copies all point bytes to its result; it does not use return type
or channel in the ground decision. Consequently this output is intended only for the Scan Ground
Filter connection. Do not feed it to algorithms that group, index, or calibrate points by channel
or return type.

## QoS and topics

Both subscription and publication use `rclcpp::SensorDataQoS` (best effort, volatile) with
configurable keep-last depth, default 5. The launch defaults are:

- input: `/lidar/points`
- output: `/kcity/lidar/points_xyzirc`

The intended bridge launch command, not run during offline validation, is:

```bash
ros2 launch kcity_lidar_point_type_bridge kcity_lidar_point_type_bridge.launch.py
```

## Future Ground Segmentation connection

The existing Ground Segmentation package already exposes `input_topic`. No existing file needs to
be edited; a future combined launch can start both packages and set:

```text
kcity_lidar_ground_segmentation input_topic:=/kcity/lidar/points_xyzirc
```

That connection must wait until the real MORAI intensity range is verified. Ground segmentation in
`base_link` can consume this transformed derived cloud without using the incorrect source header.
Global planning still requires a separately repaired and verified TF tree.
