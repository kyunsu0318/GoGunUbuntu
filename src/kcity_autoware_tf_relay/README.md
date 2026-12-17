# K-City Autoware TF Relay

`kcity_autoware_tf_relay` creates a strict, isolated TF input for Autoware without changing MORAI's
publishers or republishing onto the original `/tf` topic.

```text
MORAI /tf
  -> strict allowlist relay
  -> /kcity/autoware/tf
  -> remapped Autoware TransformListener

Autoware static TF publishers
  -> /kcity/autoware/tf_static
  -> remapped Autoware TransformListener
```

## Verified Humble behavior

The development host has ROS 2 Humble packages `tf2_ros` 0.25.20 and `rclcpp` 16.0.19. Their
installed headers show that:

- `tf2_ros::DynamicListenerQoS` and `DynamicBroadcasterQoS` are keep-last depth 100, reliable, and
  volatile.
- `StaticListenerQoS` is keep-last depth 100, reliable, and transient-local; the static broadcaster
  uses depth 1 with the same reliability and durability.
- Humble's C++ `TransformListener` subscribes to absolute `/tf` and `/tf_static` names.
- ROS 2 generic remapping, including scoped `launch_ros.actions.SetRemap`, applies to those names.

The relay uses the installed dynamic listener and broadcaster QoS classes directly. It does not use
`SensorDataQoS`.

## Strict filtering

The relay subscribes only to `/tf` and publishes only to `/kcity/autoware/tf`. Each incoming
`TransformStamped` is handled independently. A transform is published only when all conditions hold:

- after removing at most one leading slash, parent is exactly `map` and child is exactly `base_link`;
- parent and child differ;
- all translation and quaternion components are finite;
- quaternion norm differs from 1.0 by no more than the configured tolerance.

The stamp and numeric transform values are preserved. Only `header.frame_id` and `child_frame_id` are
canonicalized. `base_link -> map`, every other relationship, empty or multiply-prefixed frame IDs,
self-transforms, NaN/Inf values, and invalid quaternions are dropped.

The node resolves its topic names before creating endpoints. It refuses to start if remapping would
make input and output identical or would direct output to `/tf` or `/tf_static`. Its subscription also
sets `ignore_local_publications=true` as a second loop-prevention measure.

## Freshness status

The node publishes a `diagnostic_msgs/DiagnosticArray` status named
`kcity_autoware_tf_relay/freshness` on `/diagnostics`:

- `WARN` during the startup grace period before the first valid transform;
- `OK` while the last accepted transform is within `valid_transform_timeout_sec`;
- `ERROR` after that timeout, including when no valid transform has ever arrived.

Acceptance and rejection counters by reason are included. Diagnostics report state; they do not stop
or reconfigure any existing node.

## Launch files

`kcity_autoware_tf_relay.launch.py` starts only the relay. The following command is documentation for
a future integration step and was not run during offline validation:

```bash
ros2 launch kcity_autoware_tf_relay kcity_autoware_tf_relay.launch.py
```

`autoware_tf_remap_wrapper.launch.py` validates all safety inputs before it constructs either the
relay or the included Autoware launch. The relay is outside the scoped group and keeps reading raw
`/tf`; only nodes created by the included launch receive these remaps:

```text
/tf        -> /kcity/autoware/tf
/tf_static -> /kcity/autoware/tf_static
```

The wrapper intentionally defaults
`autoware_map_to_base_link_publisher_disabled` to `false` and aborts unless the operator explicitly
sets it to `true`. This acknowledgement does not disable a publisher itself. The supplied Autoware
launch/configuration must already exclude every localization or other publisher of `map -> base_link`.
Launch arguments for the included launch are passed as a JSON object whose keys and values are
strings.

Example syntax for a later, approved integration run:

```bash
ros2 launch kcity_autoware_tf_relay autoware_tf_remap_wrapper.launch.py \
  autoware_launch_file:=/absolute/path/to/autoware.launch.xml \
  autoware_map_to_base_link_publisher_disabled:=true \
  'autoware_launch_arguments:={"map_path":"/absolute/read_only/map"}'
```

## Mandatory publisher check before integration

The relay can filter by frame relationship but a `TFMessage` does not identify the publisher of each
individual transform. It therefore cannot distinguish two publishers that both emit
`map -> base_link`. Immediately before any integration run:

1. With the existing graph unchanged, inspect `ros2 topic info -v /tf` and record every publisher
   node name, namespace, GID, and QoS.
2. Sample `/tf` read-only and confirm the MORAI vehicle source is the only source of the allowed
   `map -> base_link` relationship.
3. Confirm Autoware's EKF/localization and every other included node are configured not to publish
   `map -> base_link`. Do not set the wrapper acknowledgement merely to bypass the gate.
4. Confirm any required verified static vehicle/sensor publishers are inside the wrapper group so
   they publish to `/kcity/autoware/tf_static`.
5. After launch approval, verify `/kcity/autoware/tf` contains only canonical
   `map -> base_link`, while the original `/tf` remains unchanged.

If publisher ownership cannot be proven, do not start the wrapper. No `porter_lidar` transform is
invented here: the STEP 19 derived point cloud is already numerically transformed into `base_link`.

## Offline build and test

The package is designed for an isolated colcon build. Its tests do not spin the relay node or attach
to a live ROS graph. They cover frame normalization, allowlisting, malformed/non-finite transforms,
quaternion validation, freshness transitions, raw-TF output prevention, installed tf2 QoS contracts,
wrapper remaps, and the duplicate-publisher launch gate.

The STEP 26 regression fixture reproduces the observed single `MoraiSimNode` message containing
`/map -> /base_link`, `/base_link -> Camera-1`, and the reverse `/base_link -> /map`, using the
supplied translation values and vehicle-pose quaternion. It requires exactly one canonical
`map -> base_link` output, preservation of its timestamp and quaternion, and rejection of both
other transforms. A separate QoS test uses ROS
2's compatibility checker to confirm that the observed reliable/volatile MORAI publisher and the
relay's `tf2_ros::DynamicListenerQoS` subscription have no incompatible policy. Humble can report
`Warning` rather than `OK` when liveliness remains `system_default`; the test deliberately does not
invent an unobserved liveliness setting and requires that the result is not `Error`.
