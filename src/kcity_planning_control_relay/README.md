# K-City Planning-to-Control Trajectory Relay

This package connects the K-City Motion Velocity Planner output to the
trajectory input used by the Autoware simple trajectory follower. It only
relays `autoware_planning_msgs/msg/Trajectory`; it does not convert fields,
generate perception data, or publish vehicle-control commands.

## Compatibility decision

The preserved runtime command lines map these endpoints:

| Role | Topic | Type | QoS |
| --- | --- | --- | --- |
| Motion Planner publisher | `/kcity_autoware/motion_trajectory` | `autoware_planning_msgs/msg/Trajectory` | Keep last 1, reliable, volatile |
| Controller subscriber | `/planning/trajectory` | `autoware_planning_msgs/msg/Trajectory` | Keep last 1, reliable, volatile |

The type and QoS definitions were checked against the versions pinned by the
local Autoware meta repository: `autoware_core` 1.10.0,
`autoware_universe` 0.53.1, and `autoware_utils` 1.11.0. The message is
republished unchanged because both endpoints use the same type and compatible
QoS.

At inspection time, no active endpoint was discoverable in the host ROS domain.
Before a future runtime launch, confirm the live endpoints again with:

```bash
ros2 topic info --verbose /kcity_autoware/motion_trajectory
ros2 topic info --verbose /planning/trajectory
```

## Build

```bash
cd /home/a/morai_autoware_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select kcity_planning_control_relay --symlink-install
```

The runtime environment must also provide `autoware_planning_msgs`, as the
host-only ROS installation used for offline verification does not contain that
Autoware message package.

## Launch

Do not launch this relay during offline validation. When the complete Autoware
environment is deliberately prepared for a controlled integration test, the
command is:

```bash
ros2 launch kcity_planning_control_relay planning_to_control.launch.py
```

Optional topic overrides are available:

```bash
ros2 launch kcity_planning_control_relay planning_to_control.launch.py \
  source_topic:=/kcity_autoware/motion_trajectory \
  target_topic:=/planning/trajectory
```

The relay itself never publishes `/ctrl_cmd` or a vehicle-control message.
However, feeding a live Controller can cause that existing Controller to emit
its configured control output. Perform any future runtime test only after the
vehicle-control bridge is deliberately isolated.

If the Motion Planner is still waiting for Perception inputs, it will not emit
a source Trajectory and this relay will consequently publish nothing.
