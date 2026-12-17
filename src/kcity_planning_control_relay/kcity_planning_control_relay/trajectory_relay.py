#!/usr/bin/env python3
"""Relay an Autoware Trajectory without modifying its contents."""

from autoware_planning_msgs.msg import Trajectory
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy


INPUT_TOPIC = '~/input/trajectory'
OUTPUT_TOPIC = '~/output/trajectory'


def trajectory_qos_profile():
    """Return the QoS shared by the source publisher and target subscriber."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class TrajectoryRelay(Node):
    """Republish each Trajectory unchanged on a remappable output endpoint."""

    def __init__(self):
        """Create compatible input and output endpoints."""
        super().__init__('planning_to_control_trajectory_relay')

        resolved_input = self.resolve_topic_name(INPUT_TOPIC)
        resolved_output = self.resolve_topic_name(OUTPUT_TOPIC)
        if resolved_input == resolved_output:
            raise RuntimeError(
                'Trajectory relay input and output resolve to the same topic: '
                f'{resolved_input}'
            )

        qos = trajectory_qos_profile()
        self._publisher = self.create_publisher(Trajectory, OUTPUT_TOPIC, qos)
        self._subscription = self.create_subscription(
            Trajectory,
            INPUT_TOPIC,
            self._relay,
            qos,
        )

        self.get_logger().info(
            f'Relaying Trajectory messages from {resolved_input} to {resolved_output}'
        )

    def _relay(self, message):
        """Publish the received message without field conversion."""
        self._publisher.publish(message)


def main(args=None):
    """Run the trajectory relay until ROS shuts down."""
    rclpy.init(args=args)
    node = None
    try:
        node = TrajectoryRelay()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
