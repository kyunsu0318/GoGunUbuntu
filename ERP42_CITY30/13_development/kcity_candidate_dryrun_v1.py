#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from autoware_control_msgs.msg import Control
from morai_ros2_msgs.msg import CtrlCmd
from morai_command_converter import build_morai_command

class CandidateDryrun(Node):
    def __init__(self):
        super().__init__('kcity_candidate_dryrun_v1')
        self.pub = self.create_publisher(
            CtrlCmd, '/morai/v5/candidate_ctrl_cmd', 10)
        self.sub = self.create_subscription(
            Control, '/control/command/control_cmd',
            self.callback, 10)
        self.get_logger().info(
            'DRY-RUN candidate only; /ctrl_cmd output disabled')

    def callback(self, msg):
        try:
            result = build_morai_command(
                float(msg.longitudinal.velocity),
                float(msg.longitudinal.acceleration),
                float(msg.lateral.steering_tire_angle),
                math.radians(35.0),
                max_speed_kmh=1.0)
            candidate = CtrlCmd()
            candidate.header.stamp = self.get_clock().now().to_msg()
            for field, value in result.items():
                setattr(candidate, field, value)
            self.pub.publish(candidate)
        except (ValueError, TypeError, AttributeError) as exc:
            self.get_logger().warn(f'candidate rejected: {exc}')

def main():
    rclpy.init()
    node = CandidateDryrun()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
