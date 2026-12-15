import os
import time
import rclpy
from rclpy.node import Node
from morai_ros2_msgs.msg import CtrlCmd

TOPIC = '/kcity_test/isolation/brake_cmd'

class BrakeTest(Node):
    def __init__(self):
        super().__init__('kcity_brake_isolated_test')
        self.received = []
        self.pub = self.create_publisher(CtrlCmd, TOPIC, 10)
        self.sub = self.create_subscription(
            CtrlCmd, TOPIC, self.cb, 10
        )

    def cb(self, msg):
        self.received.append(msg)

def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '77', \
        'DOMAIN_NOT_ISOLATED'

    rclpy.init()
    node = BrakeTest()

    try:
        deadline = time.monotonic() + 5.0

        while (
            time.monotonic() < deadline
            and not node.received
        ):
            msg = CtrlCmd()
            msg.header.stamp = (
                node.get_clock().now().to_msg()
            )
            msg.longl_cmd_type = 1
            msg.velocity = 0.0
            msg.accel = 0.0
            msg.acceleration = 0.0
            msg.brake = 1.0
            msg.front_steer = 0.0
            msg.rear_steer = 0.0

            node.pub.publish(msg)
            rclpy.spin_once(
                node, timeout_sec=0.15
            )

        assert node.received, \
            'NO_BRAKE_MESSAGE_RECEIVED'

        m = node.received[-1]
        assert m.brake == 1.0
        assert m.accel == 0.0
        assert m.velocity == 0.0
        assert m.front_steer == 0.0

        print('PASS: ROS2_BRAKE_MESSAGE_DELIVERED')
        print('PASS: BRAKE_ONLY_FIELDS')
        print('TOPIC:', TOPIC)
        print('DOMAIN:', os.environ['ROS_DOMAIN_ID'])
        print('MORAI_LIVE_OUTPUT: UNTOUCHED')
        print('ACTUAL_BRAKING: NOT_VERIFIED')

    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
