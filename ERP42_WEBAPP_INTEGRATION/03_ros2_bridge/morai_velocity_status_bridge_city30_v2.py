import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from morai_ros2_msgs.msg import EgoVehicleStatus
from autoware_vehicle_msgs.msg import VelocityReport


from city30_velocity_estimator import VelocityEstimator

class MoraiVelocityStatusBridge(Node):

    def __init__(self):
        super().__init__('morai_velocity_status_bridge')

        self.pub = self.create_publisher(
            VelocityReport,
            '/vehicle/status/velocity_status',
            10
        )

        self.sub = self.create_subscription(
            EgoVehicleStatus,
            '/ego_vehicle_status',
            self.callback,
            qos_profile_sensor_data
        )

        self.prev = None
        self.count = 0

        self.get_logger().info(
            'MORAI Velocity Status Bridge started'
        )

    def callback(self, msg):

        x = float(msg.position.x)
        y = float(msg.position.y)
        yaw = math.radians(float(msg.heading))

        if not all(math.isfinite(v) for v in [x, y, yaw]):
            self.get_logger().error(
                'Invalid position or heading'
            )
            return

        now = time.monotonic()

        if not hasattr(self,"city30_estimator"):
            self.city30_estimator = VelocityEstimator()

        raw_speed = math.hypot(
            float(msg.velocity.x),
            float(msg.velocity.y)
        )

        result = self.city30_estimator.update(
            x,y,yaw,now,raw_speed
        )

        if result is None:
            return

        longitudinal, lateral, heading_rate = result

        report = VelocityReport()

        report.header.stamp = (
            self.get_clock().now().to_msg()
        )
        report.header.frame_id = 'base_link'

        report.longitudinal_velocity = float(longitudinal)
        report.lateral_velocity = float(lateral)
        report.heading_rate = float(heading_rate)

        self.pub.publish(report)

        self.count += 1

        if self.count % 100 == 0:
            self.get_logger().info(
                f'VELOCITY | '
                f'Long={longitudinal:.3f} m/s | '
                f'Lat={lateral:.3f} m/s | '
                f'YawRate={heading_rate:.3f} rad/s'
            )


def main():

    rclpy.init()

    node = MoraiVelocityStatusBridge()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
