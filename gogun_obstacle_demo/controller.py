import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from ackermann_msgs.msg import AckermannDriveStamped


class PathController(Node):
    def __init__(self):
        super().__init__('path_controller')

        self.path = None
        self.last_path_time = None

        self.create_subscription(
            Path,
            '/gogun/avoidance/path',
            self.path_callback,
            10
        )

        # 실제 MORAI 제어 토픽이 아닌
        # 프로토타입 명령 출력 토픽
        self.cmd_pub = self.create_publisher(
            AckermannDriveStamped,
            '/gogun/vehicle/command',
            10
        )

        self.create_timer(0.05, self.control)

    def path_callback(self, msg):
        self.path = msg
        self.last_path_time = self.get_clock().now()

    def control(self):
        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'

        # 기본값: 정지
        cmd.drive.speed = 0.0
        cmd.drive.steering_angle = 0.0

        if self.path is None or self.last_path_time is None:
            self.cmd_pub.publish(cmd)
            return

        age = (
            self.get_clock().now() - self.last_path_time
        ).nanoseconds / 1e9

        if age > 0.5 or len(self.path.poses) == 0:
            self.cmd_pub.publish(cmd)
            return

        # 차량 기준 좌표계의 전방 목표점 선택
        target = None
        for pose in self.path.poses:
            if pose.pose.position.x >= 4.0:
                target = pose.pose.position
                break

        if target is None:
            self.cmd_pub.publish(cmd)
            return

        lookahead = math.hypot(target.x, target.y)

        if lookahead > 0.1:
            curvature = 2.0 * target.y / (lookahead ** 2)
            wheelbase = 2.7

            steering = math.atan(wheelbase * curvature)
            steering = max(-0.35, min(0.35, steering))

            cmd.drive.steering_angle = steering

            # 실험용 저속 명령 (2 m/s)
            cmd.drive.speed = 2.0

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PathController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
