import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


class AvoidancePlanner(Node):
    def __init__(self):
        super().__init__('avoidance_planner')

        self.distance = float('inf')
        self.last_update = None

        self.create_subscription(
            Float32,
            '/gogun/obstacle/distance',
            self.distance_callback,
            10
        )

        self.path_pub = self.create_publisher(
            Path, '/gogun/avoidance/path', 10
        )

        self.create_timer(0.1, self.publish_path)

    def distance_callback(self, msg):
        self.distance = msg.data
        self.last_update = self.get_clock().now()

    def publish_path(self):
        now = self.get_clock().now()
        path = Path()
        path.header.stamp = now.to_msg()
        path.header.frame_id = 'base_link'

        # 센서 데이터 미수신 또는 오래된 데이터면
        # 경로를 생성하지 않음
        if self.last_update is None:
            self.path_pub.publish(path)
            return

        age = (now - self.last_update).nanoseconds / 1e9
        if age > 0.5:
            self.path_pub.publish(path)
            return

        d = self.distance

        if math.isnan(d) or d <= 8.0:
            # 비상 정지 요청: 빈 경로
            self.path_pub.publish(path)
            return

        for i in range(41):
            x = i * 0.5
            y = 0.0

            # 장애물이 8~20m 구간에 있을 때
            # 좌측 회피 경로 후보 생성
            if 8.0 < d < 20.0:
                if 4.0 <= x < 10.0:
                    t = (x - 4.0) / 6.0
                    y = 1.5 * (3*t*t - 2*t*t*t)
                elif 10.0 <= x < 14.0:
                    y = 1.5
                elif 14.0 <= x <= 20.0:
                    t = (x - 14.0) / 6.0
                    y = 1.5 * (1 - 3*t*t + 2*t*t*t)

            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

        self.path_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = AvoidancePlanner()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
