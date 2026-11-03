import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String


class ObstacleMonitor(Node):
    def __init__(self):
        super().__init__('gogun_obstacle_monitor')

        self.declare_parameter('pointcloud_topic', '/points_raw')
        topic = self.get_parameter(
            'pointcloud_topic'
        ).value

        self.subscription = self.create_subscription(
            PointCloud2,
            topic,
            self.callback,
            10
        )

        self.publisher = self.create_publisher(
            String,
            '/gogun/obstacle_state',
            10
        )

    def callback(self, msg):
        min_distance = float('inf')

        # 센서 좌표계: +X 전방, +Y 좌측, +Z 상방 가정
        for x, y, z in point_cloud2.read_points(
            msg,
            field_names=('x', 'y', 'z'),
            skip_nans=True
        ):
            if not all(math.isfinite(v) for v in (x, y, z)):
                continue

            if x <= 0.0 or abs(y) > 1.5:
                continue

            if not (-0.5 < z < 1.5):
                continue

            min_distance = min(min_distance, x)

        # 임시 실험용 거리 기준
        if min_distance <= 5.0:
            state = 'STOP'
        elif min_distance <= 12.0:
            state = 'SLOW_DOWN'
        else:
            state = 'CLEAR'

        output = String()
        output.data = state
        self.publisher.publish(output)

        self.get_logger().info(
            f'Distance: {min_distance:.2f} m | {state}'
        )


def main():
    rclpy.init()
    node = ObstacleMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
