import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')

        self.declare_parameter(
            'lidar_topic', '/morai/lidar/points'
        )

        topic = self.get_parameter('lidar_topic').value

        self.create_subscription(
            PointCloud2, topic, self.lidar_callback, 10
        )

        self.distance_pub = self.create_publisher(
            Float32, '/gogun/obstacle/distance', 10
        )

        self.get_logger().info('Obstacle Detector started')

    def lidar_callback(self, msg):
        min_distance = float('inf')

        for p in point_cloud2.read_points(
            msg,
            field_names=('x', 'y', 'z'),
            skip_nans=True
        ):
            x, y, z = map(float, p)

            if not all(math.isfinite(v) for v in (x, y, z)):
                continue

            # +X 전방, +Y 좌측, +Z 상방인
            # LiDAR 좌표계 가정
            if 0.0 < x < 30.0 and abs(y) < 1.5:
                if -0.5 < z < 1.5:
                    min_distance = min(min_distance, x)

        msg_out = Float32()
        msg_out.data = float(min_distance)
        self.distance_pub.publish(msg_out)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
