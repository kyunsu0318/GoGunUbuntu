import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from morai_ros2_msgs.msg import EgoVehicleStatus

from city30_velocity_estimator import VelocityEstimator

class Bridge(Node):
    def __init__(self):
        super().__init__('morai_localization_bridge')

        self.pub = self.create_publisher(
            Odometry, '/localization/kinematic_state', 10)
        self.prev = None

        self.sub = self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status',
            self.callback, qos_profile_sensor_data)

        self.get_logger().info('Localization bridge started')

    def callback(self, msg):
        x = float(msg.position.x)
        y = float(msg.position.y)
        z = float(msg.position.z)
        yaw = math.radians(float(msg.heading))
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

        speed, lateral, yaw_rate = result

        stamp = self.get_clock().now().to_msg()
        qz = math.sin(yaw / 2)
        qw = math.cos(yaw / 2)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'map'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = speed
        odom.twist.twist.linear.y = lateral
        odom.twist.twist.angular.z = yaw_rate

        # 시뮬레이션 개발용 임시 공분산
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[14] = 0.04
        odom.pose.covariance[35] = 0.01
        odom.twist.covariance[0] = 0.1
        odom.twist.covariance[35] = 0.1

        self.pub.publish(odom)



def main():
    rclpy.init()
    node = Bridge()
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
