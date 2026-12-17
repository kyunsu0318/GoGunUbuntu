"""Show MORAI's ERP42 pose in RViz using the CITY30 pose convention."""

import math
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TransformStamped
from morai_ros2_msgs.msg import EgoVehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

FIXED_FRAME = "map"
CAMERA_FRAME = "int30_erp42_view"
MARKER_TOPIC = "/int30/ego/markers"


class EgoMarker(Node):
    def __init__(self):
        super().__init__("int30_ego_marker", namespace="/int30")
        self.latest_pose = None
        self.last_received = None
        self.waiting = True
        self.marker_pub = self.create_publisher(MarkerArray, MARKER_TOPIC, 1)
        self.camera_tf = TransformBroadcaster(self, qos=10)
        self.ego_sub = self.create_subscription(
            EgoVehicleStatus, "/ego_vehicle_status", self.on_ego, qos_profile_sensor_data
        )
        self.timer = self.create_timer(0.1, self.update_view)
        self.get_logger().info("Waiting for a finite /ego_vehicle_status pose")

    def on_ego(self, msg):
        pose = (msg.position.x, msg.position.y, msg.position.z, msg.heading)
        if all(math.isfinite(value) for value in pose):
            self.latest_pose = pose
            self.last_received = time.monotonic()

    def update_view(self):
        if self.last_received is None or time.monotonic() - self.last_received > 0.5:
            if not self.waiting:
                self.get_logger().warning("ERP42 pose is stale. Marker will expire.")
                self.waiting = True
            return

        if self.waiting:
            self.get_logger().info("Showing ERP42 in map")
            self.waiting = False

        x, y, z, heading = self.latest_pose
        # Match the team bridge: direct map XYZ and heading in degrees about +Z.
        half_yaw = math.radians(heading) * 0.5
        stamp = self.get_clock().now().to_msg()
        target = TransformStamped()
        target.header.frame_id = FIXED_FRAME
        target.header.stamp = stamp
        target.child_frame_id = CAMERA_FRAME
        target.transform.translation.x = x
        target.transform.translation.y = y
        target.transform.translation.z = z
        target.transform.rotation.z = math.sin(half_yaw)
        target.transform.rotation.w = math.cos(half_yaw)
        self.camera_tf.sendTransform(target)

        body = self.make_marker(target, 0, Marker.CUBE, 0.20)
        body.scale.x, body.scale.y, body.scale.z = 1.4, 0.8, 0.3
        body.color.r, body.color.g, body.color.b = 0.10, 0.75, 1.0

        # A pose-based RViz ARROW points along its positive X axis.
        arrow = self.make_marker(target, 1, Marker.ARROW, 0.52)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 1.8, 0.20, 0.25
        arrow.color.r, arrow.color.g, arrow.color.b = 1.0, 0.78, 0.16

        self.marker_pub.publish(MarkerArray(markers=[body, arrow]))

    @staticmethod
    def make_marker(target, marker_id, shape, height):
        marker = Marker()
        marker.header = target.header
        marker.ns = "erp42"
        marker.id = marker_id
        marker.type = shape
        marker.action = Marker.ADD
        marker.pose.position.x = target.transform.translation.x
        marker.pose.position.y = target.transform.translation.y
        marker.pose.position.z = target.transform.translation.z + height
        marker.pose.orientation = target.transform.rotation
        marker.color.a = 1.0
        marker.lifetime = Duration(nanosec=600_000_000)
        return marker


def main():
    rclpy.init()
    node = EgoMarker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
