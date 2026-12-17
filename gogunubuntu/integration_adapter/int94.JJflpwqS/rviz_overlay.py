"""Publish the recovered frame stream on a new display in the existing INT93 RViz graph."""
import json
from pathlib import Path
import sys

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "int92v.vIrDpX2v"))
from viewer import BLUE, GREEN, RED, WHITE, YELLOW, box, line, marker


def display(frame):
    clear = marker(Marker.LINE_STRIP, "int94", 0, WHITE, (0.0, 0.0, 0.0))
    clear.action = Marker.DELETEALL
    markers = [clear]
    if frame.get("ego"):
        x, y, z, yaw = frame["ego"]
        # A locator for the reported point, independent of vehicle dimensions.
        ego = marker(Marker.ARROW, "Ego pose", 0, WHITE, (1.0, 0.18, 0.18))
        from math import sin, cos
        from geometry_msgs.msg import Point
        ego.pose.position = Point(x=x, y=y, z=z)
        ego.pose.orientation.z, ego.pose.orientation.w = sin(yaw/2), cos(yaw/2)
        markers.append(ego)
    for i, (topic, data) in enumerate(frame.get("outputs", {}).items()):
        if data.get("role") == "path" and len(data["points"]) > 1:
            color = YELLOW if "/path_candidate/" in topic else BLUE if "/path_reference/" in topic else GREEN
            markers.append(line(data["points"], topic, i, color, 0.25, 0.2))
        for j, obj in enumerate(data.get("map_boxes", [])):
            markers.append(box(obj, topic, j, RED))
    return MarkerArray(markers=markers)


def main():
    path = Path(sys.argv[1])
    rclpy.init(args=[])
    node = rclpy.create_node("recovered_frames", namespace="/int94",
                             enable_rosout=False, start_parameter_services=False)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topic = "/int94/live_markers"
    pub = None
    try:
        spin_until = node.get_clock().now().nanoseconds + 1_000_000_000
        while rclpy.ok() and node.get_clock().now().nanoseconds < spin_until:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.count_publishers(topic):
            raise RuntimeError("marker topic already has a publisher")
        pub = node.create_publisher(MarkerArray, topic, qos)
        last = None
        while rclpy.ok():
            if path.exists():
                frame = json.loads(path.read_text())
                if frame["observed_ns"] != last:
                    pub.publish(display(frame))
                    last = frame["observed_ns"]
            rclpy.spin_once(node, timeout_sec=0.20)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
