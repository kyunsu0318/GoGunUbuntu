"""Observe only the INT92S ROS topics and stream map-frame snapshots."""
import json
import math
from pathlib import Path
import sys

import rclpy
from autoware_internal_planning_msgs.msg import PathWithLaneId
from autoware_perception_msgs.msg import PredictedObjects
from autoware_planning_msgs.msg import Path
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from visualization_msgs.msg import Marker, MarkerArray

from session_data import CANDIDATES, PREFIX, pose_values, stop_positions

NS = "/int92s"
FACTORS = (*CANDIDATES, "lane_change_left")


def path_points(message):
    points = []
    for item in message.points:
        point = item.point if hasattr(item, "point") else item
        sample = [*pose_values(point.pose), point.longitudinal_velocity_mps]
        if not all(map(math.isfinite, sample)):
            return []
        points.append(sample)
    return points if len(points) > 1 else []


class Capture:
    def __init__(self, node, ready_file):
        self.node = node
        self.ready_file = ready_file
        self.state = {"baseline": [], "final": [], "candidates": {}, "objects": [],
                      "ego": None, "stops": {}, "map": [], "candidate_seen": {}}
        self.map_pending = True
        self.dirty = True
        stream = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscribe(PathWithLaneId, "/int92v/source/baseline",
                       lambda m: self.set("baseline", path_points(m)), latched)
        self.subscribe(PathWithLaneId, NS + "/output/path",
                       lambda m: self.set("final", path_points(m)), stream)
        self.subscribe(Odometry, NS + "/input/odometry",
                       lambda m: self.set("ego", pose_values(m.pose.pose)), stream)
        self.subscribe(PredictedObjects, NS + "/input/perception", self.objects, stream)
        self.subscribe(MarkerArray, "/int92v/source/map_markers", self.vector_map, latched)
        for name in CANDIDATES:
            self.subscribe(Path, NS + "/planning/path_candidate/" + name,
                           lambda msg, key=name: self.candidate(key, msg), stream)
        factor_type = get_message("autoware_internal_planning_msgs/msg/PlanningFactorArray")
        for name in FACTORS:
            self.subscribe(factor_type, NS + "/planning/planning_factors/" + name,
                           lambda msg, key=name: self.stops(key, msg), stream)
        node.create_timer(0.2, self.flush)

    def subscribe(self, message_type, topic, callback, qos):
        def map_frame(message):
            if message.header.frame_id == "map":
                callback(message)

        self.node.create_subscription(message_type, topic,
                                      callback if message_type is MarkerArray else map_frame, qos)

    def set(self, key, value):
        if self.state[key] != value:
            self.state[key] = value
            self.dirty = True

    def candidate(self, key, message):
        self.state["candidate_seen"][key] = True
        self.state["candidates"][key] = path_points(message)
        self.dirty = True

    def stops(self, key, message):
        self.state["stops"][key] = stop_positions(message.factors)
        self.dirty = True

    def objects(self, message):
        boxes = []
        for obj in message.objects:
            dim = obj.shape.dimensions
            sample = [*pose_values(obj.kinematics.initial_pose_with_covariance.pose),
                      dim.x, dim.y, dim.z]
            if obj.shape.type == obj.shape.BOUNDING_BOX and all(map(math.isfinite, sample)):
                boxes.append(sample)
        self.set("objects", boxes)

    def vector_map(self, message):
        lines = []
        for marker in message.markers:
            if marker.header.frame_id != "map" or marker.action != Marker.ADD:
                continue
            if marker.type not in (Marker.LINE_STRIP, Marker.LINE_LIST, Marker.TRIANGLE_LIST):
                continue
            x, y, z, yaw = pose_values(marker.pose)
            c, s = math.cos(yaw), math.sin(yaw)
            points = [[x + c*p.x - s*p.y, y + s*p.x + c*p.y, z + p.z] for p in marker.points]
            minimum = 3 if marker.type == Marker.TRIANGLE_LIST else 2
            if len(points) >= minimum and all(math.isfinite(v) for point in points for v in point):
                lines.append([marker.type, points])
        if lines and lines != self.state["map"]:
            self.set("map", lines)
            self.map_pending = True

    def flush(self):
        if self.dirty:
            snapshot = {key: value for key, value in self.state.items() if key != "map"}
            if self.map_pending and self.state["map"]:
                snapshot["map"] = self.state["map"]
                self.map_pending = False
            print(PREFIX + json.dumps(snapshot, separators=(",", ":"), allow_nan=False), flush=True)
            self.dirty = False
            if self.state["map"] and not self.ready_file.exists():
                self.ready_file.touch()


def main():
    rclpy.init(args=[])
    node = rclpy.create_node("capture", namespace="/int92v")
    try:
        from pathlib import Path as FilePath
        Capture(node, FilePath(sys.argv[1]))
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
