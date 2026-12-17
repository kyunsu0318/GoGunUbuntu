"""Observe the isolated planning graph and forward typed ROS2 outputs to RViz."""
from collections import Counter
from pathlib import Path
import base64
import json
import math
import queue
import sys
import threading
import time

from nav_msgs.msg import Odometry
from geometry_msgs.msg import AccelWithCovarianceStamped, TransformStamped
from tf2_ros import TransformBroadcaster
from rcl_interfaces.msg import Log
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message
from visualization_msgs.msg import MarkerArray

MAP_TOPIC = "/int93/source/map_markers"
ABL = "avoidance_by_lane_change"
PATH_TYPES = {"autoware_internal_planning_msgs/msg/PathWithLaneId", "autoware_planning_msgs/msg/Path",
              "autoware_planning_msgs/msg/Trajectory"}
CONTROL_TYPES = {"Control", "AckermannControlCommand", "ActuationCommandStamped", "CtrlCmd",
                 "GearCommand", "VehicleCommand"}


def pose_values(pose):
    p, q = pose.position, pose.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    return [p.x, p.y, p.z, yaw]


def emit(event, **data):
    print("INT93 " + json.dumps({"event": event, **data}, separators=(",", ":"), allow_nan=False), flush=True)


def select(name, typ):
    leaf = name.rsplit("/", 1)[-1]
    low = name.lower()
    if typ in PATH_TYPES:
        if "/path_reference/" in name and leaf in (ABL, "static_obstacle_avoidance"):
            return "reference"
        if "/path_candidate/" in name and leaf in (ABL, "static_obstacle_avoidance"):
            return "candidate"
        if name == "/planning/scenario_planning/trajectory":
            return "final"
        if name.startswith("/planning/") and typ.endswith("/PathWithLaneId") and (
                leaf == "path_with_lane_id" or "behavior_path_planner" in name and leaf == "path"):
            return "final"
    if ABL in low and any(key in low for key in ("debug", "planning_factors", "cooperate_status", "info")):
        return "abl_evidence"
    if name == "/perception/object_recognition/objects" and typ.endswith("/PredictedObjects"):
        return "objects"
    return None


class Observer(Node):
    def __init__(self, inbox):
        super().__init__("observer", namespace="/int93")
        self.inbox = inbox
        self.watches = {}
        self.path = {}
        self.data = {}
        self.stats = Counter()
        self.qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.native_pub = self.create_publisher(Odometry, "/int93/native/odometry", 10)
        self.localization_pub = self.create_publisher(
            Odometry, "/localization/kinematic_state", 10)
        self.accel_pub = self.create_publisher(
            AccelWithCovarianceStamped, "/localization/acceleration", 10)
        self.tf_pub = TransformBroadcaster(self)
        self.prev_velocity = None
        self.create_subscription(MarkerArray, MAP_TOPIC, self.map_markers, self.latched)
        self.create_subscription(Log, "/rosout", self.log, self.qos)
        self.map_seen = False
        self.debug_seen = set()
        self.exact_messages = []
        self.last_report = None
        self.parameters = {}
        self.parameter_future = None
        self.parameter_client = None
        self.create_timer(0.2, self.frames)
        self.create_timer(1.0, self.graph)

    def map_markers(self, msg):
        markers = []
        for m in msg.markers:
            if m.header.frame_id != "map" or m.action != m.ADD or m.type == m.TEXT_VIEW_FACING:
                continue
            m.colors = []
            m.color.r, m.color.g, m.color.b = 0.63, 0.65, 0.68
            if m.type == m.TRIANGLE_LIST:
                m.color.a = min(m.color.a, 0.32)
            markers.append(m)
        if markers:
            self.map_seen = True
            emit("map", cdr=base64.b64encode(serialize_message(MarkerArray(markers=markers))).decode(),
                 count=len(markers))
            Path("map.ready").touch()

    def evidence(self, topic, text):
        if not text or (topic, text) in self.debug_seen or len(self.debug_seen) >= 300:
            return
        self.debug_seen.add((topic, text))
        self.exact_messages.append({"topic": topic, "text": text})
        emit("abl_evidence", topic=topic, text=text)

    def log(self, msg):
        if ABL in msg.name.lower():
            self.evidence("/rosout:" + msg.name, msg.msg)

    def receive(self, topic, role, msg):
        self.stats[topic] += 1
        if role == "abl_evidence":
            for marker in getattr(msg, "markers", []):
                self.evidence(topic, marker.text)
            for factor in getattr(msg, "factors", []):
                self.evidence(topic, f"behavior={factor.behavior} {factor.detail}")
            for status in getattr(msg, "statuses", []):
                self.evidence(topic, str(status))
            return
        if getattr(getattr(msg, "header", None), "frame_id", "") != "map":
            self.stats[topic + ":non_map"] += 1
            return
        if role == "objects":
            objects = []
            for obj in msg.objects:
                d = obj.shape.dimensions
                sample = [*pose_values(obj.kinematics.initial_pose_with_covariance.pose), d.x, d.y, d.z]
                if obj.shape.type == obj.shape.BOUNDING_BOX and all(map(math.isfinite, sample)):
                    objects.append(sample)
            self.data["predicted_objects"] = (time.monotonic(), objects)
            return
        points = [pose_values(getattr(item, "point", item).pose) for item in msg.points]
        valid = len(points) > 1 and all(math.isfinite(v) for p in points for v in p)
        points = points if valid else []
        self.stats[topic + (":valid" if valid else ":empty")] += 1
        self.path[topic] = (role, time.monotonic(), points)

    def native(self, msg):
        kind = msg["kind"]
        if kind == "native_graph":
            if msg["control_writers"]:
                raise RuntimeError("Control publisher in the simulator graph")
        graph_time, graph = self.data.get("native_graph", (0, {}))
        if (kind == "ego"
                and msg["stopped_for_s"] >= 2.0
                and msg["raw_speed_mps"] < 0.02
                and msg["estimate"] is not None
                and msg["frame"] in ("map", "MoraiInfo")
                and graph.get("ego_publishers") == 1
                and graph.get("control_writers") == []
                and time.monotonic() - graph_time < 2.0):
            x, y, z, yaw = msg["position"]
            out = Odometry()
            out.header.frame_id = "map"
            out.header.stamp = self.get_clock().now().to_msg()
            out.child_frame_id = "base_link"
            out.pose.pose.position.x = x
            out.pose.pose.position.y = y
            out.pose.pose.position.z = z
            out.pose.pose.orientation.z = math.sin(yaw/2)
            out.pose.pose.orientation.w = math.cos(yaw/2)
            out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.angular.z = msg["estimate"]
            self.native_pub.publish(out)
            self.localization_pub.publish(out)

            tf = TransformStamped()
            tf.header = out.header
            tf.child_frame_id = "base_link"
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = z
            tf.transform.rotation = out.pose.pose.orientation
            self.tf_pub.sendTransform(tf)

            t = msg["sent_ns"] / 1e9
            v = msg["estimate"]

            if self.prev_velocity is not None:
                pt, pv = self.prev_velocity
                dt = t - pt
                if 0.05 <= dt <= 0.5:
                    a = AccelWithCovarianceStamped()
                    a.header.stamp = out.header.stamp
                    a.header.frame_id = "base_link"
                    a.accel.accel.linear.x = (v[0]-pv[0])/dt
                    a.accel.accel.linear.y = (v[1]-pv[1])/dt
                    a.accel.accel.angular.z = (v[2]-pv[2])/dt
                    self.accel_pub.publish(a)

            self.prev_velocity = (t, v)

        self.data[kind] = (time.monotonic(), msg)

    def frames(self):
        while True:
            try:
                msg = self.inbox.get_nowait()
            except queue.Empty:
                break
            if 0 <= time.time_ns() - msg["sent_ns"] < 1_000_000_000:
                self.native(msg)
        now = time.monotonic()
        frame = {key: value for key, (t, value) in self.data.items() if now-t < 2.0}
        frame["paths"] = {topic: {"role": role, "points": pts}
                          for topic, (role, t, pts) in self.path.items() if now-t < 2.0}
        frame["map_ready"] = self.map_seen
        emit("frame", **frame)

    def load_params(self, planner):
        if not self.parameter_client:
            self.parameter_client = self.create_client(GetParameters, planner + "/get_parameters")
        if self.parameter_future is None and self.parameter_client.service_is_ready():
            request = GetParameters.Request()
            request.names = ["launch_modules", "slots", "slot1", "slot2", "slot3", "slot4",
                             ABL + ".enable_rtc", ABL + ".execute_object_longitudinal_margin",
                             ABL + ".execute_only_when_lane_change_finish_before_object",
                             ABL + ".enable_simultaneous_execution_as_candidate_module",
                             ABL + ".enable_simultaneous_execution_as_approved_module"]
            self.parameter_future = self.parameter_client.call_async(request)
            self.parameter_future.add_done_callback(lambda f: self.read_params(request.names, f))

    def read_params(self, names, future):
        fields = {1: "bool_value", 2: "integer_value", 3: "double_value", 4: "string_value", 9: "string_array_value"}
        for name, value in zip(names, future.result().values):
            if value.type in fields:
                self.parameters[name] = getattr(value, fields[value.type])

    def graph(self):
        names = self.get_node_names_and_namespaces()
        nodes = Counter((n, ns) for n, ns in names)
        if any(count > 1 for count in nodes.values()):
            raise RuntimeError("Duplicate node on the private graph: " + str([n for n,c in nodes.items() if c > 1]))
        topics = self.get_topic_names_and_types()
        for topic, types in topics:
            unsafe = topic == "/ctrl_cmd" or topic.startswith(("/control/", "/vehicle/command/", "/actuation/"))
            unsafe = unsafe or any(t.rsplit("/", 1)[-1] in CONTROL_TYPES for t in types)
            if unsafe and self.count_publishers(topic):
                raise RuntimeError("Control output present on the private graph: " + topic)
            if len(types) != 1:
                continue
            role = select(topic, types[0])
            if role and self.count_publishers(topic) > 1:
                raise RuntimeError("Competing planner or object publishers: " + topic)
            if role and topic not in self.watches:
                try:
                    cls = get_message(types[0])
                except (ImportError, AttributeError, ValueError):
                    continue
                self.watches[topic] = self.create_subscription(
                    cls, topic, lambda m, t=topic, r=role: self.receive(t, r, m), self.qos)
        planners = [(n, ns) for n, ns in names if n == "behavior_path_planner"]
        inputs = {}
        if len(planners) > 1:
            raise RuntimeError("More than one behavior path planner")
        if planners:
            n, ns = planners[0]
            self.load_params(ns.rstrip("/") + "/" + n)
            for topic, types in self.get_subscriber_names_and_types_by_node(n, ns):
                if not topic.endswith("/parameter_events"):
                    inputs[topic] = {"publishers": self.count_publishers(topic), "types": types}
        direct = [m for m in self.exact_messages
                  if any(s in m["text"].lower() for s in ("reject", "invalid", "insufficient",
                                                           "failed", "cannot", "no target",
                                                           "not enough", "not found", "unsafe"))]
        report = {"map_received": self.map_seen, "planner": planners, "planner_inputs": inputs,
                  "planner_parameters_read_only": self.parameters, "topic_counts": dict(self.stats),
                  "abl_module_evidence": self.exact_messages, "abl_exclusion_messages": direct,
                  "abl_exclusion": "SEE_MODULE_MESSAGES" if direct else "UNDETERMINED",
                  "control": "CONTROL_BLOCKED", "driving_permitted": False}
        target = Path("diagnostics.json")
        tmp = target.with_suffix(".tmp")
        tmp.write_text(json.dumps(report, indent=2) + "\n")
        tmp.replace(target)
        if report != self.last_report:
            emit("diagnostics", report=report)
            self.last_report = report


def read_stdin(inbox):
    for line in sys.stdin:
        try:
            inbox.put(json.loads(line), timeout=1.0)
        except (ValueError, queue.Full):
            continue


def main():
    inbox = queue.Queue(maxsize=128)
    threading.Thread(target=read_stdin, args=(inbox,), daemon=True).start()
    rclpy.init(args=[])
    node = Observer(inbox)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
