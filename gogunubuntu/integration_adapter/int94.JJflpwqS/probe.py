"""Attach to existing perception and planning topics on the INT93 private graph."""
import argparse
from collections import Counter, defaultdict, deque
import json
import math
import os
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import LivelinessPolicy, QoSProfile, qos_check_compatible, QoSCompatibility, qos_profile_sensor_data
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py.point_cloud2 import read_points
from tf2_ros import Buffer, TransformListener, TransformException

CLOUD = "sensor_msgs/msg/PointCloud2"
PRED = "autoware_perception_msgs/msg/PredictedObjects"
DEST = "/perception/object_recognition/objects"
DEFAULT_RAW = "/int93/lidar/raw"
DETECTED = {"DetectedObjects", "DetectedObjectsWithFeature", "TrackedObjects", "PredictedObjects"}
CONTROL = {"CtrlCmd", "Control", "AckermannControlCommand", "GearCommand", "ActuationCommandStamped", "VehicleCommand"}
VEHICLE_KEYS = ("wheel_radius", "wheel_width", "wheel_base", "wheel_tread", "front_overhang",
                "rear_overhang", "left_overhang", "right_overhang", "vehicle_height", "max_steer_angle")
POSE_TOPIC = "/localization/kinematic_state"


def emit(event, **values):
    print(json.dumps({"event": event, "observed_ns": time.time_ns(), **values},
                     separators=(",", ":"), allow_nan=False), flush=True)


def stamp(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def field_description(msg):
    return [[f.name, f.offset, f.datatype, f.count] for f in msg.fields]


def cloud_stats(msg):
    names = ("x", "y", "z")
    count = msg.width * msg.height
    sample = {"points": count, "frame": msg.header.frame_id, "stamp_ns": stamp(msg),
              "point_step": msg.point_step, "fields": field_description(msg)}
    if not set(names) <= {f.name for f in msg.fields} or not count:
        return sample
    # Organized rows may have padding. Counts are still available for such messages.
    if msg.row_step != msg.point_step * msg.width:
        sample["xyz_status"] = "ROW_PADDING"
        return sample
    points = read_points(msg, field_names=names, skip_nans=False)
    z = np.asarray(points["z"])
    xyz_finite = np.isfinite(points["x"]) & np.isfinite(points["y"]) & np.isfinite(z)
    sample["finite_xyz"] = int(xyz_finite.sum())
    if xyz_finite.any():
        sample["z_quantiles_m"] = [float(v) for v in np.quantile(z[xyz_finite], [0.05, 0.50, 0.95])]
    return sample


def endpoint(info):
    return "/".join((info.node_namespace.rstrip("/"), info.node_name))


def pose_values(pose):
    p, q = pose.position, pose.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    return [p.x, p.y, p.z, yaw]


def object_boxes(objects):
    boxes = []
    for obj in objects:
        obj = getattr(obj, "object", obj)
        kin = obj.kinematics
        cov = getattr(kin, "initial_pose_with_covariance", None) or getattr(kin, "pose_with_covariance", None)
        if cov is None:
            continue
        dim = obj.shape.dimensions
        data = [*pose_values(cov.pose), dim.x, dim.y, dim.z]
        if all(map(math.isfinite, data)) and min(data[4:]) > 0.0:
            boxes.append(data)
    return boxes


def map_boxes(boxes, transform):
    tx, ty, tz = transform["translation"]
    qx, qy, qz, qw = transform["rotation_xyzw"]
    heading = math.atan2(2*(qw*qz + qx*qy), 1-2*(qy*qy + qz*qz))
    out = []
    for x, y, z, yaw, length, width, height in boxes:
        # R(q) p = p + w*(2*q_vec x p) + q_vec x (2*q_vec x p).
        u = 2*(qy*z-qz*y)
        v = 2*(qz*x-qx*z)
        w = 2*(qx*y-qy*x)
        out.append([x+qw*u+qy*w-qz*v+tx, y+qw*v+qz*u-qx*w+ty, z+qw*w+qx*v-qy*u+tz,
                    yaw+heading, length, width, height])
    return out


def valid_prediction(msg):
    if stamp(msg) <= 0 or msg.header.frame_id != "map":
        return False
    ids = [bytes(obj.object_id.uuid) for obj in msg.objects]
    if len(set(ids)) != len(ids) or any(not any(uid) for uid in ids):
        return False
    for obj in msg.objects:
        kin = obj.kinematics
        pose = kin.initial_pose_with_covariance.pose
        dim = obj.shape.dimensions
        values = [*pose_values(pose), dim.x, dim.y, dim.z]
        q = pose.orientation
        quaternion = (q.x, q.y, q.z, q.w)
        if (not all(map(math.isfinite, [*values, *quaternion])) or not any(quaternion)
                or min(values[4:]) <= 0 or not obj.classification):
            return False
        if not any(len(pred.path) > 1 and math.isfinite(pred.confidence)
                   and pred.confidence > 0.0 and
                   all(math.isfinite(v) for p in pred.path for v in pose_values(p))
                   for pred in kin.predicted_paths):
            return False
    return True


class Probe(Node):
    def __init__(self, args):
        super().__init__("int94_live_probe", namespace="/int94",
                         enable_rosout=False, start_parameter_services=False)
        self.args = args
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self, spin_thread=False)
        self.watches = {}
        self.graph_state = {}
        self.raw_clouds = {}
        self.filtered_clouds = defaultdict(dict)
        self.measures = defaultdict(lambda: deque(maxlen=120))
        self.pairs = defaultdict(lambda: deque(maxlen=120))
        self.predictions = {}
        self.ego_stamps = deque(maxlen=64)
        self.stats = Counter()
        self.geometry = {}
        self.relay = None
        self.relay_source = None
        self.relay_qos = QoSProfile(depth=10, liveliness=LivelinessPolicy.AUTOMATIC)
        self.relay_note = "NO_VALIDATED_TRACKING_PREDICTION_CHAIN"
        self.last_scan = None
        self.vehicle_sources = {}
        self.parameter_clients = {}
        self.parameter_requested = set()
        self.observer_proc = Path(os.environ["INT94_OBSERVER_PROC"])
        self.diagnostics = Path(os.environ["INT94_STAGE"]) / "out/diagnostics.json"
        self.last_publish_check = 0.0
        self.create_timer(1.0, self.scan)
        self.create_timer(0.2, self.snapshot)

    def reject_control(self, topics):
        for name, types in topics.items():
            unsafe = name in ("/ctrl_cmd", "/traffic_light_control") or name.startswith(
                ("/control/", "/vehicle/command/", "/actuation/"))
            unsafe |= any(t.rsplit("/", 1)[-1] in CONTROL for t in types)
            if unsafe and self.count_publishers(name):
                emit("guard", topic=name, reason="CONTROL_WRITER_PRESENT")
                raise RuntimeError("control writer detected: " + name)

    def inspect(self, name, types):
        pubs = self.get_publishers_info_by_topic(name)
        subs = self.get_subscriptions_info_by_topic(name)
        return {"types": types, "publishers": [endpoint(x) for x in pubs],
                "subscribers": [endpoint(x) for x in subs]}

    def scan(self):
        try:
            wait_channel = (self.observer_proc / "wchan").read_text().strip()
            diag_mtime = self.diagnostics.stat().st_mtime_ns
        except OSError:
            wait_channel, diag_mtime = None, None
        emit("observer_health", pid=int(self.observer_proc.name), wchan=wait_channel,
             diagnostics_mtime_ns=diag_mtime)
        topics = dict(self.get_topic_names_and_types())
        self.reject_control(topics)
        nodes = self.get_node_names_and_namespaces()
        if nodes.count(("int94_live_probe", "/int94")) != 1:
            raise RuntimeError("INT94 observer is not unique")
        observers = [(n, ns) for n, ns in nodes if n == "observer" and ns == "/int93"]
        planners = [(n, ns) for n, ns in nodes if n == "behavior_path_planner"]
        if len(observers) != 1 or len(planners) > 1:
            raise RuntimeError("Expected one INT93 observer and at most one behavior planner")
        raw = self.args.raw
        filters = []
        ground = {}
        raw_sources = self.get_subscriptions_info_by_topic(raw)
        for entry in raw_sources:
            if entry.node_namespace == "/int94":
                continue
            walked = self.get_publisher_names_and_types_by_node(entry.node_name, entry.node_namespace)
            cloud_outputs = [topic for topic, types in walked if CLOUD in types and topic != raw]
            if cloud_outputs:
                filters.append(endpoint(entry))
            for topic in cloud_outputs:
                pubs = self.get_publishers_info_by_topic(topic)
                if len(pubs) == 1 and endpoint(pubs[0]) == endpoint(entry):
                    explicit = topic == self.args.filtered
                    like_ground = "ground" in (entry.node_name + " " + topic).lower()
                    if explicit or like_ground:
                        ground[topic] = endpoint(entry)
        for name, namespace in nodes:
            if name in ("behavior_path_planner", "robot_state_publisher", "mission_planner",
                        "global_parameter_loader", "global_params"):
                self.read_vehicle(name, namespace)
        relevant = {raw, *ground, DEST, POSE_TOPIC, "/tf", "/tf_static",
                    "/perception/traffic_light_recognition/traffic_signals"}
        roles = {raw: "raw", **dict.fromkeys(ground, "filtered")}
        for topic, types in topics.items():
            if len(types) != 1:
                continue
            kind = types[0].rsplit("/", 1)[-1]
            if kind in DETECTED:
                roles[topic] = kind
            elif topic == POSE_TOPIC:
                roles[topic] = "ego"
            elif topic.startswith("/planning/") and (
                    "/path_candidate/" in topic or "/path_reference/" in topic or
                    topic.endswith(("/path_with_lane_id", "/trajectory"))):
                if kind in ("Path", "PathWithLaneId", "Trajectory"):
                    roles[topic] = "path"
            if topic in roles and topic not in self.watches:
                try:
                    cls = get_message(types[0])
                except (ImportError, AttributeError, ValueError) as err:
                    emit("diagnostic", topic=topic, reason=str(err))
                    continue
                self.watches[topic] = self.create_subscription(
                    cls, topic, lambda m, t=topic, role=roles[topic]: self.receive(t, role, m),
                    qos_profile_sensor_data)
        graph = {topic: self.inspect(topic, topics.get(topic, [])) for topic in sorted(relevant | roles.keys())}
        graph["raw_filter_edges"] = ground
        graph["raw_consumers_with_cloud_output"] = filters
        self.graph_state = graph
        if graph != self.last_scan:
            emit("graph", data=graph)
            self.last_scan = graph

    def read_vehicle(self, name, namespace):
        node = namespace.rstrip("/") + "/" + name
        if node not in self.parameter_clients:
            self.parameter_clients[node] = self.create_client(GetParameters, node + "/get_parameters")
        client = self.parameter_clients[node]
        if node in self.parameter_requested or not client.service_is_ready():
            return
        self.parameter_requested.add(node)
        request = GetParameters.Request()
        request.names = ["vehicle_model", *VEHICLE_KEYS, *["vehicle_info."+k for k in VEHICLE_KEYS]]
        if name == "robot_state_publisher":
            request.names.append("robot_description")
        future = client.call_async(request)
        future.add_done_callback(lambda f: self.vehicle_reply(node, request.names, f))

    def vehicle_reply(self, node, names, future):
        response = future.result()
        if response is None:
            return
        data = {}
        fields = {1:"bool_value", 2:"integer_value", 3:"double_value", 4:"string_value"}
        for name, value in zip(names, response.values):
            if name == "robot_description" and value.type == 4:
                try:
                    root = ET.fromstring(value.string_value)
                    data["lidar_joints"] = [{"name": joint.get("name"), "type": joint.get("type"),
                                            "parent": joint.find("parent").get("link"),
                                            "child": joint.find("child").get("link"),
                                            "origin": joint.find("origin").attrib if joint.find("origin") is not None else {}}
                                           for joint in root.findall("joint")
                                           if joint.find("parent") is not None and joint.find("child") is not None and
                                           any(label in (joint.get("name","")+" "+joint.find("child").get("link","")).lower()
                                               for label in ("lidar", "velodyne", "pandar", "ouster"))]
                except ET.ParseError as err:
                    data["robot_description_error"] = str(err)
            elif value.type in fields:
                data[name] = getattr(value, fields[value.type])
        self.vehicle_sources[node] = data
        emit("vehicle", node=node, parameters=data)

    def transform(self, source, target, time_ns):
        if source == target:
            return {"translation": [0.0, 0.0, 0.0], "rotation_xyzw": [0.0, 0.0, 0.0, 1.0]}
        tf = self.tf.lookup_transform(target, source, Time(nanoseconds=time_ns), timeout=Duration())
        v, q = tf.transform.translation, tf.transform.rotation
        return {"translation": [v.x, v.y, v.z], "rotation_xyzw": [q.x, q.y, q.z, q.w]}

    def receive(self, topic, role, msg):
        self.stats[topic] += 1
        now = time.monotonic()
        self.measures[topic].append(now)
        if role == "raw":
            if self.count_publishers(topic) != 1:
                return
            frame, ts = msg.header.frame_id, stamp(msg)
            try:
                sample = cloud_stats(msg)
            except (ValueError, TypeError, AssertionError) as err:
                emit("diagnostic", topic=topic, reason=str(err))
                return
            self.raw_clouds[ts] = sample
            if len(self.raw_clouds) > 120:
                self.raw_clouds.pop(next(iter(self.raw_clouds)))
            for filtered_topic, pending in self.filtered_clouds.items():
                if ts in pending:
                    self.pair(filtered_topic, sample, pending.pop(ts))
            if self.stats[topic] == 1 or self.stats[topic] % 20 == 0:
                tf_data = {}
                for parent in ("base_link", "map"):
                    try:
                        if not frame or ts <= 0:
                            raise ValueError("Cloud lacks frame or source timestamp")
                        tf_data[parent] = self.transform(frame, parent, ts)
                    except (TransformException, ValueError) as err:
                        tf_data[parent] = {"error": str(err)}
                self.geometry["lidar"] = {"frame": frame, "stamp_ns": ts, "transforms": tf_data}
                emit("raw_cloud", topic=topic, data=sample, tf=tf_data)
        elif role == "filtered":
            if topic not in self.graph_state.get("raw_filter_edges", {}) or self.count_publishers(topic) != 1:
                return
            try:
                data = cloud_stats(msg)
            except (ValueError, TypeError, AssertionError) as err:
                emit("diagnostic", topic=topic, reason=str(err))
                return
            ts = data["stamp_ns"]
            src = self.raw_clouds.get(ts)
            if src:
                self.pair(topic, src, data)
            else:
                pending = self.filtered_clouds[topic]
                pending[ts] = data
                if len(pending) > 120:
                    pending.pop(next(iter(pending)))
        elif role in DETECTED:
            objects = getattr(msg, "objects", getattr(msg, "feature_objects", []))
            boxes = object_boxes(objects)
            frame, ts = msg.header.frame_id, stamp(msg)
            transformed = []
            if frame and ts > 0:
                try:
                    transformed = map_boxes(boxes, self.transform(frame, "map", ts))
                except TransformException:
                    pass
            self.geometry[topic] = {"role": role, "count": len(objects), "frame": frame, "boxes": boxes,
                                    "map_boxes": transformed, "stamp_ns": ts}
            if role == "PredictedObjects":
                self.consider_prediction(topic, msg)
        elif role == "ego" and msg.header.frame_id == "map":
            values = pose_values(msg.pose.pose)
            if all(map(math.isfinite, values)):
                self.geometry["ego"] = values
                if stamp(msg) > 0:
                    self.ego_stamps.append((now, stamp(msg)))
        elif role == "path" and msg.header.frame_id == "map":
            points = [pose_values(getattr(p, "point", p).pose) for p in msg.points]
            if all(math.isfinite(v) for p in points for v in p):
                self.geometry[topic] = {"role": "path", "points": points}
        self.geometry[topic + ":observed"] = now

    def pair(self, topic, src, data):
        count = src["points"]
        if not count or src["stamp_ns"] <= 0:
            return
        pair = {"stamp_ns": data["stamp_ns"], "raw_points": count,
                "filtered_points": data["points"], "removed_fraction": 1-data["points"]/count,
                "raw_frame": src["frame"], "filtered_frame": data["frame"],
                "raw_z_quantiles_m": src.get("z_quantiles_m"),
                "filtered_z_quantiles_m": data.get("z_quantiles_m")}
        first = not self.pairs[topic]
        self.pairs[topic].append(pair)
        if first or self.stats[topic] % 20 == 0:
            emit("cloud_pair", topic=topic, data=pair)

    def producer_ok(self, topic):
        if self.count_publishers(topic) != 1:
            return False
        publishers = self.get_publishers_info_by_topic(topic)
        if len(publishers) != 1:
            return False
        node = publishers[0]
        if "map_based_prediction" not in node.node_name.lower():
            return False
        inputs = self.get_subscriber_names_and_types_by_node(node.node_name, node.node_namespace)
        upstream = [(name, self.get_publishers_info_by_topic(name)) for name, types in inputs
                    if "autoware_perception_msgs/msg/TrackedObjects" in types]
        for track_topic, pubs in upstream:
            if len(pubs) != 1 or "track" not in pubs[0].node_name.lower() or not self.stats[track_topic]:
                continue
            tracker = pubs[0]
            inputs = self.get_subscriber_names_and_types_by_node(tracker.node_name, tracker.node_namespace)
            if any("autoware_perception_msgs/msg/DetectedObjects" in types and
                   self.count_publishers(name) == 1 and self.stats[name] for name, types in inputs):
                return True
        return False

    def consider_prediction(self, topic, msg):
        if topic == DEST:
            return
        recent_ego = [ts for arrival, ts in self.ego_stamps if time.monotonic()-arrival < 2.0]
        valid = (valid_prediction(msg) and len(recent_ego) >= 2 and
                 min(recent_ego) <= stamp(msg) <= max(recent_ego))
        previous, positive = self.predictions.get(topic, (0, 0))
        if not valid or stamp(msg) <= previous:
            self.predictions[topic] = (previous, 0)
            self.relay_note = "PREDICTION_FRAME_STAMP_SHAPE_OR_TRACK_INVALID"
            return
        self.predictions[topic] = (stamp(msg), positive + bool(msg.objects))
        if self.args.audit_only:
            self.relay_note = "AUDIT_ONLY"
            return
        if self.relay is None and positive >= 1 and msg.objects and self.producer_ok(topic):
            if self.count_publishers(DEST):
                self.relay_note = "EXISTING_PREDICTED_OBJECTS_PUBLISHER_REUSED"
                return
            subscribers = self.get_subscriptions_info_by_topic(DEST)
            planners = [s for s in subscribers if s.node_name == "behavior_path_planner"]
            if (len(planners) != 1 or any(s.topic_type != PRED for s in subscribers) or
                    any(qos_check_compatible(self.relay_qos, s.qos_profile).compatibility
                        != QoSCompatibility.OK for s in subscribers)):
                self.relay_note = "DESTINATION_TYPE_OR_QOS_NOT_PROVEN_COMPATIBLE"
                return
            self.relay = self.create_publisher(get_message(PRED), DEST, self.relay_qos)
            self.relay_source = topic
            self.last_publish_check = time.monotonic()
            emit("relay", source=topic, destination=DEST, status="CONNECTED_READ_ONLY_PLANNING")
        if self.relay is None or self.relay_source != topic:
            return
        if time.monotonic() - self.last_publish_check > 0.5:
            self.last_publish_check = time.monotonic()
            endpoints = self.get_publishers_info_by_topic(DEST)
            if (len(endpoints) != 1 or endpoint(endpoints[0]) != "/int94/int94_live_probe"
                    or not self.producer_ok(topic)):
                self.destroy_publisher(self.relay)
                self.relay = None
                self.relay_note = "RELAY_REMOVED_SOURCE_OR_DESTINATION_CHANGED"
                emit("relay", source=topic, destination=DEST, status=self.relay_note)
                return
        self.relay.publish(msg)
        self.stats["forwarded_predicted_objects"] += 1
        self.relay_note = "CONNECTED_ORIGINAL_PREDICTED_OBJECTS"

    def snapshot(self):
        now = time.monotonic()
        keys = {k for k in self.geometry if k != "ego" and not k.endswith(":observed")}
        fresh = {k: self.geometry[k] for k in keys
                 if k == "lidar" or now-self.geometry.get(k+":observed", 0.0) < 2.0}
        ego = self.geometry.get("ego") if now-self.geometry.get(POSE_TOPIC+":observed", 0.0) < 2.0 else None
        emit("frame", ego=ego, outputs=fresh)

    def report(self):
        rates = {k: (len(v)-1)/(v[-1]-v[0]) for k,v in self.measures.items()
                 if len(v)>1 and v[-1]>v[0]}
        pairs = {k: {"count": len(v), "positive_removals": sum(p["removed_fraction"] > 0 for p in v),
                      "negative_removals": sum(p["removed_fraction"] < 0 for p in v),
                      "range_removed_fraction": [min(p["removed_fraction"] for p in v),
                                                 max(p["removed_fraction"] for p in v)]}
                 for k,v in self.pairs.items() if v}
        emit("summary", status="PARTIAL", control="CONTROL_BLOCKED", driving_permitted=False, graph=self.graph_state,
             counts=dict(self.stats), hz=rates, cloud_pairs=pairs, lidar=self.geometry.get("lidar"),
             vehicle_runtime_parameters=self.vehicle_sources,
             latest_perception={topic: {k:v for k,v in data.items() if k not in ("boxes", "map_boxes")}
                                for topic,data in self.geometry.items()
                                if isinstance(data,dict) and data.get("role") in DETECTED},
             relay=self.relay_note, relay_source=self.relay_source,
             ground_classification_accuracy="NEEDS_SAME_SCENE_GROUND_TRUTH",
             detection_accuracy="NEEDS_SAME_SCENE_GROUND_TRUTH")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--raw", default=DEFAULT_RAW)
    parser.add_argument("--filtered", help="Exact already-running RANSAC output topic")
    parser.add_argument("--seconds", type=float, default=15.0)
    parser.add_argument("--audit-only", action="store_true")
    parser.add_argument("--follow", action="store_true", help="Keep recording until interrupted")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 2 <= args.seconds <= 120:
        parser.error("--seconds must be within 2 to 120")
    rclpy.init(args=[])
    node = Probe(args)
    start = time.monotonic()
    next_report = start + args.seconds
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() >= next_report:
                node.report()
                if not (args.follow or node.relay is not None):
                    break
                next_report += args.seconds
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
