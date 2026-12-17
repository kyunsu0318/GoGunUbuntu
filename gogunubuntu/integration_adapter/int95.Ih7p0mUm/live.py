"""Non-actuating observation of the existing INT93 graph, with exact-stamp LiDAR preview."""
import argparse
from collections import Counter, deque
import json
import math
from pathlib import Path
import re
import time

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rcl_interfaces.msg import Log
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener, TransformException

RAW = "/int93/lidar/raw"
PREVIEW = "/int95/lidar/time_ready"
SIGNALS = "/perception/traffic_light_recognition/traffic_signals"
PREDICTED = "/perception/object_recognition/objects"
FINAL = "/planning/trajectory"
ROUTE = "/planning/mission_planning/route"
MOUNT_PARENT = "base_link"
CLOUD_FRAME = "Lidar3D-4"
MOUNT = (0.425, 0.021, 0.600)
CONTROL = {"CtrlCmd", "Control", "AckermannControlCommand", "GearCommand", "ActuationCommandStamped"}
PACKAGES = ("autoware_launch", "tier4_perception_launch", "autoware_ground_segmentation",
            "autoware_euclidean_cluster", "autoware_multi_object_tracker", "autoware_map_based_prediction",
            "autoware_probabilistic_occupancy_grid_map", "autoware_pointcloud_preprocessor")


def emit(event, **data):
    print(json.dumps({"event":event,"observed_ns":time.time_ns(),**data},
                     separators=(",",":"),allow_nan=False), flush=True)


def stamp(msg):
    t = msg.header.stamp if hasattr(msg, "header") else msg.stamp
    return t.sec*1_000_000_000+t.nanosec


def probe_queue(queue, now, lookup, success, expire, timeout):
    """Resolve original cloud stamps asynchronously, never using latest TF as a substitute."""
    for _ in range(len(queue)):
        inserted, message, initial = queue.popleft()
        try:
            transforms = lookup(message)
        except TransformException as failure:
            if now-inserted < timeout:
                queue.append((inserted,message,initial))
            else:
                expire(message, str(initial), str(failure))
        else:
            success(message, transforms, initial is not None)


def inventory():
    data = {}
    for pkg in PACKAGES:
        try:
            folder = Path(get_package_share_directory(pkg))
        except PackageNotFoundError:
            data[pkg] = {"installed":False}
            continue
        launch_files = [p for p in folder.rglob("*.launch.*") if "test" not in p.parts]
        launch_interfaces = {}
        for launch in launch_files:
            relative = launch.relative_to(folder).as_posix()
            if not any(part in relative.lower() for part in (
                    "perception", "ground", "cluster", "track", "prediction", "occupancy")):
                continue
            if launch.suffix == ".xml":
                import xml.etree.ElementTree as ET
                try:
                    root = ET.parse(launch).getroot()
                    launch_interfaces[relative] = {
                        "arguments": [{"name": tag.get("name"), "default":tag.get("default"),
                                       "description":tag.get("description")}
                                      for tag in root.findall("arg")],
                        "included_launches": [tag.get("file") for tag in root.iter("include")]}
                except ET.ParseError:
                    continue
        data[pkg] = {"installed":True, "share":str(folder),
                     "launch_files":sorted(p.relative_to(folder).as_posix() for p in launch_files),
                     "xml_interfaces":launch_interfaces}
    return data


class Observer(Node):
    def __init__(self, args):
        super().__init__("live_probe", namespace="/int95", enable_rosout=False, start_parameter_services=False)
        self.args = args
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self, spin_thread=False)
        self.latch = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.queue = deque(maxlen=32)
        self.counts = Counter()
        self.streams = {}
        self.traffic = {}
        self.native_coverage = {}
        self.edges = {}
        self.preview = None
        self.graph = {}
        self.planner_inputs = {}
        self.route = {}
        self.watch = {}
        self.last_graph = None
        self.create_subscription(PointCloud2, RAW, self.cloud, qos_profile_sensor_data)
        self.create_subscription(TFMessage, "/tf_static", self.static_edges, self.latch)
        self.create_subscription(TFMessage, "/tf", self.dynamic_edges, qos_profile_sensor_data)
        self.create_subscription(Log, "/rosout", self.log, qos_profile_sensor_data)
        self.create_timer(0.025, self.retry)
        self.create_timer(1.0, self.scan)

    def observe_edges(self, msg, source):
        for t in msg.transforms:
            if len(self.edges) >= 100 and (source, t.header.frame_id, t.child_frame_id) not in self.edges:
                continue
            v, q = t.transform.translation, t.transform.rotation
            values = [v.x,v.y,v.z,q.x,q.y,q.z,q.w]
            if all(map(math.isfinite, values)):
                self.edges[source,t.header.frame_id,t.child_frame_id] = {
                    "topic":source,"parent":t.header.frame_id,"child":t.child_frame_id,
                    "stamp_ns":stamp(t),"xyz_quaternion":values}

    def static_edges(self, msg):
        self.observe_edges(msg, "/tf_static")

    def dynamic_edges(self, msg):
        self.observe_edges(msg, "/tf")

    def log(self, msg):
        if "signal_bridge" in msg.name:
            match = re.search(r"LIVE SIGNALS:\s*(\d+)/(\d+)", msg.msg)
            if match:
                self.native_coverage = {"fresh":int(match[1]), "required":int(match[2]),
                                        "logger":msg.name, "received_ns":time.time_ns()}

    def static_matches(self):
        existing = self.edges.get(("/tf_static", MOUNT_PARENT,CLOUD_FRAME))
        if not existing:
            return False
        raw = existing["xyz_quaternion"]
        # Compare at the saved calibration's millimetre precision.
        return (all(abs(x-y) <= 0.0005 for x,y in zip(raw[:3],MOUNT)) and
                all(abs(v) <= 1e-8 for v in raw[3:6]) and abs(abs(raw[6])-1.0) <= 1e-8)

    def transforms(self, msg):
        ts = Time(nanoseconds=stamp(msg))
        return [self.tf.lookup_transform(target,msg.header.frame_id,ts)
                for target in ("base_link","map")]

    def cloud(self, msg):
        self.counts["cloud_received"] += 1
        if msg.header.frame_id != CLOUD_FRAME or stamp(msg) <= 0 or not msg.width*msg.height:
            self.counts["cloud_invalid_frame_stamp_or_shape"] += 1
            return
        try:
            transforms = self.transforms(msg)
        except TransformException as err:
            if len(self.queue) == self.queue.maxlen:
                self.counts["cloud_queue_overflow"] += 1
            self.counts["cloud_initial_tf_unavailable"] += 1
            self.queue.append((time.monotonic(),msg,str(err)))
        else:
            self.ready(msg,transforms,False)

    def ready(self, msg, transforms, delayed):
        key = "cloud_exact_tf_after_wait" if delayed else "cloud_exact_tf_at_arrival"
        self.counts[key] += 1
        if self.counts[key] == 1:
            emit("cloud_transform", stamp_ns=stamp(msg), delayed=delayed,
                 transform_stamps_ns=[stamp(t) for t in transforms])
        if not self.args.preview_cloud or not self.static_matches() or self.count_publishers(RAW) != 1:
            return
        expected = 1 if self.preview else 0
        if self.count_publishers(PREVIEW) != expected:
            if self.preview:
                self.destroy_publisher(self.preview)
                self.preview = None
            return
        if self.preview is None:
            self.preview = self.create_publisher(PointCloud2, PREVIEW, qos_profile_sensor_data)
        self.preview.publish(msg)
        self.counts["cloud_preview_forwarded_original_stamp"] += 1

    def expired(self, msg, initial, final):
        self.counts["cloud_exact_tf_expired"] += 1
        if self.counts["cloud_exact_tf_expired"] in (1, 10, 50):
            emit("cloud_tf_expired", stamp_ns=stamp(msg), initial=initial, final=final)

    def retry(self):
        probe_queue(self.queue,time.monotonic(),self.transforms,self.ready,self.expired,self.args.wait_tf)

    def scan(self):
        topics = dict(self.get_topic_names_and_types())
        for topic, types in topics.items():
            command = topic in ("/ctrl_cmd","/traffic_light_control") or topic.startswith((
                "/control/command/","/vehicle/command/","/actuation/"))
            command |= any(t.rsplit("/",1)[-1] in CONTROL for t in types)
            if command and self.count_publishers(topic):
                emit("guard", reason="CONTROL_PUBLISHER_PRESENT", topic=topic)
                raise RuntimeError("Actuation command writer present in the private graph")
        planners = [(n,ns) for n,ns in self.get_node_names_and_namespaces() if n == "behavior_path_planner"]
        self.planner_inputs = {t: {"publishers":self.count_publishers(t),"types":ty}
                               for n,ns in planners
                               for t,ty in self.get_subscriber_names_and_types_by_node(n,ns)
                               if not t.endswith("/parameter_events")}
        fixed = {RAW,ROUTE,PREDICTED,SIGNALS,FINAL,"/map/pointcloud_map","/map/vector_map",
                 "/localization/kinematic_state","/perception/occupancy_grid_map/map"}
        stages = {}
        for topic,types in topics.items():
            if len(types) != 1:
                continue
            leaf = types[0].rsplit("/",1)[-1]
            if leaf in ("DetectedObjects","DetectedObjectsWithFeature","TrackedObjects","PredictedObjects"):
                stages[topic] = leaf
            elif leaf == "PointCloud2" and topic != RAW and "ground" in topic.lower():
                stages[topic] = leaf
            if topic in (ROUTE,SIGNALS,FINAL) or topic in stages:
                if topic not in self.watch:
                    qos = self.latch if topic == ROUTE else qos_profile_sensor_data
                    try:
                        cls = get_message(types[0])
                    except (ValueError,ImportError,AttributeError) as err:
                        emit("type_unavailable", topic=topic, error=str(err))
                        continue
                    self.watch[topic] = self.create_subscription(
                        cls,topic,lambda m,t=topic:self.sample(t,m),qos)
        self.graph = {}
        for topic in sorted(fixed | stages.keys()):
            self.graph[topic] = {"types":topics.get(topic,[]),
                                 "publishers":[n.node_namespace.rstrip("/")+"/"+n.node_name
                                               for n in self.get_publishers_info_by_topic(topic)],
                                 "subscribers":[n.node_namespace.rstrip("/")+"/"+n.node_name
                                                for n in self.get_subscriptions_info_by_topic(topic)]}
        if self.last_graph != self.graph:
            emit("graph", streams=self.graph, planner_inputs=self.planner_inputs)
            self.last_graph = self.graph

    def sample(self, topic, msg):
        self.counts[topic] += 1
        if topic == SIGNALS:
            elements = {str(g.traffic_light_group_id):[e.color for e in g.elements]
                        for g in msg.traffic_light_groups}
            self.traffic = {"stamp_ns":stamp(msg),"colors":elements,
                            "observed_groups":len(elements),
                            "unknown_groups":[gid for gid,colors in elements.items() if not any(colors)]}
        elif topic == ROUTE:
            self.route = {"stamp_ns":stamp(msg),"frame":msg.header.frame_id,
                          "preferred_lanelets":[s.preferred_primitive.id for s in msg.segments]}
        elif topic == FINAL:
            values = [(p.pose.position.x,p.pose.position.y,p.pose.position.z,p.longitudinal_velocity_mps)
                      for p in msg.points]
            valid = bool(len(values)>1 and msg.header.frame_id=="map"
                         and stamp(msg)>0 and all(math.isfinite(v) for p in values for v in p))
            if valid:
                self.counts["final_valid_map_trajectory"] += 1
            self.streams[topic] = {"points":len(values),"frame":msg.header.frame_id,"stamp_ns":stamp(msg),
                                   "valid":valid,"end_speed_mps":values[-1][-1] if valid else None,
                                   "max_abs_speed_mps":max(abs(p[-1]) for p in values) if valid else None}
        else:
            objects = getattr(msg,"objects",getattr(msg,"feature_objects",[]))
            if objects:
                self.counts[topic+":nonempty"] += 1
            self.streams[topic] = {"stamp_ns":stamp(msg),"frame":msg.header.frame_id,"objects":len(objects)}
            if hasattr(msg,"width"):
                self.streams[topic]["points"] = msg.width*msg.height

    def report(self):
        emit("summary", status="PARTIAL",counts=dict(self.counts),latest_streams=self.streams,
             graph=self.graph, planner_inputs=self.planner_inputs, route=self.route,
             signal_topic=self.traffic,native_coverage_log=self.native_coverage,tf_edges=list(self.edges.values()),
             static_lidar_matches_saved_mount_numbers=self.static_matches(),
             cloud_pending=len(self.queue),
             predicted_planner_subscription=self.graph.get(PREDICTED,{}).get("subscribers",[]),
             control="CONTROL_BLOCKED",driving_permitted=False)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--seconds",type=float,default=20.0)
    p.add_argument("--wait-tf",type=float,default=2.0)
    p.add_argument("--preview-cloud",action="store_true")
    args = p.parse_args()
    if not 0 < args.wait_tf <= 3 or not 2 <= args.seconds <= 180:
        p.error("Use a bounded observation interval")
    emit("installed_perception_inventory",packages=inventory())
    rclpy.init(args=[])
    node = Observer(args)
    try:
        until = time.monotonic()+args.seconds
        while rclpy.ok() and time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=0.1)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=="__main__":
    main()
