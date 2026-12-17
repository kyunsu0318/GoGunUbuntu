"""Receive MORAI Native telemetry. No vehicle, traffic-light or route writer."""
import json
import math
import os
import time

import rclpy
from morai_ros2_msgs.msg import EgoVehicleStatus, GetTrafficLightStatus, ObjectStatusList
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from city30_velocity_estimator import VelocityEstimator


def vector(v):
    return [v.x, v.y, v.z]


def emit(kind, data):
    print(json.dumps({"kind": kind, "sent_ns": time.time_ns(), **data}, separators=(",", ":"), allow_nan=False), flush=True)


class Reader(Node):
    def __init__(self):
        super().__init__("native_reader_" + os.environ["INT93_SESSION"], namespace="/int93",
                         enable_rosout=False, start_parameter_services=False)
        self.estimator = VelocityEstimator()
        self.ego_window = None
        self.last_ego = 0.0
        self.last_objects = 0.0
        self.bad_sources = ()
        self.create_subscription(EgoVehicleStatus, "/ego_vehicle_status", self.ego, qos_profile_sensor_data)
        self.create_subscription(ObjectStatusList, "/object_status", self.objects, qos_profile_sensor_data)
        self.create_subscription(GetTrafficLightStatus, "/traffic_light_status", self.signal, qos_profile_sensor_data)
        self.create_timer(0.5, self.audit)

    def audit(self):
        topics = dict(self.get_topic_names_and_types())
        native_topics = ("/ego_vehicle_status", "/object_status", "/traffic_light_status")
        control_types = {"CtrlCmd", "Control", "ActuationCommandStamped", "GearCommand"}
        controls = [topic for topic, types in topics.items()
                    if topic in ("/ctrl_cmd", "/traffic_light_control")
                    or topic.startswith(("/control/", "/vehicle/command/"))
                    or any(t.rsplit("/", 1)[-1] in control_types for t in types)]
        self.bad_sources = tuple(t for t in controls if self.count_publishers(t))
        emit("native_graph", {"control_writers": self.bad_sources,
                              "types": {t: topics.get(t, []) for t in native_topics},
                              "ego_publishers": self.count_publishers("/ego_vehicle_status"),
                              "object_publishers": self.count_publishers("/object_status"),
                              "signal_publishers": self.count_publishers("/traffic_light_status")})
        if self.bad_sources:
            raise RuntimeError("Competing control writer detected in the MORAI ROS graph")

    def ego(self, msg):
        now = time.monotonic()
        if self.bad_sources or self.count_publishers("/ego_vehicle_status") != 1:
            self.estimator = VelocityEstimator()
            self.ego_window = None
            return
        x, y, z = vector(msg.position)
        yaw = math.radians(msg.heading)
        raw_speed = math.hypot(msg.velocity.x, msg.velocity.y)
        estimate = self.estimator.update(x, y, yaw, now, raw_speed)
        if not all(map(math.isfinite, (x, y, z, yaw, raw_speed))):
            self.ego_window = None
            return
        # Same near-zero criterion used in the hyojun estimator.
        stationary = estimate is not None and max(raw_speed, math.hypot(*estimate[:2])) < 0.02
        if not stationary:
            self.ego_window = None
        elif self.ego_window is None:
            self.ego_window = now
        if now - self.last_ego >= 0.1:
            emit("ego", {"position": [x, y, z, yaw], "frame": msg.header.frame_id, "ego_id": msg.unique_id,
                         "raw_speed_mps": raw_speed, "estimate": estimate,
                         "stopped_for_s": now-self.ego_window if self.ego_window is not None else 0.0})
            self.last_ego = now

    def objects(self, msg):
        now = time.monotonic()
        if self.count_publishers("/object_status") != 1 or now-self.last_objects < 0.2:
            return
        boxes = []
        for obj in (*msg.npc_list, *msg.pedestrian_list, *msg.obstacle_list):
            pose = [*vector(obj.position), math.radians(obj.heading)]
            size = vector(obj.size)
            if all(map(math.isfinite, pose + size)) and all(v > 0.0 for v in size):
                boxes.append(pose + size)
        emit("objects", {"frame": msg.header.frame_id, "boxes": boxes})
        self.last_objects = now

    def signal(self, msg):
        if self.count_publishers("/traffic_light_status") == 1:
            emit("signal", {"source_id": msg.traffic_light_index, "code": msg.traffic_light_status})


def main():
    rclpy.init(args=[])
    node = Reader()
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
