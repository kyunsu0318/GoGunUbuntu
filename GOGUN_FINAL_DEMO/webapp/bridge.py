#!/usr/bin/env python3
"""GoGun ROS 2 telemetry bridge.

Read-only vehicle telemetry + RViz goal marker.
This bridge NEVER publishes vehicle control commands or Autoware mission goals.
"""
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


def _speed_kmh(x, y, z=0.0):
    values = (float(x), float(y), float(z))
    if not all(math.isfinite(v) for v in values):
        return None
    return math.sqrt(sum(v * v for v in values)) * 3.6


class Bridge(Node):
    def __init__(self):
        super().__init__("gogun_web_bridge")

        self.lock = threading.RLock()
        self.data = {}
        self.received_at = {}
        self.goal = None
        self.pending_goal = None

        self.expected_frame = os.getenv("GOGUN_FRAME", "map")
        self.odom_topic = os.getenv(
            "GOGUN_ODOM", "/localization/kinematic_state"
        )
        self.morai_status_topic = os.getenv(
            "GOGUN_MORAI_STATUS", "/ego_vehicle_status"
        )
        self.trajectory_topic = os.getenv(
            "GOGUN_TRAJECTORY", "/planning/trajectory"
        )
        self.perception_topic = os.getenv(
            "GOGUN_PERCEPTION_STATUS", "/gogun/perception_status"
        )
        self.route_topic = os.getenv("GOGUN_ROUTE_TOPIC", "/gogun/route_xy")

        sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        reliable_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, sensor_qos
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            "/gogun/goal_markers",
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

        self.create_subscription(
            String, self.perception_topic, self.perception_callback,
            reliable_qos
        )
        self.create_subscription(
            String, self.route_topic, self.route_json_callback,
            reliable_qos
        )

        self.morai_status_available = False
        try:
            from morai_ros2_msgs.msg import EgoVehicleStatus

            self.create_subscription(
                EgoVehicleStatus,
                self.morai_status_topic,
                self.morai_status_callback,
                sensor_qos,
            )
            self.morai_status_available = True
        except (ImportError, AttributeError) as exc:
            self.get_logger().warning(
                "MORAI EgoVehicleStatus subscription unavailable: "
                f"{exc}"
            )

        self.trajectory_available = False
        try:
            from autoware_planning_msgs.msg import Trajectory

            self.create_subscription(
                Trajectory,
                self.trajectory_topic,
                self.trajectory_callback,
                sensor_qos,
            )
            self.trajectory_available = True
        except (ImportError, AttributeError) as exc:
            self.get_logger().warning(
                "Autoware Trajectory subscription unavailable: "
                f"{exc}"
            )

        self.create_timer(0.1, self.publish_pending_marker)

        self.get_logger().info(
            "GoGun bridge ready | read-only telemetry | "
            "vehicle command publishing: DISABLED"
        )
        self.get_logger().info(
            f"Odometry: {self.odom_topic} | "
            f"MORAI status: {self.morai_status_topic} "
            f"(available={self.morai_status_available}) | "
            f"Trajectory: {self.trajectory_topic} "
            f"(available={self.trajectory_available})"
        )

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        record = {
            "x": float(p.x),
            "y": float(p.y),
            "z": float(p.z),
            "frame": str(msg.header.frame_id),
            "speed_kmh": _speed_kmh(v.x, v.y, v.z),
        }
        with self.lock:
            self.data["localization"] = record
            self.received_at["localization"] = time.monotonic()

    def morai_status_callback(self, msg):
        p = msg.position
        v = msg.velocity
        record = {
            "x": float(p.x),
            "y": float(p.y),
            "z": float(p.z),
            "frame": str(msg.header.frame_id),
            "speed_kmh": _speed_kmh(v.x, v.y, v.z),
            "heading": float(msg.heading),
            "accel": float(msg.accel),
            "brake": float(msg.brake),
            "front_steer_angle": float(msg.front_steer_angle),
            "rear_steer_angle": float(msg.rear_steer_angle),
            "cross_track_error": float(msg.cross_track_error),
            "distance_left_lane_boundary": float(
                msg.distance_left_lane_boundary
            ),
            "distance_right_lane_boundary": float(
                msg.distance_right_lane_boundary
            ),
        }
        with self.lock:
            self.data["morai"] = record
            self.received_at["morai"] = time.monotonic()

    def perception_callback(self, msg):
        try:
            raw = json.loads(msg.data)
            record = {
                key: str(raw.get(key, "미수신"))
                for key in ("lane", "signal", "obstacle")
            }
        except (ValueError, TypeError, AttributeError):
            return
        with self.lock:
            self.data["perception"] = record
            self.received_at["perception"] = time.monotonic()

    def _store_route(self, frame_id, points):
        if not isinstance(frame_id, str) or not frame_id:
            return
        if not isinstance(points, list) or len(points) > 20000:
            return

        clean = []
        for point in points:
            try:
                x, y = float(point[0]), float(point[1])
            except (TypeError, ValueError, IndexError):
                return
            if not (math.isfinite(x) and math.isfinite(y)):
                return
            clean.append([x, y])

        if not clean:
            return

        with self.lock:
            self.data["route"] = clean
            self.data["route_frame"] = frame_id
            self.received_at["route"] = time.monotonic()

    def route_json_callback(self, msg):
        try:
            raw = json.loads(msg.data)
            self._store_route(raw.get("frame_id"), raw.get("points"))
        except (ValueError, TypeError, AttributeError):
            return

    def trajectory_callback(self, msg):
        try:
            frame_id = str(msg.header.frame_id)
            points = [
                [float(p.pose.position.x), float(p.pose.position.y)]
                for p in msg.points
            ]
            self._store_route(frame_id, points)
        except (AttributeError, TypeError, ValueError):
            return

    def publish_pending_marker(self):
        with self.lock:
            goal = self.pending_goal
            self.pending_goal = None

        if goal is None:
            return

        marker = Marker()
        marker.header.frame_id = goal["frame_id"]
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "gogun_web_goal"
        marker.id = 1
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose.position.x = goal["x"]
        marker.pose.position.y = goal["y"]
        marker.pose.orientation.z = math.sin(goal["yaw"] / 2.0)
        marker.pose.orientation.w = math.cos(goal["yaw"] / 2.0)
        marker.scale.x = 3.0
        marker.scale.y = 0.7
        marker.scale.z = 0.7
        marker.color.r = 1.0
        marker.color.g = 0.7
        marker.color.b = 0.1
        marker.color.a = 1.0

        array = MarkerArray()
        array.markers.append(marker)
        self.marker_pub.publish(array)

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            data = dict(self.data)
            received = dict(self.received_at)
            goal = dict(self.goal) if self.goal else None

        def fresh(key, limit=3.0):
            return key in received and now - received[key] <= limit

        localization = data.get("localization", {})
        morai = data.get("morai", {})
        route = data.get("route", [])
        route_frame = data.get("route_frame", "")

        localization_fresh = fresh("localization")
        morai_fresh = fresh("morai")
        map_fresh = (
            localization_fresh
            and localization.get("frame") == self.expected_frame
        )
        route_fresh = fresh("route")

        if morai_fresh and morai.get("speed_kmh") is not None:
            speed = morai["speed_kmh"]
            speed_source = "MORAI /ego_vehicle_status"
        elif localization_fresh:
            speed = localization.get("speed_kmh")
            speed_source = "Autoware odometry"
        else:
            speed = None
            speed_source = None

        return {
            "bridge": "ok",
            "expected_frame": self.expected_frame,
            "frame": localization.get("frame", ""),
            "x": localization.get("x"),
            "y": localization.get("y"),
            "speed": speed,
            "speed_source": speed_source,
            "fresh": map_fresh,
            "localization_fresh": localization_fresh,
            "morai": morai,
            "morai_fresh": morai_fresh,
            "perception": data.get(
                "perception",
                {"lane": "미수신", "signal": "미수신", "obstacle": "미수신"},
            ),
            "perception_fresh": fresh("perception"),
            "route": route,
            "route_frame": route_frame,
            "route_fresh": route_fresh,
            "goal": goal,
            "dispatch_enabled": False,
            "vehicle_command_publishing": False,
            "sources": {
                "odometry_topic": self.odom_topic,
                "morai_status_topic": self.morai_status_topic,
                "morai_status_type_available": self.morai_status_available,
                "trajectory_topic": self.trajectory_topic,
                "trajectory_type_available": self.trajectory_available,
            },
        }


class LocalBridgeServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    rclpy.init()
    node = Bridge()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            node.get_logger().info("HTTP " + (fmt % args))

        def reply(self, payload, status=200):
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/health":
                self.reply({
                    "bridge": "ok",
                    "ros_ok": bool(rclpy.ok()),
                    "dispatch_enabled": False,
                    "vehicle_command_publishing": False,
                })
            elif self.path == "/telemetry":
                self.reply(node.snapshot())
            else:
                self.reply({"error": "not found"}, 404)

        def do_POST(self):
            if self.path != "/goal":
                self.reply({"error": "not found"}, 404)
                return

            try:
                length = int(self.headers.get("Content-Length", "0"))
                if length <= 0 or length > 8192:
                    raise ValueError("invalid request size")

                payload = json.loads(self.rfile.read(length).decode("utf-8"))
                dispatch = payload.get("dispatch", False)

                # This integration stage is deliberately marker-only.
                if dispatch is True:
                    self.reply({
                        "error": "vehicle dispatch is disabled; "
                                 "only RViz marker requests are accepted"
                    }, 403)
                    return

                goal = {
                    "x": float(payload["x"]),
                    "y": float(payload["y"]),
                    "yaw": float(payload["yaw"]),
                    "frame_id": str(payload["frame_id"]),
                }
                if not all(math.isfinite(goal[k]) for k in ("x", "y", "yaw")):
                    raise ValueError("goal contains non-finite values")
                if goal["frame_id"] != node.expected_frame:
                    raise ValueError(
                        f"frame mismatch: expected {node.expected_frame}"
                    )

                with node.lock:
                    node.goal = dict(goal)
                    node.pending_goal = dict(goal)

                self.reply({
                    "queued": True,
                    "marker_only": True,
                    "dispatch": False,
                    "frame_id": goal["frame_id"],
                })
            except (ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
                self.reply({"error": str(exc)}, 400)

    host = "127.0.0.1"
    port = int(os.getenv("GOGUN_BRIDGE_PORT", "8765"))
    server = LocalBridgeServer((host, port), Handler)
    server_thread = threading.Thread(
        target=server.serve_forever, name="gogun-http", daemon=True
    )
    server_thread.start()

    node.get_logger().info(
        f"HTTP bridge listening at http://{host}:{port}"
    )
    node.get_logger().warning(
        "SAFETY MODE: no /ctrl_cmd publisher and no Autoware goal publisher"
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Bridge shutdown requested")
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
