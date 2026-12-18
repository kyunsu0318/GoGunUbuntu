import sys
import json
import math
import time
import hashlib
import fcntl
import os
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from visualization_msgs.msg import Marker, MarkerArray
from morai_ros2_msgs.msg import EgoVehicleStatus
from autoware_adapi_v1_msgs.msg import RouteState
from autoware_adapi_v1_msgs.srv import SetRoutePoints, ClearRoute
from rosidl_runtime_py.utilities import get_message

APP = Path(__file__).parent
TARGETS = APP / "dynamic_targets.json"

MAP_TOPIC = "/map/vector_map"
STATE_TOPIC = "/api/routing/state"
PAUSE_TOPIC = "/control/vehicle_cmd_gate/is_paused"


def qos(latched=False):
    return QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=(
            DurabilityPolicy.TRANSIENT_LOCAL
            if latched else DurabilityPolicy.VOLATILE
        ),
    )


def spin_for(node, seconds, ready=None):
    end = time.monotonic() + seconds

    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

        if ready and ready():
            return True

    return False



def read_map(node):

    import subprocess

    helper = (
        Path.home()
        / "gogun_live_test"
        / "lanelet_goal_exporter"
        / "build"
        / "gogun_lanelet_exporter"
    )

    proc = subprocess.run(
        [str(helper)],
        capture_output=True,
        text=True,
        timeout=20,
    )

    if proc.returncode != 0:
        raise RuntimeError(
            proc.stderr[-2000:]
            or "Lanelet2 export failed"
        )

    points = {}
    signature = None

    for line in proc.stdout.splitlines():

        if line.startswith("MAP_SIGNATURE,"):
            signature = line.split(",", 1)[1]

        if not line.startswith("TARGET,"):
            continue

        _, sx, sy, sz, syaw, lane_id = line.split(",")

        x, y, z, yaw = map(
            float,
            (sx, sy, sz, syaw),
        )

        if not all(
            math.isfinite(v)
            for v in (x, y, z, yaw)
        ):
            continue

        key = (
            round(x, 3),
            round(y, 3),
            round(z, 3),
            round(yaw, 4),
            int(lane_id),
        )

        points[key] = {
            "x": x,
            "y": y,
            "z": z,
            "yaw": yaw,
            "lanelet_id": int(lane_id),
            "frame_id": "map",
        }

    candidates = [
        points[key]
        for key in sorted(points)
    ]

    if not candidates or signature is None:
        raise RuntimeError(
            "No valid Lanelet2 road candidates"
        )

    for i, p in enumerate(candidates):
        p["id"] = i

    fingerprint = hashlib.sha256(
        json.dumps(
            {
                "map_signature": signature,
                "points": candidates,
            },
            sort_keys=True,
        ).encode()
    ).hexdigest()

    return {
        "frame_id": "map",
        "source": "/map/vector_map",
        "fingerprint": fingerprint,
        "points": candidates,
    }


def export_targets(node):

    data = read_map(node)

    # Validate XY and height against the captured route goal.
    reference = json.loads(
        (APP / "gogun_live_goal.json").read_text()
    )

    if not reference.get("available"):
        raise RuntimeError(
            "Reference route goal unavailable"
        )

    nearest = min(
        data["points"],
        key=lambda p: math.hypot(
            p["x"] - reference["x"],
            p["y"] - reference["y"],
        ),
    )

    xy_error = math.hypot(
        nearest["x"] - reference["x"],
        nearest["y"] - reference["y"],
    )

    z_error = abs(
        nearest["z"] - reference["z"]
    )

    if xy_error > 4.0 or z_error > 1.0:
        raise RuntimeError(
            f"Map geometry mismatch: "
            f"XY={xy_error:.3f} Z={z_error:.3f}"
        )

    tmp = TARGETS.with_suffix(".tmp")
    tmp.write_text(json.dumps(data))
    tmp.replace(TARGETS)

    return {
        "success": True,
        "candidate_count": len(data["points"]),
        "reference_xy_error": xy_error,
        "reference_z_error": z_error,
    }


def request_route(node, target_id, reverse):

    saved = json.loads(TARGETS.read_text())

    current = read_map(node)

    if saved["fingerprint"] != current["fingerprint"]:
        raise RuntimeError(
            "Active map changed. Re-export targets."
        )

    if not 0 <= target_id < len(saved["points"]):
        raise RuntimeError("Invalid target ID")

    # ERP42_STOP_GOAL_FILTER_V1
    from erp42_stop_goal_rules import eligible_ids
    if target_id not in eligible_ids(saved):
        raise RuntimeError("Select a normal-road stopping candidate; intersection/regulated approach excluded")
    goal = dict(saved["points"][target_id])

    if reverse:
        goal["yaw"] = math.atan2(
            math.sin(goal["yaw"] + math.pi),
            math.cos(goal["yaw"] + math.pi),
        )

    if reverse:
        raise RuntimeError("Reverse goal orientation is not supported by this preview")

    values = {}
    subs = []
    endpoint_ids = {}

    def add_input(topic, key, callback):
        types = dict(node.get_topic_names_and_types()).get(topic, [])
        eps = node.get_publishers_info_by_topic(topic)
        if len(types) != 1 or len(eps) != 1:
            raise RuntimeError("Missing or ambiguous input: " + topic)
        endpoint_ids[topic] = tuple(eps[0].endpoint_gid)
        q = eps[0].qos_profile
        def receive(msg):
            values[key + "_rx"] = time.monotonic()
            callback(msg)
        subs.append(node.create_subscription(
            get_message(types[0]), topic, receive,
            QoSProfile(depth=1, reliability=q.reliability, durability=q.durability)))

    def endpoints_unchanged():
        for topic, gid in endpoint_ids.items():
            eps = node.get_publishers_info_by_topic(topic)
            if len(eps) != 1 or tuple(eps[0].endpoint_gid) != gid:
                return False
        return True

    def receive_odom(msg):
        p = msg.pose.pose.position
        values["odom"] = (msg.header.frame_id, float(p.x), float(p.y), float(p.z))

    def receive_mode(key, msg):
        values[key] = (int(msg.mode), bool(msg.is_autoware_control_enabled), bool(msg.is_in_transition))

    def receive_route(msg):
        p = msg.goal_pose.position
        q = msg.goal_pose.orientation
        values["route"] = {
            "frame_id": msg.header.frame_id,
            "x": float(p.x), "y": float(p.y), "z": float(p.z),
            "yaw": math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
            "ids": [int(seg.preferred_primitive.id) for seg in msg.segments],
        }

    def receive_remaining(msg):
        values["remaining"] = float(msg.remaining_distance)


    def pause_callback(msg):
        values["paused"] = getattr(
            msg,
            "is_paused",
            getattr(msg, "data", None),
        )

    def speed_callback(msg):
        v = msg.velocity

        values["speed"] = math.sqrt(
            v.x*v.x + v.y*v.y + v.z*v.z
        )

        values["speed_time"] = time.monotonic()
        values["brake"] = float(msg.brake)

    def state_callback(msg):

        values["state"] = "UNKNOWN"
        values["state_rx"] = time.monotonic()

        for name in (
            "UNSET", "SET", "ARRIVED", "CHANGING"
        ):
            if getattr(msg, name, None) == msg.state:
                values["state"] = name
                break


    # GOGUN_GATE_QOS_FIX_V4

    spin_for(node, 2)

    topics = dict(node.get_topic_names_and_types())

    candidates = []

    for topic, types in topics.items():

        if (
            "vehicle_cmd_gate" in topic
            and topic.endswith("/is_paused")
            and len(types) == 1
        ):

            endpoints = (
                node.get_publishers_info_by_topic(topic)
            )

            if endpoints:
                candidates.append(
                    (topic, types[0], endpoints)
                )

    if len(candidates) != 1:

        raise RuntimeError(
            "Gate pause topic ambiguous or unavailable: "
            + str([c[0] for c in candidates])
        )

    pause_topic, pause_type, endpoints = candidates[0]

    if len(endpoints) != 1:

        raise RuntimeError(
            "Unexpected Gate pause publisher count: "
            + str(len(endpoints))
        )

    publisher = endpoints[0]

    profile = publisher.qos_profile

    publisher_gid = tuple(publisher.endpoint_gid)

    if profile.reliability != ReliabilityPolicy.RELIABLE:

        raise RuntimeError(
            "Reliable Gate pause publisher required"
        )

    latched = (
        profile.durability
        == DurabilityPolicy.TRANSIENT_LOCAL
    )

    pause_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=(
            DurabilityPolicy.TRANSIENT_LOCAL
            if latched
            else DurabilityPolicy.VOLATILE
        ),
    )

    def receive_pause(msg):

        value = getattr(
            msg,
            "is_paused",
            getattr(msg, "data", None),
        )

        if isinstance(value, bool):

            values["paused"] = value

            values["pause_received_at"] = (
                time.monotonic()
            )

        else:

            values["paused"] = None

    def pause_endpoint_unchanged():

        active = (
            node.get_publishers_info_by_topic(
                pause_topic
            )
        )

        return (
            len(active) == 1
            and tuple(active[0].endpoint_gid)
                == publisher_gid
        )

    subs.append(
        node.create_subscription(
            get_message(pause_type),
            pause_topic,
            receive_pause,
            pause_qos,
        )
    )

    subs.append(
        node.create_subscription(
            EgoVehicleStatus,
            "/ego_vehicle_status",
            speed_callback,
            qos(False),
        )
    )

    subs.append(
        node.create_subscription(
            RouteState,
            STATE_TOPIC,
            state_callback,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
    )

    add_input("/system/operation_mode/state", "op", lambda m: receive_mode("op", m))
    add_input("/control/vehicle_cmd_gate/operation_mode", "gate", lambda m: receive_mode("gate", m))
    add_input("/localization/kinematic_state", "odom", receive_odom)
    add_input("/planning/mission_planning/route", "route", receive_route)
    add_input("/planning/mission_remaining_distance_time", "remaining", receive_remaining)
    # Also require unique feedback and route-state endpoints.
    for topic in ("/ego_vehicle_status", STATE_TOPIC):
        eps = node.get_publishers_info_by_topic(topic)
        if len(eps) != 1:
            raise RuntimeError("Missing or ambiguous input: " + topic)
        endpoint_ids[topic] = tuple(eps[0].endpoint_gid)
    spin_for(node, 4)

    def check_interlock():

        if (
            values.get("paused") is not True
            or not pause_endpoint_unchanged()
            or (
                not latched
                and time.monotonic()
                    - values.get("pause_received_at", 0)
                    > 2.0
            )
        ):
            raise RuntimeError(
                "Gate pause not confirmed: "
                f"topic={pause_topic}, "
                f"value={values.get('paused')}, "
                f"latched={latched}, "
                f"publisher_ok={pause_endpoint_unchanged()}"
            )

        if not endpoints_unchanged():
            raise RuntimeError("Input endpoint changed; no further route request")
        if values.get("op") != (1, False, False) or values.get("gate") != (1, False, False):
            raise RuntimeError("Official STOP / disabled control required")
        if time.monotonic() - values.get("gate_rx", 0) > .5:
            raise RuntimeError("Gate state stale")
        if not .9 <= values.get("brake", -1.) <= 1.:
            raise RuntimeError("Brake hold required")
        od = values.get("odom")
        if not od or od[0] != "map" or not all(map(math.isfinite, od[1:])) or time.monotonic()-values.get("odom_rx",0) > .5:
            raise RuntimeError("Fresh map-frame localization required")
        speed = values.get("speed", math.inf)

        if (
            not math.isfinite(speed)
            or speed >= 0.05 / 3.6
            or time.monotonic()
               - values.get("speed_time", 0) > 0.5
        ):
            raise RuntimeError(
                "Fresh stopped-vehicle feedback required"
            )

    check_interlock()

    state = values.get("state")
    origin = list(values["odom"][1:])
    if math.hypot(origin[0]-goal["x"], origin[1]-goal["y"]) <= 1.0:
        raise RuntimeError("Selected goal is already within 1 m of current vehicle")

    if state == "ARRIVED":
        # Explicit new user request; clear only an arrived route while parked.
        clear = node.create_client(ClearRoute, "/api/routing/clear_route")
        if not clear.wait_for_service(timeout_sec=3):
            raise RuntimeError("Clear route service unavailable")
        spin_for(node, .3)
        check_interlock()
        if values.get("state") == "ARRIVED":
            f = clear.call_async(ClearRoute.Request())
            rclpy.spin_until_future_complete(node, f, timeout_sec=5)
            if not f.done() or f.result() is None or not f.result().status.success:
                raise RuntimeError("Clear route not confirmed; check live state before retry")
        elif values.get("state") != "UNSET":
            raise RuntimeError("Route state changed unexpectedly")
        if not spin_for(node, 5, lambda: values.get("state") == "UNSET"):
            raise RuntimeError("UNSET not confirmed after arrival")
        check_interlock()
        state = "UNSET"

    if state == "SET":
        service = "/api/routing/change_route_points"

    elif state == "UNSET":
        service = "/api/routing/set_route_points"

    else:
        raise RuntimeError(
            f"Unsupported route state: {state}"
        )

    client = node.create_client(
        SetRoutePoints,
        service,
    )

    if not client.wait_for_service(timeout_sec=3):
        raise RuntimeError("Routing service unavailable")

    spin_for(node, 0.3)

    check_interlock()

    if values.get("state") != state:
        raise RuntimeError("Route state changed")

    req = SetRoutePoints.Request()

    req.header.frame_id = "map"
    req.header.stamp = node.get_clock().now().to_msg()

    req.option.allow_goal_modification = False

    req.goal.position.x = goal["x"]
    req.goal.position.y = goal["y"]
    req.goal.position.z = goal["z"]

    req.goal.orientation.z = math.sin(
        goal["yaw"] / 2
    )

    req.goal.orientation.w = math.cos(
        goal["yaw"] / 2
    )

    # Autoware generates the route, not GoGun.
    req.waypoints = []

    request_at = time.monotonic()
    future = client.call_async(req)

    rclpy.spin_until_future_complete(
        node,
        future,
        timeout_sec=8,
    )

    if not future.done():
        raise RuntimeError(
            "Route response timeout; result unknown. "
            "Check current route before retrying."
        )

    response = future.result()

    if response is None:
        raise RuntimeError("No routing response")

    if not response.status.success:
        return {"success": False, "code": int(response.status.code),
                "message": response.status.message, "service": service,
                "goal": goal, "auto_departure": False}

    def route_matched():
        route = values.get("route") or {}
        return (values.get("state") == "SET" and values.get("route_rx",0) >= request_at
                and route.get("frame_id") == "map" and bool(route.get("ids"))
                and math.hypot(route["x"]-goal["x"],route["y"]-goal["y"]) <= .05
                and abs(route["z"]-goal["z"]) <= .1
                and abs(math.atan2(math.sin(route["yaw"]-goal["yaw"]),math.cos(route["yaw"]-goal["yaw"]))) <= math.radians(1.0)
                and route["ids"][-1] == goal["lanelet_id"]
                and values.get("remaining_rx",0) >= values.get("route_rx", math.inf)
                and math.isfinite(values.get("remaining",math.nan)) and values["remaining"] > 0)
    if not spin_for(node, 8, route_matched):
        raise RuntimeError("Route accepted but matching live route/distance not confirmed; do not depart")
    check_interlock()
    if math.dist(origin, values["odom"][1:]) > .15:
        raise RuntimeError("Vehicle moved during route request")
    from dynamic_navigation_scope import classify
    scope = classify(values["route"]["ids"], values["remaining"])

    return {
        "success": bool(response.status.success),
        "code": int(response.status.code),
        "message": response.status.message,
        "service": service,
        "goal": goal,
        "auto_departure": False,
        "live_route_matched": True,
        "start_xyz": origin,
        "actual_route_ids": values["route"]["ids"],
        "remaining_distance_m": values["remaining"],
        "drive_scope": scope,
    }


def main():

    rclpy.init(args=[])
    node = Node("gogun_dynamic_route_cli")

    try:

        if sys.argv[1] == "export":
            result = export_targets(node)

        elif sys.argv[1] == "route":
            # Serialize web route changes; no drive or mode service is called.
            lock = APP / ".gogun_navigation_route.lock"
            with lock.open("a") as f:
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                result = request_route(node, int(sys.argv[2]), sys.argv[3] == "1")

        else:
            raise RuntimeError("Unknown command")

    except Exception as exc:

        result = {
            "success": False,
            "message": str(exc),
        }

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    print(
        "GOGUN_RESULT="
        + json.dumps(result, ensure_ascii=False)
    )


if __name__ == "__main__":
    main()
