"""Run the unchanged INT92B planner configuration with the INT92M map and new fixture."""
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from uuid import uuid4

import rclpy
import yaml
from rcl_interfaces.srv import GetParameters, ListParameters

from geometry import evaluate, map_geometry, position_at

HERE = Path(__file__).resolve().parent
NS = "/int92n"
CANDIDATES = ("static_obstacle_avoidance", "avoidance_by_lane_change")
TOPIC_FAMILIES = {
    "path_candidate": CANDIDATES,
    "path_reference": CANDIDATES,
    "planning_factors": CANDIDATES,
    "cooperate_status": ("static_obstacle_avoidance_left", "static_obstacle_avoidance_right",
                         "avoidance_by_lane_change", "lane_change_left", "lane_change_right"),
    "auto_mode_status": ("static_obstacle_avoidance_left", "static_obstacle_avoidance_right",
                         "avoidance_by_lane_change", "lane_change_left", "lane_change_right"),
}


def require(ok, why):
    if not ok:
        raise RuntimeError(why)


def write(name, doc):
    Path(name).write_text(json.dumps(doc, indent=2, allow_nan=False) + "\n")


def config_from_int92b():
    # Reuse package discovery, module enablement and parameter/remap construction
    # only. Do not execute INT92B's startup test or process cloning.
    source = (HERE / "test_behavior.py").read_text()
    marker = "\nrclpy.init(args=[])"
    require(source.count(marker) == 1, "INT92B planner config boundary changed")
    context = {"__name__": "_int92b_config"}
    exec(compile(source.split(marker)[0], str(HERE / "test_behavior.py"), "exec"), context)
    args = [item.replace("/int92b", NS).replace(NS + "/input/vector_map", NS + "/map/vector_map")
            for item in context["args"]]
    for family, names in TOPIC_FAMILIES.items():
        for name in names:
            topic = f"/planning/{family}/{name}"
            args += ["-r", f"{topic}:={NS}{topic}"]
    params = yaml.safe_load(context["V"].read_text())["/**"]["ros__parameters"]
    vehicle = {"front": float(params["wheel_base"]) + float(params["front_overhang"]),
               "rear": float(params["rear_overhang"]), "half_width": (float(params["vehicle_width"]) / 2
        if "vehicle_width" in params else
        float(params["wheel_tread"]) / 2 +
        max(float(params["left_overhang"]),
            float(params["right_overhang"])))}
    return args, vehicle


def int92b_fixture(observer):
    source = (HERE / "behavior_fixture.py").read_text()

    def replace(old, new):
        nonlocal source
        require(source.count(old) == 1, f"Unsupported INT92B fixture revision at {old[:65]}")
        source = source.replace(old, new, 1)

    start = source.index('        for exe, ns in [')
    end = source.index('        qos = QoSProfile', start)
    source = source[:start] + source[end:]
    replace('            if distance >= 25.0:', '            if distance >= 60.0:')
    replace('        candidates = []\n\n        candidate_sub = n.create_subscription(\n'
            '            RosPath,\n            "/planning/path_candidate/static_obstacle_avoidance",\n'
            '            lambda m: candidates.append((time.monotonic(), m)),\n            10\n        )',
            '''        observed_candidates = {name: [] for name in fixture_candidate_names}
        candidate_subs = [
            n.create_subscription(
                RosPath, "/planning/path_candidate/" + name,
                lambda message, key=name: observed_candidates[key].append((time.monotonic(), message)),
                QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            ) for name in fixture_candidate_names
        ]
        candidates = observed_candidates["static_obstacle_avoidance"]''')
    replace('        for topic in debug_topics:', '''        debug_topics += [
            f"/planning/{family}/{name}"
            for family, names in fixture_topic_families.items()
            if family in ("cooperate_status", "auto_mode_status")
            for name in names
            if f"/planning/{family}/{name}" not in debug_topics
        ]
        for topic in debug_topics:''')
    replace('        response = {', '''        picked = {}
        for name, series in observed_candidates.items():
            valid_candidates = [m for t, m in series if len(m.points) > 1]
            if valid_candidates:
                picked[name] = valid_candidates[-1]
        fixture_observer(baseline, fresh[-1] if fresh else None, picked, obstacle_pose,
                         debug_records, debug_counts, observed_candidates)
        response = {''')
    source = source.replace("/int92b", NS).replace('"/planning/', f'"{NS}/planning/')
    source = source.replace("INT92B BEHAVIOR PATH GENERATION PASS", "INT92N reference path received")
    scope = {"fixture_observer": observer, "fixture_candidate_names": CANDIDATES,
             "fixture_topic_families": TOPIC_FAMILIES, "__name__": "_int92b_reused_fixture"}
    exec(compile(source, str(HERE / "behavior_fixture.py"), "exec"), scope)
    return scope["run"]


def main(path):
    require((os.getenv("ROS_DOMAIN_ID"), os.getenv("ROS_LOCALHOST_ONLY")) == ("97", "1"),
            "Domain 97 with localhost isolation is required")
    require(json.loads(Path("route_report.json").read_text())["pass"], "Native routing did not pass")
    track = map_geometry(path)
    center = track[0]
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(center, center[1:]))
    start = position_at(center, 15.0)
    goal = position_at(center, length - 12.0)
    write("fixture.json", {"start": start, "goal": goal, "expected_lanelets": [3006520, 5112272],
                           "customer": {"request_id": str(uuid4())}, "test_only": True,
                           "driving_permitted": False})
    args, vehicle = config_from_int92b()
    proc = None
    result = {"status": "PARTIAL", "routing": "PASS", "avoidance": "NOT_VERIFIED",
              "control": "CONTROL_BLOCKED", "driving_permitted": False}
    rclpy.init(args=[])
    node = rclpy.create_node("behavior_test", namespace=NS)
    allowed = {("map_projection_loader", NS), ("lanelet2_map_loader", NS), ("behavior_test", NS),
               ("behavior_path_planner", NS)}

    def tick():
        if proc is not None:
            require(proc.poll() is None, "Behavior planner exited")
        rclpy.spin_once(node, timeout_sec=0.20)
        other = set(node.get_node_names_and_namespaces()) - allowed
        require(not other, f"Unexpected ROS nodes in domain 97: {sorted(other)}")
        for topic, _ in node.get_topic_names_and_types():
            if topic.startswith(("/control/", "/vehicle/command/")) or topic == "/ctrl_cmd":
                require(not node.get_publishers_info_by_topic(topic), f"Control publisher present: {topic}")

    def wait(predicate, limit, message):
        deadline = time.monotonic() + limit
        while time.monotonic() < deadline:
            tick()
            if predicate():
                return
        raise RuntimeError(message)

    def query_rtc():
        prefix = NS + "/behavior_path_planner/"
        listing = node.create_client(ListParameters, prefix + "list_parameters")
        query = node.create_client(GetParameters, prefix + "get_parameters")
        wait(lambda: listing.service_is_ready() and query.service_is_ready(), 15, "Parameter services unavailable")
        listing_req = ListParameters.Request()
        listing_req.depth = 0
        future = listing.call_async(listing_req)
        wait(future.done, 10, "Cannot discover RTC parameters")
        names = sorted(n for n in future.result().result.names
                       if n.endswith("enable_rtc") or n.endswith("th_avoid_execution"))
        req = GetParameters.Request()
        req.names = names
        future = query.call_async(req)
        wait(future.done, 10, "Cannot query live RTC parameters")
        return {n: (v.bool_value if v.type == 1 else v.double_value if v.type == 3 else None)
                for n, v in zip(names, future.result().values)}

    def observe(baseline, final, candidates, obstacle, records, counts, observed):
        from rclpy.serialization import serialize_message

        for name, msg in candidates.items():
            Path(f"candidate_{name}.cdr").write_bytes(serialize_message(msg))
        geometry = evaluate(baseline, final, candidates, obstacle, track, vehicle, start)
        rtc_records = {key: list(value) for key, value in records.items()
                       if "/cooperate_status/" in key or "/auto_mode_status/" in key}
        rtc = {"live_parameters": rtc_params, "observed_messages": rtc_records,
               "message_counts": {key: counts[key] for key in rtc_records},
               "read_only": True, "approval_requests_sent": 0}
        write("rtc_report.json", rtc)
        result["candidate_counts"] = {key: len(val) for key, val in observed.items()}
        result["path_geometry"] = geometry
        measures = geometry["final"]
        shift_threshold = next((v for key, v in rtc_params.items()
                                if "static_obstacle_avoidance" in key and key.endswith("th_avoid_execution")
                                and isinstance(v, float)), None)
        relevant_rtc = {key: v for key, v in rtc_params.items()
                        if key.endswith("enable_rtc") and any(m in key for m in CANDIDATES)}
        rtc_observed = bool(relevant_rtc) and (
            all(v is False for v in relevant_rtc.values()) or any(
                key.startswith("obstacle:") and "/cooperate_status/" in key
                and any(module in key for module in CANDIDATES)
                and any(bool(msg.get("statuses")) for msg in messages)
                for key, messages in rtc_records.items()
            )
        )
        result["rtc_status_observed"] = rtc_observed
        result["shift_threshold_m"] = shift_threshold
        result["final_avoidance_verified"] = bool(
            measures and geometry["normal"]["obstacle_intersection_footprints"] > 0
            and measures["peak_abs_lateral_m"] is not None
            and shift_threshold is not None and measures["peak_abs_lateral_m"] >= shift_threshold
            and measures["scored_footprints"] > 0 and measures["obstacle_intersection_footprints"] == 0
            and measures["boundary_intrusions"] == 0 and measures["past_obstacle_m"] >= 8
            and measures["returned_to_source_footprint_after_obstacle"]
        )
        result["candidate_clearance_verified"] = {
            key: bool(value["scored_footprints"] > 0 and value["obstacle_intersection_footprints"] == 0
                      and value["boundary_intrusions"] == 0 and value["past_obstacle_m"] >= 8)
            for key, value in geometry["candidates"].items()
        }
        if (result["final_avoidance_verified"] and any(result["candidate_clearance_verified"].values())
                and rtc_observed):
            result.update(status="PASS", avoidance="PASS")
        else:
            result["reason"] = "Candidate, final-path clearance/return, or RTC evidence did not meet verification"
        write("result.json", result)

    def interrupted(signum, _frame):
        raise KeyboardInterrupt(f"Stopped by signal {signum}")

    signal.signal(signal.SIGTERM, interrupted)
    try:
        with open("behavior_planner.log", "w") as log:
            proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
            wait(lambda: ("behavior_path_planner", NS) in node.get_node_names_and_namespaces(),
                 25, "Behavior planner failed to join isolated domain")
            rtc_params = query_rtc()
            write("rtc_parameters.json", rtc_params)
            int92b_fixture(observe)(node, tick)
    except (Exception, KeyboardInterrupt) as error:
        result.update(status="PARTIAL", avoidance="NOT_VERIFIED", reason=str(error))
        write("result.json", result)
        raise
    finally:
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if result["status"] == "PASS" else 2


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1])))
