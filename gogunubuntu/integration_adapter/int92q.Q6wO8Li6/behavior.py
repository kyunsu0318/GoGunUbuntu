"""Run the INT92Q obstacle scenario with the installed Autoware planner."""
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

from geometry import evaluate, map_geometry, nearest, position_at, read_points, xy_pose
from scenarios import go_no_go, lane_change_debug, parking_survey, stop_profile
from placement import (SHIFT_KEY, distances, lane_geometry, planner_evidence, select_pose, value)

HERE = Path(__file__).resolve().parent
NS = "/int92q"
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
    args += ["-p", "avoidance.debug.enable_detection_area_marker:=true"]
    for name in CANDIDATES + ("lane_change", "lane_change_right"):
        args += ["--log-level", f"int92q.behavior_path_planner.{name}:=debug"]
    params = yaml.safe_load(context["V"].read_text())["/**"]["ros__parameters"]
    vehicle = {"front": float(params["wheel_base"]) + float(params["front_overhang"]),
               "rear": float(params["rear_overhang"]), "half_width": (float(params["vehicle_width"]) / 2
        if "vehicle_width" in params else
        float(params["wheel_tread"]) / 2 +
        max(float(params["left_overhang"]),
            float(params["right_overhang"])))}
    return args, vehicle


def int92b_fixture(observer, placement):
    source = (HERE / "behavior_fixture.py").read_text()

    def replace(old, new):
        nonlocal source
        require(source.count(old) == 1, f"Unsupported INT92B fixture revision at {old[:65]}")
        source = source.replace(old, new, 1)

    start = source.index('        for exe, ns in [')
    end = source.index('        qos = QoSProfile', start)
    source = source[:start] + source[end:]
    replace('                cls.label = ObjectClassification.CAR',
            '                cls.label = ObjectClassification.CAR\n                cls.probability = 1.0')
    start = source.index('        poses = [p.point.pose for p in baseline.points]')
    end = source.index('        candidates = []', start)
    source = source[:start] + """        from geometry_msgs.msg import Pose
        obstacle_pose = Pose()
        pose(obstacle_pose, fixture_placement["obstacle"])
        distance = fixture_placement["object_center_distance_m"]

""" + source[end:]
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
            topic for topic, types in n.get_topic_names_and_types()
            if ("avoidance_by_lane_change" in topic or "lane_change_right" in topic)
            and "/debug/" in topic and topic.startswith("/int92q/")
            and topic not in debug_topics
        ]
        debug_topics += [
            f"/planning/{family}/{name}"
            for family, names in fixture_topic_families.items()
            if family in ("cooperate_status", "auto_mode_status")
            for name in names
            if f"/planning/{family}/{name}" not in debug_topics
        ]
        for topic in debug_topics:''')
    replace('        response = {', '''        picked = {}
        for name, series in observed_candidates.items():
            valid_candidates = [m for t, m in series if time.monotonic() - t < 2 and len(m.points) > 1]
            if valid_candidates:
                picked[name] = valid_candidates[-1]
        fixture_observer(baseline, fresh[-1] if fresh else None, picked, obstacle_pose,
                         debug_records, debug_counts, observed_candidates)
        response = {''')
    source = source.replace("/int92b", NS).replace('"/planning/', f'"{NS}/planning/')
    source = source.replace("INT92B BEHAVIOR PATH GENERATION PASS", "INT92Q reference path received")
    scope = {"fixture_observer": observer, "fixture_candidate_names": CANDIDATES,
             "fixture_topic_families": TOPIC_FAMILIES, "fixture_placement": placement,
             "__name__": "_int92b_reused_fixture"}
    exec(compile(source, str(HERE / "behavior_fixture.py"), "exec"), scope)
    return scope["run"]


def main(path, scenario):
    require((os.getenv("ROS_DOMAIN_ID"), os.getenv("ROS_LOCALHOST_ONLY")) == ("97", "1"),
            "Domain 97 with localhost isolation is required")
    require(json.loads(Path("route_report.json").read_text())["pass"], "Native routing did not pass")
    track = map_geometry(path)
    center = track[0]
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(center, center[1:]))
    ego_station, goal_station = 15.0, length - 12.0
    start = position_at(center, ego_station)
    goal = position_at(center, goal_station)
    args, vehicle = config_from_int92b()
    proc = None
    result = {"status": "PARTIAL", "scenario": scenario, "routing": "PASS_REUSED_INT92N", "avoidance": "NOT_VERIFIED",
              "pcd_registration": "UNRESOLVED", "real_erp42_dimensions": "UNVERIFIED",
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

    def query_parameters():
        prefix = NS + "/behavior_path_planner/"
        listing = node.create_client(ListParameters, prefix + "list_parameters")
        query = node.create_client(GetParameters, prefix + "get_parameters")
        wait(lambda: listing.service_is_ready() and query.service_is_ready(), 15, "Parameter services unavailable")
        listing_req = ListParameters.Request()
        listing_req.depth = 0
        future = listing.call_async(listing_req)
        wait(future.done, 10, "Cannot discover planner parameters")
        names = sorted(n for n in future.result().result.names
                       if n.endswith("enable_rtc") or n in ("normal.max_acc", "max_acc", "common.max_acc")
                       or n.startswith(("avoidance.", "lane_change.", "avoidance_by_lane_change.")))
        req = GetParameters.Request()
        req.names = names
        future = query.call_async(req)
        wait(future.done, 10, "Cannot query live planner parameters")
        fields = {1: "bool_value", 2: "integer_value", 3: "double_value", 4: "string_value",
                  6: "bool_array_value", 7: "integer_array_value", 8: "double_array_value",
                  9: "string_array_value"}
        values = {}
        for name, param in zip(names, future.result().values, strict=True):
            if param.type in fields:
                item = getattr(param, fields[param.type])
                values[name] = list(item) if param.type >= 6 else item
        return values

    def observe(baseline, final, candidates, obstacle, records, counts, observed):
        from rclpy.serialization import serialize_message

        for name, msg in candidates.items():
            Path(f"candidate_{name}.cdr").write_bytes(serialize_message(msg))
        rtc_records = {key: list(value) for key, value in records.items()
                       if "/cooperate_status/" in key or "/auto_mode_status/" in key}
        rtc = {"live_parameters": rtc_params, "observed_messages": rtc_records,
               "message_counts": {key: counts[key] for key in rtc_records},
               "read_only": True, "approval_requests_sent": 0}
        write("rtc_report.json", rtc)
        reasons = sorted({marker.get("text", "").strip()
                          for key, messages in records.items() if key.startswith("obstacle:")
                          for message in messages for marker in message.get("markers", [])
                          if "reason" in marker.get("ns", "") and marker.get("text", "").strip()})
        result["planner_exclusion_markers"] = reasons
        result.update(planner_evidence("behavior_planner.log"))
        reference_xy = [p[:2] for p in center]
        marker_extents = []
        for key, messages in records.items():
            if not key.startswith("obstacle:"):
                continue
            for message in messages:
                for marker in message.get("markers", []):
                    if marker.get("ns") != "detection_area" or marker.get("header", {}).get("frame_id") != "map":
                        continue
                    points = [(p["x"], p["y"]) for p in marker.get("points", [])]
                    if points:
                        marker_extents.append(max(nearest(xy, reference_xy)[2] for xy in points) - ego_station)
        result["distance_report"]["runtime_lane_change_condition_samples"] = result["runtime_lane_change_condition_samples"]
        result["distance_report"]["visual_detection_polygon_forward_m"] = max(marker_extents, default=None)
        result["distance_report"]["visual_polygon_is_effective_filter_threshold"] = False
        write("distance_report.json", result["distance_report"])
        result["candidate_counts"] = {
            name: {"received": len(series),
                   "valid": sum(len(m.points) > 1 for _, m in series),
                   "empty_or_single_point": sum(len(m.points) <= 1 for _, m in series)}
            for name, series in observed.items()
        }
        geometry = evaluate(baseline, final, candidates, obstacle, track, vehicle, start)
        result["path_geometry"] = geometry
        measures = geometry["final"]
        shift_threshold = value(live, SHIFT_KEY)
        return_tolerance = value(live, "avoidance.avoidance.lateral.max_deviation_from_lane")
        terminal_deviation = None
        if final is not None:
            reference = [p[:2] for p in read_points(baseline)]
            terminal_deviation = nearest(read_points(final)[-1][:2], reference)[0]
        result["terminal_return_deviation_m"] = terminal_deviation
        result["terminal_return_tolerance_m"] = return_tolerance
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
        result["rtc_mode"] = ("DISABLED_BY_INSTALLED_CONFIGURATION"
                              if relevant_rtc and all(v is False for v in relevant_rtc.values())
                              else "STATUS_CAPTURED" if rtc_observed else "STATUS_UNVERIFIED")
        result["shift_threshold_m"] = shift_threshold
        result["final_avoidance_verified"] = bool(
            measures and geometry["normal"]["obstacle_intersection_footprints"] > 0
            and measures["peak_abs_lateral_m"] is not None
            and measures["peak_abs_lateral_m"] >= shift_threshold
            and measures["scored_footprints"] > 0 and measures["obstacle_intersection_footprints"] == 0
            and measures["boundary_intrusions"] == 0 and measures["past_obstacle_m"] >= 8
            and measures["returned_to_source_footprint_after_obstacle"]
            and terminal_deviation is not None and terminal_deviation <= return_tolerance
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
            result["unmet_checks"] = [
                name for name, passed in (
                    ("valid_candidate", any(v["valid"] for v in result["candidate_counts"].values())),
                    ("candidate_clearance", any(result["candidate_clearance_verified"].values())),
                    ("final_displacement_clearance_boundary_and_return", result["final_avoidance_verified"]),
                    ("rtc_status", rtc_observed),
                ) if not passed
            ]
        log = Path("behavior_planner.log").read_text(errors="replace")
        result["planner_go_no_go"] = go_no_go(log)
        result["avoidance_by_lane_change_diagnostic"] = lane_change_debug(
            records, log, result["candidate_counts"]["avoidance_by_lane_change"])
        result["object_allow_avoidance"] = sorted({
            entry["allow_avoidance"] for key, messages in records.items()
            if key.startswith("obstacle:") and key.endswith("/avoidance_debug_message_array")
            for message in messages for entry in message.get("avoidance_info", [])
            if "allow_avoidance" in entry
        })
        result["published_rtc_safety"] = sorted({
            status["safe"] for key, messages in rtc_records.items()
            if key.startswith("obstacle:") and "/cooperate_status/static_obstacle_avoidance" in key
            for message in messages for status in message.get("statuses", []) if "safe" in status
        })
        if scenario == "stopped":
            factor_points = [
                point for key, messages in records.items()
                if key.startswith("obstacle:") and "/planning_factors/static_obstacle_avoidance" in key
                for message in messages for factor in message.get("factors", [])
                if factor.get("behavior") == 3 for point in factor.get("control_points", [])
            ]
            stopped = (stop_profile(read_points(baseline), read_points(final), xy_pose(obstacle),
                                    track, vehicle, start) if final is not None else {})
            stopped["stop_factors"] = factor_points[-5:]
            stop_xy = stopped.get("stop_xy")
            agrees = stop_xy is not None and any(
                math.hypot(stop_xy[0] - p["pose"]["position"]["x"], stop_xy[1] - p["pose"]["position"]["y"]) <= 0.2
                and abs(p["velocity"]) <= 1e-3 for p in factor_points
            )
            stopped["stop_factor_matches_path_at_zero_speed"] = agrees
            result["stop_profile"] = stopped
            waiting = (
                stopped.get("planned_stop_before_object")
                and stopped["min_clearance_before_stop_m"] is not None
                and stopped["min_clearance_before_stop_m"] > 0
                and stopped["source_boundary_intrusions"] == 0 and agrees
                and False in result["published_rtc_safety"]
                and False in result["object_allow_avoidance"]
                and any("AMBIGUOUS_STOPPED_VEHICLE" in s for s in reasons)
                and any(not row["fields"]["READY"] and row["fields"]["NEED APPROVAL"]
                        for row in result["planner_go_no_go"])
                and measures["peak_abs_lateral_m"] is not None
                and measures["peak_abs_lateral_m"] < shift_threshold
            )
            result["status"] = "PASS" if waiting else "FAIL"
            result["avoidance"] = "MANUAL_POLICY_WAIT_AND_STOP" if waiting else "EXPECTED_STOP_UNVERIFIED"
            result.pop("unmet_checks", None)
        write("result.json", result)

    def interrupted(signum, _frame):
        raise KeyboardInterrupt(f"Stopped by signal {signum}")

    signal.signal(signal.SIGTERM, interrupted)
    try:
        with open("behavior_planner.log", "w") as log:
            proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
            wait(lambda: ("behavior_path_planner", NS) in node.get_node_names_and_namespaces(),
                 25, "Behavior planner failed to join isolated domain")
            live = query_parameters()
            write("live_parameters.json", live)
            rtc_params = {key: val for key, val in live.items() if key.endswith("enable_rtc")}
            shift_threshold = value(live, SHIFT_KEY)
            require(isinstance(shift_threshold, (int, float)) and shift_threshold > 0,
                    f"Invalid installed parameter {SHIFT_KEY}")
            preparation = distances(live)
            write("distance_report.json", preparation)
            parts = lane_geometry(path)
            survey = parking_survey(parts, preparation, live, ego_station, goal_station)
            write("parking_geometry.json", survey)
            if scenario == "parked":
                placement = survey["placement"]
                if placement is None:
                    result.update(reason="No parked CAR footprint satisfies the installed policy inside surveyed geometry",
                                  avoidance="BLOCKED_BY_GEOMETRY")
                    write("result.json", result)
                    return 2
            else:
                placement = select_pose(parts, preparation, live, vehicle, ego_station, goal_station)
            preparation["selected_placement"] = placement
            write("distance_report.json", preparation)
            result["distance_report"] = preparation
            write("fixture.json", {"start": start, "goal": goal, "expected_lanelets": [3006520, 5112272],
                                   "customer": {"request_id": str(uuid4())}, "test_only": True,
                                   "obstacle": placement["obstacle"], "classification": "CAR",
                                   "classification_probability": 1.0, "driving_permitted": False})
            int92b_fixture(observe, placement)(node, tick)
    except (Exception, KeyboardInterrupt) as error:
        result.update(status="PARTIAL", avoidance="NOT_VERIFIED", reason=str(error))
        if Path("behavior_planner.log").exists():
            result.update(planner_evidence("behavior_planner.log"))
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
    require(len(sys.argv) == 3 and sys.argv[2] in ("stopped", "parked"),
            "Usage: behavior.py MAP {stopped|parked}")
    sys.exit(main(Path(sys.argv[1]), sys.argv[2]))
