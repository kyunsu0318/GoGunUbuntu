"""Run the INT92R obstacle scenario with the installed Autoware planner."""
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
from scenarios import go_no_go, lane_change_debug
from placement import SHIFT_KEY, distances, planner_evidence, value
from movement import lane_change

HERE = Path(__file__).resolve().parent
NS = "/int92r"
CANDIDATES = ("static_obstacle_avoidance", "avoidance_by_lane_change", "lane_change_right")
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
        args += ["--log-level", f"int92r.behavior_path_planner.{name}:=debug"]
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
    start = source.index('        for lid in f["expected_lanelets"]:')
    end = source.index('        route.header.stamp', start)
    source = source[:start] + """        for item in f["segments"]:
            segment = LaneletSegment()
            for lane_id in item["primitives"]:
                primitive = LaneletPrimitive()
                primitive.id = lane_id
                primitive.primitive_type = "lane"
                if lane_id == item["preferred"]:
                    segment.preferred_primitive = primitive
                segment.primitives.append(primitive)
            route.segments.append(segment)

""" + source[end:]
    replace('                cls.label = ObjectClassification.CAR',
            '                cls.label = ObjectClassification.CAR\n                cls.probability = 1.0')
    start = source.index('        poses = [p.point.pose for p in baseline.points]')
    end = source.index('        candidates = []', start)
    source = source[:start] + """        from geometry_msgs.msg import Pose
        if fixture_placement:
            obstacle_pose = Pose()
            pose(obstacle_pose, fixture_placement["obstacle"])
        distance = fixture_placement["object_center_distance_m"] if fixture_placement else None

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
            and "/debug/" in topic and topic.startswith("/int92r/")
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
    replace('              obstacle_pose.position)', '              obstacle_pose.position if obstacle_pose else None)')
    replace('        def measure(path_points):\n', '        def measure(path_points):\n            if obstacle_pose is None:\n                return None\n')
    replace('        response = {', '''        picked = {}
        for name, series in observed_candidates.items():
            valid_candidates = [m for t, m in series if time.monotonic() - t < 2 and len(m.points) > 1]
            if valid_candidates:
                picked[name] = valid_candidates[-1]
        fixture_observer(baseline, fresh[-1] if fresh else None, picked, obstacle_pose,
                         debug_records, debug_counts, observed_candidates)
        response = {''')
    source = source.replace("/int92b", NS).replace('"/planning/', f'"{NS}/planning/')
    source = source.replace("INT92B BEHAVIOR PATH GENERATION PASS", "INT92R reference path received")
    scope = {"fixture_observer": observer, "fixture_candidate_names": CANDIDATES,
             "fixture_topic_families": TOPIC_FAMILIES, "fixture_placement": placement,
             "__name__": "_int92b_reused_fixture"}
    exec(compile(source, str(HERE / "behavior_fixture.py"), "exec"), scope)
    return scope["run"]


def main(path, scenario):
    require((os.getenv("ROS_DOMAIN_ID"), os.getenv("ROS_LOCALHOST_ONLY")) == ("97", "1"),
            "Domain 97 with localhost isolation is required")
    native_route = json.loads(Path("route_report.json").read_text())
    require(native_route["pass"] and native_route["synthetic"], "Synthetic native routing did not pass")
    normal_trial = scenario == "normal_lane_change"
    track = map_geometry(path)
    center = track[0]
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(center, center[1:]))
    ego_station, goal_station = 15.0, length - 12.0
    start = position_at(center, ego_station)
    goal = position_at(center, goal_station)
    if normal_trial:
        goal["y"] = -3.5
    args, vehicle = config_from_int92b()
    proc = None
    result = {"status": "PARTIAL", "scenario": scenario, "routing": "PASS_SYNTHETIC_NATIVE", "avoidance": "NOT_VERIFIED",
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
        logs = Path("behavior_planner.log").read_text(errors="replace")
        diagnostic_records = records if not normal_trial else {
            key.replace("baseline:", "obstacle:", 1): val for key, val in records.items()
        }
        if final is not None:
            Path("final_path.cdr").write_bytes(serialize_message(final))
        if normal_trial:
            candidate = lane_change(candidates.get("lane_change_right"), vehicle, start["x"], final_lane="target")
            final_score = lane_change(final, vehicle, start["x"], final_lane="target")
            result["normal_lane_change"] = {"candidate": candidate, "final": final_score,
                                             "obstacles_in_scenario": 0}
            normal_markers = sorted({
                text for topic, messages in diagnostic_records.items()
                if topic.endswith("/debug/lane_change_right")
                for message in messages for marker in message.get("markers", [])
                if (text := marker.get("text", "").strip(" :|"))
            })
            normal_rejections = sorted({
                line.split("]: ", 1)[-1] for line in logs.splitlines()
                if ".lane_change_right]" in line and any(
                    word in line.lower() for word in ("reject", "unsafe", "insufficient", "no safety",
                                                      "not available", "no valid", "not enough")
                )
            })
            result["normal_lane_change_debug"] = {
                "module_marker_text": normal_markers, "module_rejection_log": normal_rejections
            }
            result["status"] = "PASS" if candidate["verified"] and final_score["verified"] else "PARTIAL"
            result["reason"] = None if result["status"] == "PASS" else "Native lane-change trajectory evidence incomplete"
            write("result.json", result)
            return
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
        park_classified = any("(PARKED)" in reason and "VIOLATION" not in reason for reason in reasons)
        result["planner_classified_parked"] = park_classified
        ablc = lane_change(candidates.get("avoidance_by_lane_change"), vehicle, start["x"], final_lane="target")
        ablc["clearance_verified"] = result["candidate_clearance_verified"].get("avoidance_by_lane_change", False)
        ablc["status"] = "PASS" if ablc["verified"] and ablc["clearance_verified"] else "NOT_VERIFIED"
        result["avoidance_by_lane_change_trajectory"] = ablc
        if not park_classified or ablc["status"] != "PASS":
            result["status"] = "PARTIAL"
            result.setdefault("unmet_checks", []).extend(
                check for check, good in (("planner_parked_classification", park_classified),
                                          ("avoidance_by_lane_change_trajectory", ablc["status"] == "PASS")) if not good
            )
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
            placement = None
            if normal_trial:
                segments = json.loads(Path("normal_route_segments.json").read_text())
            else:
                model = json.loads((HERE / "synthetic_geometry.json").read_text())
                parked = model["obstacle_pose"]
                require(parked["y"] >= live["avoidance.target_filtering.parked_vehicle.th_offset_from_centerline"]
                        and live["avoidance.target_filtering.parked_vehicle.th_shiftable_ratio"] < 1.0
                        and 1.75 < parked["y"] < 4.5,
                        "Synthetic shoulder pose does not meet the installed parking policy")
                object_distance = parked["x"] - start["x"]
                envelope = live["avoidance.target_object.car.envelope_buffer_margin"]
                require(object_distance + 2.0 + envelope < preparation["stationary_unshifted_forward_range_m"],
                        "Synthetic parked object exceeds the installed stationary detection range")
                placement = {"obstacle": parked, "object_center_distance_m": object_distance}
                segments = [{"preferred": i, "primitives": [i]} for i in (3006520, 5112272)]
            preparation["selected_placement"] = placement
            write("distance_report.json", preparation)
            result["distance_report"] = preparation
            write("fixture.json", {"start": start, "goal": goal, "segments": segments,
                                   "expected_lanelets": [s["preferred"] for s in segments],
                                   "customer": {"request_id": str(uuid4())}, "test_only": True,
                                   "obstacle": placement, "classification": "CAR" if placement else None,
                                   "classification_probability": 1.0 if placement else None,
                                   "driving_permitted": False})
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
    require(len(sys.argv) == 3 and sys.argv[2] in ("normal_lane_change", "parked"),
            "Usage: behavior.py MAP {normal_lane_change|parked}")
    sys.exit(main(Path(sys.argv[1]), sys.argv[2]))
