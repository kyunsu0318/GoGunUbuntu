"""Run the INT92S obstacle scenario with the installed Autoware planner."""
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
NS = "/int92s"
CANDIDATES = ("static_obstacle_avoidance", "avoidance_by_lane_change", "lane_change_right")
TOPIC_FAMILIES = {
    "path_candidate": CANDIDATES,
    "path_reference": CANDIDATES,
    "planning_factors": CANDIDATES,
    "cooperate_status": ("static_obstacle_avoidance_left", "static_obstacle_avoidance_right",
                         "avoidance_by_lane_change", "avoidance_by_lane_change_left",
                         "avoidance_by_lane_change_right", "lane_change_left", "lane_change_right"),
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
    args += ["--log-level", "int92s.behavior_path_planner:=debug"]
    for name in CANDIDATES + ("lane_change", "lane_change_right"):
        args += ["--log-level", f"int92s.behavior_path_planner.{name}:=debug"]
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
    replace('                objects.objects = [obj]', """                objects.objects = [obj]
                for index, spec in enumerate(fixture_placement.get("additional_objects", [])):
                    extra = deepcopy(obj)
                    extra.object_id.uuid = fixture_object_ids[index]
                    other_pose = deepcopy(obstacle_pose)
                    pose(other_pose, spec)
                    extra.kinematics.initial_pose_with_covariance.pose = other_pose
                    extra.kinematics.predicted_paths[0].path = [deepcopy(other_pose) for _ in range(20)]
                    objects.objects.append(extra)""")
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
            and "/debug/" in topic and topic.startswith("/int92s/")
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
    replace("        baseline = msg", '''        baseline = msg
        baseline_pub = n.create_publisher(PathWithLaneId, "/int92v/source/baseline", qos)
        baseline_pub.publish(baseline)''')
    source = source.replace("/int92b", NS).replace('"/planning/', f'"{NS}/planning/')
    source = source.replace("INT92B BEHAVIOR PATH GENERATION PASS", "INT92S reference path received")
    scope = {"fixture_observer": observer, "fixture_candidate_names": CANDIDATES,
              "fixture_topic_families": TOPIC_FAMILIES, "fixture_placement": placement,
             "fixture_object_ids": [list(uuid4().bytes) for _ in placement.get("additional_objects", [])],
             "__name__": "_int92b_reused_fixture"}
    exec(compile(source, str(HERE / "behavior_fixture.py"), "exec"), scope)
    return scope["run"]


def main(path, scenario):
    require((os.getenv("ROS_DOMAIN_ID"), os.getenv("ROS_LOCALHOST_ONLY")) == ("97", "1"),
            "Domain 97 with localhost isolation is required")
    native_route = json.loads(Path("route_report.json").read_text())
    require(native_route["pass"] and native_route["synthetic"], "Synthetic native routing did not pass")
    ablc_trial = scenario == "ablc_static_queue"
    track = map_geometry(path)
    center = track[0]
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(center, center[1:]))
    ego_station, goal_station = 15.0, length - 12.0
    start = position_at(center, ego_station)
    goal = position_at(center, goal_station)
    args, vehicle = config_from_int92b()
    proc = None
    result = {"status": "PARTIAL", "scenario": scenario, "routing": "PASS_SYNTHETIC_NATIVE", "avoidance": "NOT_VERIFIED",
              "pcd_registration": "UNRESOLVED", "real_erp42_dimensions": "UNVERIFIED",
              "control": "CONTROL_BLOCKED", "driving_permitted": False}
    rclpy.init(args=[])
    node = rclpy.create_node("behavior_test", namespace=NS)
    allowed = {("map_projection_loader", NS), ("lanelet2_map_loader", NS), ("behavior_test", NS),
               ("behavior_path_planner", NS), ("lanelet2_map_visualizer", NS), ("capture", "/int92v")}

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
                       or n in ("slots", "slot1", "slot2", "slot3", "slot4", "forward_path_length")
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
        diagnostic_records = records
        if final is not None:
            Path("final_path.cdr").write_bytes(serialize_message(final))
        geometry = evaluate(baseline, final, candidates, obstacle, track, vehicle, start)
        if ablc_trial:
            from copy import deepcopy

            assessments = [geometry]
            for spec in placement["additional_objects"]:
                other = deepcopy(obstacle)
                other.position.x, other.position.y, other.position.z = (spec[k] for k in ("x", "y", "z"))
                assessments.append(evaluate(baseline, final, candidates, other, track, vehicle, start))
            diagnostic = lane_change_debug(diagnostic_records, logs,
                                           result["candidate_counts"]["avoidance_by_lane_change"])
            state = [status for key, messages in rtc_records.items()
                     if "/cooperate_status/avoidance_by_lane_change" in key and key.startswith("obstacle:")
                     for m in messages for status in m.get("statuses", [])]
            active = any(s.get("state", {}).get("type") == 1 and s.get("safe") is True for s in state)
            msg = candidates.get("avoidance_by_lane_change")
            attributed = msg if msg is not None else final if active else None
            movement = {lane: lane_change(attributed, vehicle, start["x"], final_lane=lane)
                        for lane in ("target", "source")}
            metrics = [g["candidates"].get("avoidance_by_lane_change")
                       if msg is not None else g["final"] if active else None for g in assessments]
            clear = bool(metrics) and all(m and m["obstacle_intersection_footprints"] == 0
                                         and m["boundary_intrusions"] == 0 and m["past_obstacle_m"] >= 8
                                         for m in metrics)
            final_safe = active and all(g["final"] and g["final"]["obstacle_intersection_footprints"] == 0
                                        and g["final"]["boundary_intrusions"] == 0
                                        and g["final"]["past_obstacle_m"] >= 8 for g in assessments)
            final_movement = {lane: lane_change(final, vehicle, start["x"], final_lane=lane)
                              for lane in ("target", "source")} if active else {}
            verified = clear and any(g["verified"] for g in movement.values())
            output_verified = final_safe and any(g["verified"] for g in final_movement.values())
            result["avoidance_by_lane_change"] = {
                "module_evidence": diagnostic, "running_rtc": active, "rtc_messages": state[-10:],
                "attributed_path": "module_candidate" if msg is not None else "active_final" if active else None,
                "movement": movement, "obstacle_clearance": metrics, "trajectory_verified": verified,
                "active_final_path_verified": bool(output_verified),
                "active_final_movement": final_movement, "all_path_geometry_by_obstacle": assessments,
            }
            result["status"] = "PASS" if verified and output_verified else "PARTIAL"
            if result["status"] != "PASS":
                result["reason"] = ("Missing attributable AvoidanceByLaneChange path or active final, "
                                    "or one of the preserved geometric checks failed")
            write("result.json", result)
            return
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
        final_checks = {
            "baseline_intersects_obstacle": geometry["normal"]["obstacle_intersection_footprints"] > 0,
            "final_lateral_threshold": bool(measures and measures["peak_abs_lateral_m"] is not None
                                            and measures["peak_abs_lateral_m"] >= shift_threshold),
            "scored_final_footprints": bool(measures and measures["scored_footprints"] > 0),
            "zero_final_overlap": bool(measures and measures["obstacle_intersection_footprints"] == 0),
            "zero_final_boundary_intrusion": bool(measures and measures["boundary_intrusions"] == 0),
            "advance_8m_after_obstacle": bool(measures and measures["past_obstacle_m"] is not None
                                             and measures["past_obstacle_m"] >= 8),
            "source_lane_return": bool(measures and measures["returned_to_source_footprint_after_obstacle"]),
            "terminal_return_tolerance": terminal_deviation is not None and terminal_deviation <= return_tolerance,
        }
        result["final_avoidance_predicates"] = final_checks
        result["final_avoidance_verified"] = all(final_checks.values())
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
        if not park_classified:
            result["status"] = "PARTIAL"
            result.setdefault("unmet_checks", []).append("planner_parked_classification")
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
            segments = [{"preferred": i, "primitives": [i]} for i in (3006520, 5112272)]
            if ablc_trial:
                # Keep the current lane preferred while giving the native route handler
                # the already validated adjacent lane as a legal route primitive.
                for segment, neighbor in zip(segments, (5039556, 5112489), strict=True):
                    segment["primitives"].append(neighbor)
                # Static CAR queue in the current lane. Start beyond the archived 50 m
                # static horizon and the live ABL longitudinal-margin input.
                margin = value(live, "avoidance_by_lane_change.execute_object_longitudinal_margin")
                minimum = max(margin, preparation["stationary_unshifted_forward_range_m"])
                first_x = max(105.0, start["x"] + minimum + 8.0)
                count = max(2, 1 + int(live.get("avoidance_by_lane_change.target_object.car.execute_num", 0)),
                            1 + int(live.get("avoidance_by_lane_change.execute_object_num", 0)))
                require(first_x + 20.0 * (count - 1) + 2.3 + 8 < goal["x"],
                        "Installed longitudinal or object count conditions exceed the available synthetic route")
                objects = [{"x": first_x + 20.0 * i, "y": 1.10, "z": 0.75, "yaw": 0.0}
                           for i in range(count)]
                placement = {"obstacle": objects[0], "additional_objects": objects[1:],
                             "object_center_distance_m": first_x - start["x"],
                             "ablc_longitudinal_margin_parameter_m": margin,
                             "queue_count": count, "static_range_m": preparation["stationary_unshifted_forward_range_m"]}
            else:
                parked = {"x": 55.0, "y": 1.80, "z": 0.75, "yaw": 0.0}
                require(parked["y"] >= live["avoidance.target_filtering.parked_vehicle.th_offset_from_centerline"]
                        and live["avoidance.target_filtering.parked_vehicle.th_shiftable_ratio"] < 1.0,
                        "Synthetic shoulder berth does not meet live parking conditions")
                object_distance = parked["x"] - start["x"]
                envelope = live["avoidance.target_object.car.envelope_buffer_margin"]
                require(object_distance + 2.0 + envelope < preparation["stationary_unshifted_forward_range_m"],
                        "Synthetic parked object exceeds the installed stationary detection range")
                placement = {"obstacle": parked, "object_center_distance_m": object_distance}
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
    require(len(sys.argv) == 3 and sys.argv[2] in ("parked_overlap", "ablc_static_queue"),
            "Usage: behavior.py MAP {parked_overlap|ablc_static_queue}")
    sys.exit(main(Path(sys.argv[1]), sys.argv[2]))
