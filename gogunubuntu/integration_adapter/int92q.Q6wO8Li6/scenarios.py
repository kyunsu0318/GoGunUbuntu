"""Geometric parking and stationary-path evidence for the existing INT92M corridor."""
import math
from collections import Counter
import re

from geometry import contained, edges, gap, interpolate, nearest, position_at, rectangle
from placement import OBJECT_LENGTH, OBJECT_WIDTH, value

PARK = "avoidance.target_filtering.parked_vehicle."


def parking_survey(parts, distances, params, ego_station, goal_station):
    """Look for a parallel left-edge parked car entirely inside surveyed pavement."""
    half_width = OBJECT_WIDTH / 2
    envelope = value(params, "avoidance.target_object.car.envelope_buffer_margin")
    assumed_shoulder = value(params, PARK + "min_road_shoulder_width")
    center_min = value(params, PARK + "th_offset_from_centerline")
    ratio_min = value(params, PARK + "th_shiftable_ratio")
    forward_m = distances["stationary_unshifted_forward_range_m"]
    goal_buffer = value(params, "avoidance.target_filtering.object_check_goal_distance")
    half_length = OBJECT_LENGTH / 2 + envelope
    evaluated = []
    valid = []
    # The two tested roads end at their surveyed outer solid ways. Neither has a mapped shoulder.
    for part in parts:
        base = part["start_station_m"]
        low = max(ego_station + 15, base + half_length)
        high = min(ego_station + forward_m - half_length, part["end_station_m"] - half_length,
                   goal_station - goal_buffer - half_length)
        for tick in range(math.ceil(low * 2), math.floor(high * 2) + 1):
            station = tick / 2
            point = position_at(part["center"], station - base)
            x, y, yaw = (point[k] for k in ("x", "y", "yaw"))
            nx, ny = -math.sin(yaw), math.cos(yaw)
            crossings = []
            for a, b in edges(part["source_polygon"]):
                bx, by = b[0] - a[0], b[1] - a[1]
                det = nx * by - ny * bx
                if abs(det) < 1e-10:
                    continue
                dx, dy = a[0] - x, a[1] - y
                forward = (dx * by - dy * bx) / det
                on_edge = (dx * ny - dy * nx) / det
                if forward > 0 and 0 <= on_edge <= 1:
                    crossings.append(forward)
            if not crossings:
                continue
            outside = min(crossings)
            feasible = outside - half_width - envelope
            denominator = outside - half_width + assumed_shoulder
            needed = max(center_min, ratio_min * denominator)
            evaluated.append({"station_m": station, "left_center_to_solid_m": outside,
                              "max_center_offset_with_envelope_m": feasible,
                              "classification_offset_min_m": needed,
                              "max_ratio_with_envelope": feasible / denominator})
            # Try only if both thresholds and the measured boundary can hold the parked footprint.
            for i in range(math.floor(needed * 100) + 1, math.ceil(feasible * 100)):
                offset = i / 100
                pose = (x + offset * nx, y + offset * ny, yaw)
                box = rectangle(pose, half_length, half_length, half_width + envelope)
                if contained(box, part["source_polygon"]):
                    arcs = [base + nearest(corner, part["center_xy"])[2] for corner in box]
                    if (min(arcs) <= ego_station + distances["lane_change_prepare_at_max_accel_m"]
                            or max(arcs) >= min(ego_station + forward_m, goal_station - goal_buffer)):
                        continue
                    valid.append({
                        "obstacle": {"x": pose[0], "y": pose[1], "z": point["z"] + 0.75, "yaw": yaw},
                        "object_center_distance_m": station - ego_station, "lateral_offset_m": offset,
                        "shiftable_ratio_estimate": offset / denominator, "source_lanelet": part["source_lanelet"],
                        "shared_dashed_way": part["shared_dashed_way"], "object_envelope_station_m": [min(arcs), max(arcs)],
                    })
                    break
    if not evaluated:
        raise ValueError("No measured cross section overlaps the existing detection interval")
    return {"status": "PLACEMENT_FEASIBLE" if valid else "BLOCKED_BY_GEOMETRY",
            "samples": len(evaluated), "thresholds": {"offset_m": center_min, "ratio": ratio_min,
                                                       "fallback_shoulder_m": assumed_shoulder},
            "max_center_offset_with_envelope_m": max(r["max_center_offset_with_envelope_m"] for r in evaluated),
            "lowest_classification_offset_min_m": min(r["classification_offset_min_m"] for r in evaluated),
            "max_ratio_with_envelope": max(r["max_ratio_with_envelope"] for r in evaluated),
            "min_offset_shortfall_m": min(r["classification_offset_min_m"] - r["max_center_offset_with_envelope_m"]
                                          for r in evaluated),
            "near_int92p_station": min(evaluated, key=lambda r: abs(r["station_m"] - ego_station - 40)),
            "placement": min(valid, key=lambda r: abs(r["object_center_distance_m"] - 40)) if valid else None}


def stop_profile(normal, final, obstacle, track, vehicle, start):
    """Score only the reachable path up to its first planned stop point before the object."""
    reference = [p[:2] for p in track[0]]
    ego_s = nearest((start["x"], start["y"]), reference)[2]
    box = rectangle(obstacle, OBJECT_LENGTH / 2, OBJECT_LENGTH / 2, OBJECT_WIDTH / 2)
    near = min(nearest(p, reference)[2] for p in box)
    before_object = [(i, p, nearest(p[:2], reference)[2]) for i, p in enumerate(final)]
    stop = next(((i, p, s) for i, p, s in before_object if ego_s <= s < near and abs(p[3]) <= 1e-3), None)
    if stop is None:
        return {"planned_stop_before_object": False, "motion_executed": False}
    idx, point, station = stop
    baseline = min(normal, key=lambda p: math.dist(p[:2], point[:2]))
    scored = 0
    invalid = 0
    clearance = math.inf
    for x, y, yaw, _ in interpolate(final[:idx + 1]):
        if nearest((x, y), reference)[2] < ego_s - 0.2:
            continue
        body = rectangle((x, y, yaw), vehicle["front"], vehicle["rear"], vehicle["half_width"])
        scored += 1
        invalid += not contained(body, track[1])
        clearance = min(clearance, gap(body, box))
    return {"planned_stop_before_object": True, "motion_executed": False, "stop_station_m": station,
            "stop_distance_from_ego_m": station - ego_s, "stop_xy": point[:2], "stop_speed_mps": point[3],
            "normal_speed_near_stop_mps": baseline[3],
            "previous_plan_speed_mps": final[idx - 1][3] if idx else None,
            "path_index": idx, "reachable_samples": scored, "source_boundary_intrusions": invalid,
            "min_clearance_before_stop_m": clearance if scored else None,
            "first_obstacle_footprint_station_m": near}


def go_no_go(log):
    snapshots = []
    pending = {}
    for line in log.splitlines():
        if "static_obstacle_avoidance" not in line:
            continue
        if "GO/NO-GO status" in line:
            pending = {}
        match = re.search(r"\b(SAFE|COMFORTABLE|VALID|READY|NEED APPROVAL):(true|false)\b", line)
        if match:
            pending[match[1]] = match[2] == "true"
        if len(pending) == 5:
            snapshots.append(tuple(pending.items()))
            pending = {}
    return [{"fields": dict(fields), "count": count} for fields, count in Counter(snapshots).items()]


def lane_change_debug(records, log, counts):
    markers = sorted({(key, x.get("text", "")) for key, series in records.items()
                      if key.startswith("obstacle:") and ("avoidance_by_lane_change" in key or "lane_change_right" in key)
                      for m in series for x in m.get("markers", [])
                      if x.get("text", "").strip(" :|")})
    trace = sorted({line.split("]: ", 1)[-1] for line in log.splitlines()
                    if "avoidance_by_lane_change" in line.lower() and any(
                        word in line.lower() for word in
                        ("conditions ?", "no empty objects", "no avoidance target", "insufficient",
                         "not enough", "reject", "not available", "no safety", "unsafe", "skip",
                         "not registered", "not valid", "blocked"))})
    return {"candidate_counts": counts, "module_debug_marker_texts": markers,
            "module_exclusion_log": trace, "exact_exclusion": "SEE_MODULE_LOG" if trace else "UNDETERMINED"}
