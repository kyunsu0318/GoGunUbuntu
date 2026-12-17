"""Design the synthetic obstacle pose from live planner settings and the audited map."""
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

from geometry import attributes, contained, nearest, position_at, rectangle

SHIFT_KEY = "avoidance.avoidance.lateral.th_avoid_execution"
PREPARE = "avoidance.avoidance.longitudinal."
DETECTION = "avoidance.target_filtering.detection_area."
SOURCE = ((3006520, 5039556, 5111389), (5112272, 5112489, 5111979))
OBJECT_LENGTH = 4.0
OBJECT_WIDTH = 1.8
OBJECT_OFFSET = 0.6
VELOCITY_LIMIT = 4.0
PREFERRED_DISTANCE = 40.0


def value(params, *keys):
    for key in keys:
        if params.get(key) is not None:
            return params[key]
    raise ValueError(f"Live planner parameter missing: {' or '.join(keys)}")


def lc_value(params, suffix, *other_suffixes):
    return value(params, *("lane_change." + x for x in (suffix, *other_suffixes)))


def shift_time(lateral, jerk, acceleration):
    if min(jerk, acceleration) <= 0:
        raise ValueError("Lane-change lateral jerk/acceleration must be positive")
    tj = acceleration / jerk
    ta = (math.sqrt(acceleration**2 + 4 * jerk**2 * abs(lateral) / acceleration)
          - 3 * acceleration) / (2 * jerk)
    return 4 * (abs(lateral) / (2 * jerk)) ** (1 / 3) if ta < 0 else 4 * tj + 2 * ta


def lane_geometry(path):
    root = ET.parse(path).getroot()
    ways = {int(e.get("id")): e for e in root.findall("way")}
    nodes = {e.get("id"): attributes(e) for e in root.findall("node")}
    lanes = {int(e.get("id")): {x.get("role"): int(x.get("ref")) for x in e.findall("member")
                               if x.get("type") == "way"}
             for e in root.findall("relation") if int(e.get("id")) in {
                 lane for source, target, _ in SOURCE for lane in (source, target)
             }}

    def coordinates(way, dims):
        return [tuple(float(nodes[e.get("ref")][k]) for k in dims) for e in ways[way].findall("nd")]

    parts = []
    station = 0.0
    for source, target, shared in SOURCE:
        left, right = lanes[source], lanes[target]
        mark = attributes(ways[shared])
        if not (left["right"] == shared == right["left"]
                and mark.get("subtype") == "dashed" and mark.get("lane_change") == "yes"
                and mark.get("mgeo_boundary") == "B2256W000137"):
            raise ValueError(f"Lanelet pair {source}/{target} lacks the audited shared dashed way")
        center = coordinates(left["centerline"], ("local_x", "local_y", "ele"))
        target_center = coordinates(right["centerline"], ("local_x", "local_y"))
        center_xy = [p[:2] for p in center]
        length = sum(math.dist(a, b) for a, b in zip(center_xy, center_xy[1:]))
        polygon = (coordinates(left["left"], ("local_x", "local_y"))
                   + coordinates(shared, ("local_x", "local_y"))[::-1])
        parts.append({"source_lanelet": source, "target_lanelet": target, "shared_dashed_way": shared,
                      "start_station_m": station, "end_station_m": station + length,
                      "center": center, "center_xy": center_xy, "target_center": target_center,
                      "source_polygon": polygon})
        station += length
    return parts


def distances(params):
    floor = float(value(params, DETECTION + "min_forward_distance"))
    ceiling = float(value(params, DETECTION + "max_forward_distance"))
    if not 0 < floor <= ceiling:
        raise ValueError("Invalid live forward detection range")
    static = value(params, DETECTION + "static")
    configured_velocity = float(lc_value(params, "trajectory.min_lane_changing_velocity",
                                         "trajectory.minimum_lane_changing_velocity"))
    lc_accel = float(lc_value(params, "trajectory.max_longitudinal_acc"))
    common_accel = float(value(params, "normal.max_acc", "max_acc", "common.max_acc"))
    acceleration = min(common_accel, lc_accel)
    prep_min = float(lc_value(params, "trajectory.min_prepare_duration"))
    prep_max = float(lc_value(params, "trajectory.max_prepare_duration"))
    if not 0 <= prep_min <= prep_max or acceleration <= 0:
        raise ValueError("Invalid live lane-change preparation limits")
    velocity = min(configured_velocity, common_accel * prep_max)
    if not 0 < velocity <= VELOCITY_LIMIT:
        raise ValueError("Minimum lane-change speed exceeds the unchanged fixture speed cap")
    duration = max(prep_min, velocity / acceleration)
    # Nominal prepare distance uses the first velocity bin for this fixed zero-speed ego.
    first_velocity = value(params, "avoidance.constraints.lateral.velocity")[0]
    static_prepare = max(value(params, PREPARE + "min_prepare_distance"),
                         first_velocity * value(params, PREPARE + "max_prepare_time"))
    nominal_range = ceiling if static else min(ceiling, max(floor, static_prepare))
    return {
        "fixed_ego_odometry_speed_mps": 0.0, "fixture_speed_cap_mps": VELOCITY_LIMIT,
        "detection_static_mode": static, "configured_min_forward_m": floor,
        "configured_max_forward_m": ceiling,
        "stationary_unshifted_forward_range_m": nominal_range,
        "forward_range_provenance": "calculated from live parameters for zero-speed, unshifted ego",
        "static_avoidance_nominal_prepare_m": static_prepare,
        "lane_change_configured_min_speed_mps": configured_velocity,
        "lane_change_min_speed_mps": velocity, "lane_change_max_lon_acc_mps2": acceleration,
        "lane_change_configured_prepare_duration_s": [prep_min, prep_max],
        "lane_change_adjusted_min_prepare_duration_s": duration,
        "lane_change_prepare_at_max_accel_m": min(0.5 * acceleration * duration**2,
                                                  VELOCITY_LIMIT * duration),
    }


def select_pose(parts, config, params, vehicle, ego_station, goal_station):
    p = next(s for s in parts if s["start_station_m"] < ego_station < s["end_station_m"])
    center = p["center"]
    base = p["start_station_m"]
    forward = config["stationary_unshifted_forward_range_m"]
    speed = config["lane_change_min_speed_mps"]
    # Using the smallest positive configured upper lateral acceleration yields a conservative screen.
    acceleration = min(lc_value(params, "lateral_acceleration.max_values"))
    jerk = lc_value(params, "trajectory.lateral_jerk")
    finish = lc_value(params, "lane_change_finish_judge_buffer")
    envelope = float(value(params, "avoidance.target_object.car.envelope_buffer_margin"))
    goal_buffer = max(value(params, "avoidance.target_filtering.object_check_goal_distance"),
                      value(params, "avoidance.target_filtering.object_check_return_pose_distance"))
    buffer = max(value(params, "avoidance.avoidance.lateral.hard_drivable_bound_margin"),
                 value(params, "avoidance.avoidance.lateral.soft_drivable_bound_margin"))
    candidates = sorted(range(15, math.ceil(forward) + 1), key=lambda s: abs(s - PREFERRED_DISTANCE))
    for distance in candidates:
        if ego_station + distance >= p["end_station_m"]:
            continue
        point = position_at(center, ego_station + distance - base)
        hd = point["yaw"]
        x = point["x"] - OBJECT_OFFSET * math.sin(hd)
        y = point["y"] + OBJECT_OFFSET * math.cos(hd)
        box = rectangle((x, y, hd), OBJECT_LENGTH / 2 + envelope, OBJECT_LENGTH / 2 + envelope,
                        OBJECT_WIDTH / 2 + envelope)
        projections = [base + nearest(corner, p["center_xy"])[2] for corner in box]
        first, last = min(projections), max(projections)
        width = nearest((point["x"], point["y"]), p["target_center"])[0]
        shift_s = shift_time(width, jerk, acceleration)
        minimum_change = config["lane_change_prepare_at_max_accel_m"] + speed * shift_s + finish
        if (first - ego_station <= minimum_change + vehicle["front"] + buffer
                or last - ego_station >= forward - buffer
                or last + goal_buffer >= goal_station
                or first <= base or last >= p["end_station_m"]
                or not contained(box, p["source_polygon"])):
            continue
        return {"obstacle": {"x": x, "y": y, "z": point["z"] + 0.75, "yaw": hd},
                "object_center_distance_m": distance,
                "object_envelope_station_m": [first, last],
                "object_near_distance_m": first - ego_station, "object_far_distance_m": last - ego_station,
                "lane_change_screen_m": minimum_change, "lane_change_shift_time_s": shift_s,
                "source_target_center_gap_m": width, "source_lanelet": p["source_lanelet"],
                "target_lanelet": p["target_lanelet"], "shared_dashed_way": p["shared_dashed_way"],
                "shared_dashed_station_m": [base, p["end_station_m"]],
                "screen_provenance": "live limits and measured geometry, not a planner-issued maneuver"}
    raise ValueError("No obstacle pose satisfies the live range and existing preparation/geometry constraints")


def planner_evidence(path):
    conditions = []
    rejects = set()
    for line in Path(path).read_text(errors="replace").splitlines():
        match = re.search(r"Conditions \?\s*([\d.\-+eE]+),\s*([\d.\-+eE]+),\s*([\d.\-+eE]+)", line)
        if match:
            conditions.append(dict(zip(("object_longitudinal_m", "lane_change_minimum_m",
                                        "avoidance_minimum_m"), map(float, match.groups()))))
        lower = line.lower()
        if any(s in lower for s in ("avoidance", "lane_change")) and any(
            s in lower for s in ("no avoidance target", "no empty objects", "not enough", "unsafe",
                                 "no valid", "not ready", "reject", "no target lane", "insufficient")
        ):
            rejects.add(line.split("]: ", 1)[-1])
    return {"runtime_lane_change_condition_samples": conditions[-5:],
            "runtime_exclusion_log": sorted(rejects)}
