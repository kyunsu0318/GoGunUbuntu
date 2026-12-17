"""Shared trace format for live captures and archived INT92S replays."""
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

PREFIX = "INT92V_FRAME "
HERE = Path(__file__).resolve().parent
BASE = HERE.parent
ARCHIVE = BASE / "int92s.mcYZyf17/run.Pi1pL0am"
OSM = BASE / "int92r.woIi7bNw/synthetic.osm"
CASES = {"parked": "parked_overlap", "ablc": "ablc_static_queue"}
CANDIDATES = ("static_obstacle_avoidance", "avoidance_by_lane_change", "lane_change_right")
VEHICLE = (3.79, 1.1, 0.948)  # INT92S sample vehicle, front, rear, half-width


def read_json(path):
    return json.loads(path.read_text())


def pose_values(pose):
    p, q = pose.position, pose.orientation
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    return [p.x, p.y, p.z, yaw]


def stop_positions(factors):
    points = []
    for factor in factors:
        if isinstance(factor, dict):
            if factor["behavior"] != 3:
                continue
            for cp in factor["control_points"]:
                p = cp["pose"]["position"]
                if abs(cp["velocity"]) < 0.01:
                    points.append([p["x"], p["y"], p["z"]])
        elif factor.behavior == getattr(factor, "STOP", 3):
            for cp in factor.control_points:
                if abs(cp.velocity) < 0.01:
                    p = cp.pose.position
                    points.append([p.x, p.y, p.z])
    return points


def osm_lines(osm):
    root = ET.parse(osm).getroot()
    nodes = {}
    for node in root.findall("node"):
        tags = {tag.get("k"): tag.get("v") for tag in node.findall("tag")}
        nodes[node.get("id")] = [float(tags[k]) for k in ("local_x", "local_y", "ele")]
    boundary_ids = {m.get("ref") for m in root.findall("relation/member")
                    if m.get("role") in ("left", "right")}
    lines = []
    for way in root.findall("way"):
        if way.get("id") not in boundary_ids:
            continue
        points = [nodes[n.get("ref")] for n in way.findall("nd")]
        subtype = way.find("tag[@k='subtype']")
        if subtype is not None and subtype.get("v") == "dashed" and len(points) == 2:
            a, b = points
            length = math.dist(a, b)
            dashed = []
            for start in range(0, math.ceil(length), 6):
                for station in (start, min(start + 3, length)):
                    dashed.append([x + (y-x)*station/length for x, y in zip(a, b)])
            lines.append([5, dashed])  # Marker.LINE_LIST
        else:
            lines.append([4, points])  # Marker.LINE_STRIP
    if not lines:
        raise ValueError("No vector map boundaries")
    return lines


def archive_frames(scenario):
    sys.path.insert(0, str(BASE / "int92q.Q6wO8Li6"))
    from cdr_path import decode

    folder = ARCHIVE / CASES[scenario]
    fixture = read_json(folder / "fixture.json")
    result = read_json(folder / "result.json")
    archived_vehicle = read_json(folder / "geometry_report.json")["scoring"]["vehicle"]
    if tuple(archived_vehicle[k] for k in ("front", "rear", "half_width")) != VEHICLE:
        raise ValueError("Unexpected archived vehicle footprint")

    def path(filename, lane_ids):
        points = decode((folder / filename).read_bytes(), lane_ids=lane_ids)
        return [[x, y, 0.0, yaw, speed] for x, y, yaw, speed in points]

    def location(pose):
        return [pose[k] for k in ("x", "y", "z", "yaw")]

    baseline = path("behavior_path.cdr", True)
    ego = location(fixture["start"])
    first = {"baseline": baseline, "final": [], "map": osm_lines(OSM),
             "ego": ego, "objects": [], "stops": {}, "candidates": {},
             "candidate_seen": {}, "status": "INT92S archive / baseline"}
    yield first

    placement = fixture["obstacle"]
    objects = [[*location(obj), 4.0, 1.8, 1.5]
               for obj in [placement["obstacle"], *placement.get("additional_objects", [])]]
    records = read_json(folder / "avoidance_debug.json")["records"]
    stops = {}
    for key, series in records.items():
        if key.startswith("obstacle:/int92s/planning/planning_factors/") and series:
            stops[key.rsplit("/", 1)[1]] = stop_positions(series[-1]["factors"])
    candidates, seen = {}, {}
    for name in CANDIDATES:
        filename = f"candidate_{name}.cdr"
        if (folder / filename).is_file():
            candidates[name] = path(filename, False)
        seen[name] = result["candidate_counts"][name]["received"] > 0
    yield {"baseline": baseline, "final": path("final_path.cdr", True),
           "ego": ego, "objects": objects, "stops": stops,
           "candidates": candidates, "candidate_seen": seen,
           "status": "INT92S archive / " + result["status"]}
