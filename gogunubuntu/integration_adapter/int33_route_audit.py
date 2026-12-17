"""Audit ERP42 Lanelet2 endpoint topology from local files without ROS."""

import argparse
import ast
import csv
import json
import math
from collections import defaultdict, deque

from int8_audit import BUNDLE, LIVE, MAP, geometry, load_yaml, read_osm

ACTIVE_MAP = "lanelet2_map.osm"


def successors(lanelet_ids, ways, relations):
    starts = defaultdict(list)
    ends = {}
    for lanelet in sorted(lanelet_ids):
        members, attrs = relations[lanelet]
        if attrs.get("one_way") != "yes":
            raise ValueError(f"Expected one-way lanelet: {lanelet}")
        limits = {role: ways[ref] for kind, ref, role in members
                  if kind == "way" and role in {"left", "right"}}
        left, right = limits["left"], limits["right"]
        starts[left[0], right[0]].append(lanelet)
        ends[lanelet] = (left[-1], right[-1])
    return {lanelet: [other for other in starts[end] if other != lanelet]
            for lanelet, end in ends.items()}


def reach(graph, start):
    parents = {start: None}
    queue = deque([start])
    while queue:
        current = queue.popleft()
        for other in graph[current]:
            if other not in parents:
                parents[other] = current
                queue.append(other)
    return parents


def path_to(parents, goal):
    path = []
    if goal in parents:
        while goal is not None:
            path.append(goal)
            goal = parents[goal]
    return path[::-1]


def centerline_projection(point, line):
    best = None
    traveled = 0.0
    for start, end in zip(line, line[1:]):
        dx, dy = end[0] - start[0], end[1] - start[1]
        length = math.hypot(dx, dy)
        if not length:
            continue
        fraction = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length**2
        fraction = min(1.0, max(0.0, fraction))
        x, y = start[0] + fraction * dx, start[1] + fraction * dy
        distance = math.hypot(point[0] - x, point[1] - y)
        if best is None or distance < best["offset_xy_m"]:
            best = {
                "offset_xy_m": distance, "s_m": traveled + fraction * length,
                "map_z_m": start[2] + fraction * (end[2] - start[2]),
                "tangent_deg": math.degrees(math.atan2(dy, dx)),
            }
        traveled += length
    if best is None:
        raise ValueError("Centerline lacks a finite-length segment")
    return dict(best, length_m=traveled)


def source_value(file, name):
    for node in ast.parse(file.read_bytes()).body:
        if isinstance(node, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == name for target in node.targets
        ):
            return node.value
    raise ValueError(f"Missing {name} in {file}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start", nargs=2, type=float, default=(-14.0868883, -224.0942841),
                        metavar=("X", "Y"))
    start = parser.parse_args().start
    if not all(map(math.isfinite, start)):
        parser.error("--start requires finite XY")
    if load_yaml(MAP / "map_projector_info.yaml") != {"projector_type": "Local"}:
        raise SystemExit("Expected the bundle's Local map projector")

    goal = ast.literal_eval(source_value(
        BUNDLE / "06_execution/city30_autoware_continuous_destination.py", "DESTINATION"
    ))
    graphs = {file.name: read_osm(file) for file in sorted(MAP.glob("*.osm"))}
    meta, roads, _, ways, relations = graphs[ACTIVE_MAP]
    if meta["dangling_references"] or meta["invalid_lanelet_sides"]:
        raise SystemExit("Invalid OSM references or lanelet boundaries")
    allowed = {key for key, attrs, *_ in roads if attrs.get("participant:vehicle") == "yes"}
    centers = {key: center for key, _, _, _, center in roads}
    start_geom, goal_geom = geometry(start, roads), geometry(goal, roads)
    start_ids = start_geom["inside_vehicle_allowed"]
    goal_ids = goal_geom["inside_vehicle_allowed"]
    if len(start_ids) != 1 or len(goal_ids) != 1:
        raise SystemExit(f"Expected one allowed lanelet for each endpoint: {start_ids=}, {goal_ids=}")
    start_id, goal_id = start_ids[0], goal_ids[0]
    graph = successors(allowed, ways, relations)
    parents = reach(graph, start_id)
    route = path_to(parents, goal_id)
    reverse = path_to(reach(graph, goal_id), start_id)
    start_center = centerline_projection(start, centers[start_id])
    goal_center = centerline_projection(goal, centers[goal_id])

    stop_expr = source_value(LIVE / "kcity.py", "STOPS")
    if not (isinstance(stop_expr, ast.Subscript) and isinstance(stop_expr.value, ast.Name)
            and stop_expr.value.id == "PATH" and isinstance(stop_expr.slice, ast.Slice)):
        raise SystemExit("Unexpected Hjb stop selection")
    bounds = [None if node is None else ast.literal_eval(node)
              for node in (stop_expr.slice.lower, stop_expr.slice.upper, stop_expr.slice.step)]
    with (LIVE / "path.csv").open(newline="") as stream:
        csv_points = [tuple(float(row[axis]) for axis in ("x", "y", "z"))
                      for row in csv.DictReader(stream)]
    stops = []
    for index in range(len(csv_points))[slice(*bounds)]:
        point = csv_points[index]
        matches = {name: geometry(point, map_data[1]) for name, map_data in graphs.items()}
        stops.append({
            "source_csv_index": index, "xyz": point,
            "map_matches": matches,
            "reachable_allowed_lanelets_active_map": sorted(
                parents.keys() & set(matches[ACTIVE_MAP]["inside_vehicle_allowed"])
            ),
        })

    result = {
        "route_method": "matched directed left/right boundary endpoint node IDs, vehicle=yes only",
        "active_map": ACTIVE_MAP, "osm_sha256": meta["sha256"],
        "start": {"xy": start, "osm_geometry": start_geom, "centerline_projection": start_center},
        "goal": {"xy": goal, "osm_geometry": goal_geom, "centerline_projection": goal_center},
        "alternate_map_start_goal": {
            name: [geometry(start, data[1]), geometry(goal, data[1])]
            for name, data in graphs.items() if name != ACTIVE_MAP
        },
        "allowed_lanelets": len(graph), "directed_successor_edges": sum(map(len, graph.values())),
        "reachable_allowed_lanelets_from_start": len(parents),
        "allowed_lanelets_with_one_successor": sum(len(next_lanes) == 1 for next_lanes in graph.values()),
        "start_to_goal_straight_line_m": math.dist(start, goal),
        "route_lanelet_ids": route, "reverse_route_lanelet_ids": reverse,
        "route_source_links": [relations[key][1]["source_link"] for key in route],
        "web_stops": stops,
    }
    if route:
        segment_lengths = [sum(math.dist(a[:2], b[:2]) for a, b in zip(centers[key], centers[key][1:]))
                           for key in route]
        result["centerline_length_between_xy_projections_m"] = (
            sum(segment_lengths[:-1]) - start_center["s_m"] + goal_center["s_m"]
        )
        result["max_centerline_join_gap_m"] = max(
            (math.dist(centers[a][-1][:2], centers[b][0][:2]) for a, b in zip(route, route[1:])),
            default=0.0,
        )
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
