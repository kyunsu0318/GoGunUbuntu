#!/usr/bin/env python3
"""Audit INT92L inputs and publish a review OSM only after offline checks pass."""
import argparse
from copy import deepcopy
import hashlib
import json
import math
import os
from collections import Counter, defaultdict
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from pyproj import CRS, Transformer
from shapely.geometry import LineString, Point, Polygon

BASE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BASE))
from int8_audit import MAP, audit_pcd, load_yaml, tags  # existing binary PCD reader

SOURCE = BASE / "int92j.6r65XYPa/maps/kcity_2025"
ORIGINAL = BASE / "int76.BZoH9DzD/lanelet2_map.osm"
BOUNDARY_REPORT = BASE / "int92k.LskgrL0n/boundary_report.json"
GEOMETRY_REPORT = BASE / "int92c.zEbQ9LRz/geometry_report.json"
FIXTURE = BASE / "int92b.fEtaX3gF/fixture.json"
CONVERTER_ORIGIN = np.array([302459.942, 4122635.537, 0.0])
# Comparison tolerances. These are independent of planner safety margins.
COORD_EPS = 0.0001
CENTER_XY_EPS = 0.05
CENTER_Z_EPS = 0.01
JOIN_EPS = 0.00001
PCD_XY = 1.0
PCD_Z = 0.5
STEP = 0.5


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def records(name):
    return {row["idx"]: row for row in read(SOURCE / "MGeo" / f"{name}_set.json")}


def xyz(row):
    return np.asarray(row["points"], dtype=float)


def stations(points):
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1))]


def sample(points, at):
    st = stations(points)
    return np.stack([np.interp(at, st, part) for part in points.T], axis=-1)


def grid(start, end):
    return np.linspace(start, end, math.ceil((end - start) / STEP) + 1)


def project(points, line):
    """Closest 2D segment and corresponding interpolated 3D point."""
    delta = np.diff(line, axis=0)
    segment_sq = np.sum(delta[:, :2] ** 2, axis=1)
    denominator = np.where(segment_sq > 0, segment_sq, 1)
    relative = points[:, None, :2] - line[None, :-1, :2]
    ratio = np.clip(np.sum(relative * delta[:, :2], axis=2) / denominator, 0, 1)
    dist = np.linalg.norm(relative - ratio[..., None] * delta[:, :2], axis=2)
    index = np.argmin(dist, axis=1)
    fraction = ratio[np.arange(len(points)), index]
    return (line[index] + fraction[:, None] * delta[index],
            stations(line)[index] + fraction * np.sqrt(segment_sq[index]))


def stats(values):
    values = np.asarray(values)
    if not len(values):
        return None
    return dict(zip(("min", "median", "p95", "max"),
                    np.round(np.percentile(values, [0, 50, 95, 100]), 9).tolist()))


def error_stats(delta):
    return {"xy_m": stats(np.linalg.norm(delta[:, :2], axis=1)),
            "abs_z_m": stats(np.abs(delta[:, 2])), "signed_z_m": stats(delta[:, 2])}


class Osm:
    def __init__(self, root):
        self.root = root
        self.objects = {}
        for kind in ("node", "way", "relation"):
            objects = root.findall(kind)
            self.objects[kind] = {e.get("id"): e for e in objects}
            if len(self.objects[kind]) != len(objects):
                raise ValueError(f"Duplicate OSM {kind} ID")
        self.coords = {i: np.array([float(t[k]) for k in ("local_x", "local_y", "ele")])
                       for i, e in self.objects["node"].items() for t in [tags(e)]}
        if not np.isfinite(list(self.coords.values())).all():
            raise ValueError("Invalid OSM coordinates")
        self.lanes = {i: e for i, e in self.objects["relation"].items()
                      if tags(e).get("type") == "lanelet"}
        self.source = {tags(e)["source_link"]: i for i, e in self.lanes.items()}
        if len(self.source) != len(self.lanes) and all(
            tags(e).get("int92l_segment") is None for e in self.lanes.values()
        ):
            raise ValueError("Duplicate source links")
        self.ways = {i: [nd.get("ref") for nd in e.findall("nd")]
                     for i, e in self.objects["way"].items()}
        self.members = {i: {e.get("role"): e.get("ref") for e in rel.findall("member")
                            if e.get("type") == "way"} for i, rel in self.lanes.items()}
        for refs in self.ways.values():
            if not all(ref in self.coords for ref in refs):
                raise ValueError("Dangling OSM node reference")
        for rel in self.objects["relation"].values():
            for member in rel.findall("member"):
                if member.get("ref") not in self.objects[member.get("type")]:
                    raise ValueError("Dangling OSM relation member")

    def points(self, way):
        return np.array([self.coords[node] for node in self.ways[way]])

    def end(self, lane, end):
        return tuple(self.ways[self.members[lane][side]][end] for side in ("left", "right"))

    def edges(self):
        starts = defaultdict(set)
        for lane in self.lanes:
            starts[self.end(lane, 0)].add(lane)
        return {(lane, following) for lane in self.lanes
                for following in starts[self.end(lane, -1)]}


def coordinate_audit(osm, links, marks, pairs, origin, crs, offset):
    forward = Transformer.from_crs(4326, crs, always_xy=True)
    xml_nodes = list(osm.objects["node"].values())
    x, y = forward.transform([float(e.get("lon")) for e in xml_nodes],
                             [float(e.get("lat")) for e in xml_nodes])
    origin_residual = np.c_[x, y] - origin[:2] - np.array(list(osm.coords.values()))[:, :2]
    origin_error = stats(np.linalg.norm(origin_residual, axis=1))
    graph = read(next(SOURCE.glob("conversion_artifacts/kcity_city/*joined*.json")))["links"]
    hypotheses = {"none": np.zeros(3), "once": offset, "twice": 2 * offset}
    regions = defaultdict(lambda: defaultdict(list))
    boundary_groups = defaultdict(list)
    pair_boundaries = {}
    examples = {}
    graph_ids = 0
    candidate_sources = {p["source"] for p in pairs}
    for link, lane in osm.source.items():
        raw = xyz(links[link])
        center = osm.points(osm.members[lane]["centerline"])
        # Sample by normalized vertex-independent longitudinal station. This exposes
        # along-track shifts as well as lateral shifts without a closest-point bias.
        fractions = np.linspace(0, 1, 11)
        raw_samples = sample(raw, fractions * stations(raw)[-1])
        osm_samples = sample(center, fractions * stations(center)[-1])
        y_band = math.floor(float(raw_samples[5, 1]) / 200) * 200
        groups = ("all", f"raw_mid_y_{y_band:+05d}_to_{y_band + 200:+05d}")
        for name, shift in hypotheses.items():
            for group in groups:
                regions[group][f"center_mgeo_to_int76_{name}"].append(raw_samples + shift - osm_samples)
        if link in graph and graph[link].get("centerline"):
            graph_ids += 1
            pts = np.asarray(graph[link]["centerline"], dtype=float)
            graph_samples = sample(pts, fractions * stations(pts)[-1])
            for name, shift in hypotheses.items():
                for group in groups:
                    regions[group][f"center_mgeo_to_joined_{name}"].append(raw_samples + shift - graph_samples)
        if link in candidate_sources:
            examples[link] = {name: error_stats(raw_samples + shift - osm_samples)
                              for name, shift in hypotheses.items()}
    for row in pairs:
        comparisons = []
        side = row["side"]
        other = "right" if side == "left" else "left"
        for which, bound in (("source", side), ("destination", other)):
            link = row[which]
            osm_bound = osm.points(osm.members[osm.source[link]][bound])
            for mark in row["shared_raw_marks"]:
                actual = xyz(marks[mark])
                raw_samples = sample(actual, grid(0, stations(actual)[-1]))
                by_shift = {}
                for name, shift in hypotheses.items():
                    probe = raw_samples + shift
                    on_osm, _ = project(probe, osm_bound)
                    delta = probe - on_osm
                    boundary_groups[name].append(delta)
                    by_shift[name] = error_stats(delta)
                comparisons.append({"source_link": link, "raw_mark": mark,
                                    "osm_boundary_way": osm.members[osm.source[link]][bound],
                                    "comparison": by_shift})
        pair_boundaries[f'{row["source"]}:{row["destination"]}'] = comparisons
    return {
        "mgeo_utm_origin": origin.tolist(), "converter_utm_origin": CONVERTER_ORIGIN.tolist(),
        "converter_xyz_offset_applied_once": offset.tolist(),
        "utm_origin_delta_minus_offset_xy": (origin[:2] - CONVERTER_ORIGIN[:2] - offset[:2]).tolist(),
        "osm_node_count": len(xml_nodes), "osm_lonlat_roundtrip_xy_m": origin_error,
        "source_link_matches": len(osm.source), "joined_matches": graph_ids,
        "boundary_on_existing_osm": {name: error_stats(np.vstack(values))
                                     for name, values in boundary_groups.items()},
        "shared_boundary_by_pair": pair_boundaries,
        "by_region": {group: {name: error_stats(np.vstack(values)) | {"samples": sum(map(len, values))}
                              for name, values in cases.items()} for group, cases in sorted(regions.items())},
        "candidate_source_examples": examples,
        "osm_origin_pass": origin_error["max"] <= COORD_EPS,
    }


def mark_intervals(center, ids, marks):
    result = []
    for mark in ids:
        row = marks[mark]
        points = xyz(row)
        _, st = project(points[[0, -1]], center)
        if st[1] < st[0]:
            points, st = points[::-1], st[::-1]
        result.append((float(st[0]), float(st[1]), row, points))
    return sorted(result, key=lambda part: part[0])


def cross_section(center, station, lines):
    mid = sample(center, station)
    a, b = sample(center, [station - 0.15, station + 0.15])[:, :2]
    direction = b - a
    normal = np.array([-direction[1], direction[0]]) / np.linalg.norm(direction)
    cut = LineString([mid[:2] - 20 * normal, mid[:2] + 20 * normal])
    points = []
    for line in lines:
        hit = cut.intersection(LineString(line[:, :2]))
        if hit.geom_type != "Point" or hit.is_empty:
            return None
        projected, _ = project(np.array([[hit.x, hit.y, 0.0]]), line)
        points.append(projected[0])
    return np.asarray(points), mid, normal


def width_sections(center, dest, side, pieces, start, end):
    if end <= start:
        return [], np.empty((0, 3))
    result, probes = [], []
    # Include each mark's endpoints in PCD queries. Cross sections are sampled
    # inside each piece so marks ending at oblique cross sections are measurable.
    for station in (grid(start, end)[:-1] + grid(start, end)[1:]) / 2:
        active = [[p for p in group if p[0] <= station <= p[1]] for group in pieces]
        if any(len(group) != 1 for group in active):
            continue
        section = cross_section(center, station, [group[0][3] for group in active] + [dest])
        if section is None:
            continue
        points, mid, normal = section
        signed = (points[:, :2] - mid[:2]) @ normal * (1 if side == "left" else -1)
        outer, shared, far, dst = signed
        k = max(1, math.ceil(max(far - outer, 0) / STEP))
        probes.extend(np.linspace(points[0], points[1], k + 1))
        probes.extend(np.linspace(points[1], points[2], k + 1))
        probes.extend((mid, points[3]))
        result.append((float(station), {
            "source_width": float(shared - outer), "destination_width": float(far - shared),
            "corridor_width": float(far - outer), "far_extent_from_source_center": float(far),
            "center_separation": float(dst), "order_ok": bool(outer < 0 < shared < dst < far),
        }))
    return result, np.asarray(probes).reshape(-1, 3)


def transverse_crossings(own_ids, links, road_geometries):
    """Find interior centerline crossings with an at-grade transverse link."""
    conflicts = set()
    for own_id in own_ids:
        own, own_geom = road_geometries[own_id]
        for link, (other, other_geom) in road_geometries.items():
            if link in own_ids or links[link]["road_id"] == links[own_id]["road_id"]:
                continue
            if not own_geom.crosses(other_geom):
                continue
            intersection = own_geom.intersection(other_geom)
            points = [intersection] if intersection.geom_type == "Point" else intersection.geoms
            for point in points:
                if point.geom_type != "Point":
                    continue
                query = np.array([[point.x, point.y, 0.0]])
                own_point, st = project(query, own)
                other_point, rt = project(query, other)
                if abs(own_point[0, 2] - other_point[0, 2]) > PCD_Z:
                    continue
                a = sample(own, st + 0.25)[0, :2] - sample(own, st - 0.25)[0, :2]
                b = sample(other, rt + 0.25)[0, :2] - sample(other, rt - 0.25)[0, :2]
                denominator = np.linalg.norm(a) * np.linalg.norm(b)
                if denominator > 0 and abs(float(a @ b) / denominator) < math.cos(math.pi / 6):
                    conflicts.add(link)
    return sorted(conflicts)


def candidate_audit(row, osm, links, marks, nodes, roads, crosswalks, light_links, road_geometries, screen):
    source, destination, side = (row[k] for k in ("source", "destination", "side"))
    other = "right" if side == "left" else "left"
    a, b = links[source], links[destination]
    ac, bc = (osm.source[k] for k in (source, destination))
    center, dest = xyz(a), xyz(b)
    source_sides = set(a[f"lane_mark_{side}"])
    dest_sides = set(b[f"lane_mark_{other}"])
    shared = source_sides & dest_sides
    groups = [mark_intervals(center, ids, marks)
              for ids in (a[f"lane_mark_{other}"], shared, b[f"lane_mark_{side}"])]
    length = float(stations(center)[-1])
    dest_length = float(stations(dest)[-1])
    sample_a = sample(center, grid(0, length))
    _, ds = project(sample_a, dest)
    bt = sample(dest, ds + 0.1)[:, :2] - sample(dest, ds - 0.1)[:, :2]
    ss = grid(0, length)
    at = sample(center, ss + 0.1)[:, :2] - sample(center, ss - 0.1)[:, :2]
    dot = np.sum(bt * at, axis=1) / np.linalg.norm(bt, axis=1) / np.linalg.norm(at, axis=1)
    regulations = {i: [e.get("ref") for e in osm.lanes[i].findall("member")
                       if e.get("type") == "relation"] for i in (ac, bc)}
    raw_stops = {r["idx"]: [n for n in (r["from_node_idx"], r["to_node_idx"])
                             if nodes[n].get("on_stop_line")] for r in (a, b)}
    road_flags = {r: {k: roads.get(r, {}).get(k) for k in ("is_pre_junction", "is_suc_junction")}
                  for r in {a["road_id"], b["road_id"]}}
    crosswalk_hits = sorted(i for i, poly in crosswalks.items()
                            if poly.intersects(LineString(center[:, :2]))
                            or poly.intersects(LineString(dest[:, :2])))
    section_rows, probes = width_sections(center, dest, side, groups, 0, length)
    transverse = transverse_crossings({source, destination}, links, road_geometries)
    expected = len(grid(0, length)) - 1
    stats_width = {k: stats([r[k] for _, r in section_rows])
                   for k in ("source_width", "destination_width", "corridor_width",
                             "far_extent_from_source_center", "center_separation")}
    forward = a[f"can_move_{side}_lane"] is True and a[f"{side}_lane_change_dst_link_idx"] == destination
    reverse = b[f"can_move_{other}_lane"] is True and b[f"{other}_lane_change_dst_link_idx"] == source
    signed_direction = bool(np.all(dot > 0) and not a.get("opp_traffic") and not b.get("opp_traffic"))
    runs = []
    for lo, hi, mark, points in groups[1]:
        # A two-stripe marking such as "solid broken" is kept out of both-way runs.
        if mark["lane_shape"] != ["broken"] or mark.get("pass_restr"):
            continue
        if runs and np.linalg.norm(runs[-1][3][-1] - points[0]) <= JOIN_EPS:
            start, _, ids, earlier_points = runs.pop()
            runs.append((start, hi, ids + [mark["idx"]], np.vstack((earlier_points, points[1:]))))
        else:
            runs.append((lo, hi, [mark["idx"]], points))
    broken = []
    for lo, hi, ids, _ in runs:
        sections = [item for s, item in section_rows if lo <= s <= hi]
        if not sections:
            continue
        usable = all(item["order_ok"] for item in sections)
        min_width = min(min(item["source_width"], item["destination_width"]) for item in sections)
        min_far = min(item["far_extent_from_source_center"] for item in sections)
        shift = max(item["center_separation"] for item in sections)
        outbound = screen["obstacle_width_m"] / 2 + screen["vehicle_width_m"] / 2 + (
            screen["obstacle_margin_m"] + screen["envelope_m"]
        ) + (screen["obstacle_offset_m"] if side == "left" else -screen["obstacle_offset_m"])
        max_shift = min_far - screen["vehicle_width_m"] / 2 - screen["boundary_margin_m"]
        # A symmetric four-phase jerk profile and the configured 4 m/s fixture cap
        # give a planning-distance estimate for a move to the other center and back.
        shift = max(shift, outbound, 0.0)
        phase_time = max((32 * shift / screen["nominal_jerk_m_s3"]) ** (1 / 3),
                         2 * math.sqrt(shift / screen["lateral_accel_m_s2"]))
        estimated = ((2 * phase_time + screen["prepare_time_s"]) * screen["fixture_speed_m_s"]
                     + screen["obstacle_length_m"] + screen["goal_buffer_m"])
        broken.append({"start_m": lo, "end_m": hi, "marks": ids, "length_m": hi - lo,
                       "min_lane_width_m": min_width, "min_far_extent_m": min_far,
                       "required_shift_m": outbound, "available_shift_m": max_shift,
                       "round_trip_screen_m": estimated,
                       "geometry_screen": usable and hi - lo >= estimated and max_shift >= outbound
                       and min_width >= screen["vehicle_width_m"] + 2 * screen["boundary_margin_m"]})
    gaps = []
    for group in groups:
        for preceding, following in zip(group, group[1:]):
            gap = preceding[3][-1] - following[3][0]
            if np.linalg.norm(gap) > JOIN_EPS:
                gaps.append({"preceding": preceding[2]["idx"], "following": following[2]["idx"],
                             "xy_m": float(np.linalg.norm(gap[:2])), "abs_z_m": abs(float(gap[2]))})
    gap_count = len(gaps)
    boundary_verified = (source_sides == dest_sides and bool(shared) and
                         len(section_rows) == expected and
                         all(item["order_ok"] for _, item in section_rows) and gap_count == 0)
    signals = {r["idx"]: light_links.get(r["idx"], []) for r in (a, b)}
    junction_evidence = (
        any(value is True for flags in road_flags.values() for value in flags.values())
        or any(raw_stops.values()) or bool(crosswalk_hits) or bool(transverse)
        or any(regulations.values()) or any(signals.values())
    )
    row = row | {
        "forward_allowed_mgeo": forward, "reverse_allowed_mgeo": reverse,
        "destination_vehicle_osm": tags(osm.lanes[bc]).get("participant:vehicle"),
        "same_direction": signed_direction, "heading_dot": stats(dot),
        "source_length_m": length, "destination_length_m": dest_length,
        "shared_raw_marks": sorted(shared), "existing_shared_osm_way":
            osm.members[ac][side] == osm.members[bc][other],
        "mark_group_order": ["source_outer", "shared", "destination_outer"],
        "mark_groups": [[{"id": r["idx"], "shape": r["lane_shape"], "color": r["lane_color"],
                          "type": r["lane_type"], "type_offsets": r.get("lane_type_offset"),
                          "pass_restriction": r.get("pass_restr"), "start_m": lo, "end_m": hi,
                          "length_m": float(stations(points)[-1])}
                         for lo, hi, r, points in group] for group in groups],
        "width_stats_m": stats_width, "full_cross_sections": len(section_rows),
        "expected_cross_sections": expected, "non_contiguous_mark_joins": gap_count,
        "boundary_join_gaps": gaps, "boundary_verified": boundary_verified, "broken_runs": broken,
        "road_junction_flags": road_flags, "stop_nodes": raw_stops,
        "signals": signals, "crosswalk_hits": crosswalk_hits, "osm_regulations": regulations,
        "transverse_at_grade_link_crossings": transverse,
        "junction_evidence": junction_evidence,
    }
    for group in groups:
        for _, _, _, points in group:
            probes = np.vstack((probes, sample(points, grid(0, stations(points)[-1]))))
    probes = np.vstack((probes, sample_a, sample(dest, grid(0, dest_length))))
    return row, groups, probes


def pcd_checks(clouds, candidates, offset):
    query = {}
    for index, points in enumerate(clouds):
        for name, shift in (("native", 0), ("legacy_once", offset)):
            for j, point in enumerate(np.unique(points, axis=0) + shift):
                query[index, name, j] = point
    pcd, matches = audit_pcd(query)
    pcd.pop("tile_sha256")
    accum = defaultdict(list)
    for key, point in query.items():
        nearest = matches.get(key)
        accum[key[:2]].append((point, nearest))
    for index, row in enumerate(candidates):
        evidence = {}
        for name in ("native", "legacy_once"):
            entries = accum[index, name]
            hit = [(p, data) for p, data in entries if data]
            near = [(p, data) for p, data in hit if data["nearest_xy_m_in_tile"] <= PCD_XY]
            gap = [abs(float(p[2]) - data["nearest_z"]) for p, data in near]
            z_min = min(float(p[2]) for p, _ in entries)
            z_max = max(float(p[2]) for p, _ in entries)
            evidence[name] = {
                "samples": len(entries), "with_tile": len(hit),
                "nearest_xy_m": stats([data["nearest_xy_m_in_tile"] for _, data in hit]),
                "with_near_xy": len(near), "near_xy_abs_z_m": stats(gap),
                "with_near_xy_and_z": sum(v <= PCD_Z for v in gap),
                "sample_z_bounds_m": [z_min, z_max],
                "z_envelope_separation_m": max(0, z_min - pcd["bounds_xyz"][1][2],
                                               pcd["bounds_xyz"][0][2] - z_max),
                "passes": len(gap) == len(entries) and all(v <= PCD_Z for v in gap),
                "missing_tiles": sorted({tuple((np.floor(p[:2] / 20) * 20).astype(int).tolist())
                                         for p, data in entries if data is None}),
            }
        row["pcd"] = evidence
    return pcd


def baseline_summary(osm, route):
    edges = osm.edges()
    reg = {i: rel for i, rel in osm.objects["relation"].items()
           if tags(rel).get("type") == "regulatory_element"}
    referenced = Counter(member.get("role") for rel in reg.values() for member in rel.findall("member"))
    subtypes = Counter(tags(rel).get("subtype", "") for rel in reg.values())
    return {
        "objects": {k: len(v) for k, v in osm.objects.items()},
        "lanelets": len(osm.lanes), "regulatory_elements": len(reg),
        "regulatory_subtypes": dict(subtypes), "regulatory_member_roles": dict(referenced),
        "vehicle": dict(Counter(tags(rel).get("participant:vehicle") for rel in osm.lanes.values())),
        "longitudinal_edges": len(edges),
        "fixture_route": route,
        "fixture_route_edges": [{"from": a, "to": b, "shared_both_end_nodes": (a, b) in edges}
                                for a, b in zip(route, route[1:])],
    }


def clip_polyline(points, start, end):
    if not 0 <= start < end <= stations(points)[-1]:
        raise ValueError("Invalid split stations")
    all_s = stations(points)
    return np.vstack((sample(points, start), points[(start < all_s) & (all_s < end)], sample(points, end)))


def station_on_piece(center, station, part, *, start):
    lo, hi, _, points = part
    if abs(station - (lo if start else hi)) <= JOIN_EPS:
        return 0.0 if start else float(stations(points)[-1])
    section = cross_section(center, station, [points])
    if section is None:
        raise ValueError("A split transect does not intersect its raw mark exactly once")
    _, position = project(section[0], points)
    return float(position[0])


def mark_tags(mark, shared, reciprocal):
    shapes = mark["lane_shape"]
    # Directional double stripes require an oriented source convention. Preserve
    # them in the report and stop rather than emit an ambiguous lane-change way.
    if len(shapes) != 1 or shapes[0] not in ("broken", "solid"):
        raise ValueError(f"Unresolved directional marking {mark['idx']}")
    if len(mark["lane_color"]) != 1 or len(mark["lane_type"]) != 1 or mark.get("lane_type_offset") != [0.0]:
        raise ValueError(f"Unresolved marking attributes {mark['idx']}")
    return {
        "type": "line_thin" if mark["lane_width"] <= 0.2 else "line_thick",
        "subtype": "dashed" if shapes == ["broken"] else "solid",
        "color": mark["lane_color"][0],
        "lane_change": "yes" if shared and reciprocal and shapes == ["broken"]
        and not mark.get("pass_restr") else "no",
        "mgeo_boundary": mark["idx"],
    }


def generate(root, row, groups, links, origin, crs, route):
    """Replace only the selected pair. Fail on changed joins or protected references."""
    before = Osm(deepcopy(root))
    original_relations = {r.get("id"): r for r in root.findall("relation")}
    a, b, side = (row[k] for k in ("source", "destination", "side"))
    first, second = before.source[a], before.source[b]
    old_ids = (first, second)
    center, dest = xyz(links[a]), xyz(links[b])
    length, dest_length = float(stations(center)[-1]), float(stations(dest)[-1])
    breaks = sorted([0.0, length] + [s for group in groups for lo, hi, _, _ in group
                                    for s in (lo, hi) if JOIN_EPS < s < length - JOIN_EPS])
    cuts = [breaks[0]]
    for station in breaks[1:]:
        if station - cuts[-1] > JOIN_EPS:
            cuts.append(station)
    if len(cuts) > 2:
        if set(old_ids) & set(route):
            raise ValueError("Splitting would change the preserved fixture's lanelet sequence")
        if any(m.get("ref") in old_ids and m.get("type") == "relation"
               for rel in before.objects["relation"].values() for m in rel.findall("member")):
            raise ValueError("An existing relation references a lanelet that requires splitting")
        if any(m.get("role") not in ("left", "right", "centerline")
               for i in old_ids for m in before.lanes[i].findall("member")):
            raise ValueError("Splitting would require relocating a regulatory member")
    final_roles = ("right", "left") if side == "left" else ("left", "right")
    boundary_owners = [((first, final_roles[0]),),
                       ((first, side), (second, final_roles[0])),
                       ((second, final_roles[1]),)]
    for owners in boundary_owners:
        for lane, role in owners:
            way = before.members[lane][role]
            if any(way in refs.values() for i, refs in before.members.items() if i not in old_ids):
                raise ValueError("Replacement would detach a shared boundary on an untouched lanelet")
    # Reuse old endpoint IDs only when they already lie on the measured geometry.
    endpoint_ids = {}
    for edge_index, owners in enumerate(boundary_owners):
        for end_index, group_part in ((0, groups[edge_index][0]), (-1, groups[edge_index][-1])):
            point = group_part[3][end_index]
            refs = {before.ways[before.members[i][role]][end_index] for i, role in owners}
            if len(refs) != 1 or any(np.linalg.norm(before.coords[n] - point) > JOIN_EPS for n in refs):
                raise ValueError(f"Raw boundary {group_part[2]['idx']} cannot reuse baseline endpoint IDs")
            endpoint_ids[edge_index, end_index] = refs.pop()

    converter = Transformer.from_crs(crs, 4326, always_xy=True)
    oid = max(int(i) for objects in before.objects.values() for i in objects)

    def new(kind, **attr):
        nonlocal oid
        oid += 1
        return ET.SubElement(root, kind, id=str(oid), visible="true", **attr)

    def add_tags(element, attrs):
        for key, value in attrs.items():
            ET.SubElement(element, "tag", k=key, v=str(value))

    def node(point):
        lon, lat = converter.transform(*(point[:2] + origin[:2]))
        e = new("node", lat=f"{lat:.10f}", lon=f"{lon:.10f}")
        add_tags(e, {key: f"{value:.9f}" for key, value in
                     zip(("local_x", "local_y", "ele"), point)})
        return e.get("id")

    def way(points, attrs, start=None, end=None):
        e = new("way")
        refs = [start or node(points[0]), *(node(point) for point in points[1:-1]),
                end or node(points[-1])]
        for ref in refs:
            ET.SubElement(e, "nd", ref=ref)
        add_tags(e, attrs)
        return e.get("id"), refs[-1]

    boundaries_end = [None] * 3
    boundaries_point = [None] * 3
    centers_end = [None] * 2
    lane_ids = [[], []]
    shared_ways = []
    dest_start = 0.0
    for index, (lo, hi) in enumerate(zip(cuts, cuts[1:])):
        final = index == len(cuts) - 2
        way_ids, arrays = [], []
        for edge_index, group in enumerate(groups):
            active = [p for p in group if p[0] - JOIN_EPS <= lo and hi <= p[1] + JOIN_EPS]
            if len(active) != 1:
                raise ValueError("Gap/overlap at boundary attribute split")
            part = active[0]
            points = clip_polyline(part[3], station_on_piece(center, lo, part, start=True),
                                   station_on_piece(center, hi, part, start=False))
            if index and np.linalg.norm(points[0] - boundaries_point[edge_index]) > JOIN_EPS:
                raise ValueError("Raw boundary pieces do not join in XYZ")
            start = endpoint_ids[edge_index, 0] if index == 0 else boundaries_end[edge_index]
            end = endpoint_ids[edge_index, -1] if final else None
            wid, boundaries_end[edge_index] = way(points, mark_tags(part[2], edge_index == 1, True),
                                                 start, end)
            boundaries_point[edge_index] = points[-1]
            way_ids.append(wid)
            arrays.append(points)
        shared_ways.append(way_ids[1])
        dest_end = dest_length
        if not final:
            section = cross_section(center, hi, [dest])
            if section is None:
                raise ValueError("Cannot split destination centerline at shared station")
            _, position = project(section[0], dest)
            dest_end = float(position[0])
        segment_centers = [clip_polyline(center, lo, hi), clip_polyline(dest, dest_start, dest_end)]
        dest_start = dest_end
        for leg, lane in enumerate(old_ids):
            pair = [(0, 1), (1, 2)][leg]
            left, right = pair[::-1] if side == "left" else pair
            line = segment_centers[leg]
            polygon = Polygon(np.vstack((arrays[left][:, :2], arrays[right][::-1, :2])))
            if not polygon.is_valid or not polygon.buffer(JOIN_EPS).covers(LineString(line[:, :2])):
                raise ValueError("Split polygon does not contain MGeo centerline")
            center_id, centers_end[leg] = way(line, {"type": "virtual", "review_role": "centerline"},
                                              centers_end[leg])
            if index == 0:
                relation = original_relations[lane]
                for member in list(relation.findall("member")):
                    if member.get("role") in ("left", "right", "centerline"):
                        relation.remove(member)
            else:
                relation = new("relation")
                add_tags(relation, tags(before.lanes[lane]))
            if len(cuts) > 2:
                add_tags(relation, {"int92l_segment": index + 1})
            for role, ref in (("left", way_ids[left]), ("right", way_ids[right]), ("centerline", center_id)):
                ET.SubElement(relation, "member", type="way", ref=ref, role=role)
            lane_ids[leg].append(relation.get("id"))
    validate_generated(before, Osm(root), old_ids, lane_ids, side, shared_ways, route)
    root[:] = root.findall("MetaInfo") + root.findall("node") + root.findall("way") + root.findall("relation")
    return {"pairs": lane_ids, "shared_ways": shared_ways, "split_station_m": cuts,
            "existing_longitudinal_edges_preserved": True, "existing_regulatory_objects_preserved": True}


def validate_generated(before, after, old, lane_ids, side, shared, route):
    end_map = {i: leg[-1] for i, leg in zip(old, lane_ids)}
    expected = {(end_map.get(a, a), b) for a, b in before.edges()}
    expected.update((a, b) for leg in lane_ids for a, b in zip(leg, leg[1:]))
    if after.edges() != expected:
        raise ValueError("Generated longitudinal adjacency differs from baseline plus split joins")
    if any((a, b) not in after.edges() for a, b in zip(route, route[1:])):
        raise ValueError("Fixture route adjacency changed")
    other = "right" if side == "left" else "left"
    for a, b, way in zip(*lane_ids, shared):
        if not after.members[a][side] == after.members[b][other] == way:
            raise ValueError("Generated lanelets must share the identical boundary way")
        for new, original in zip((a, b), old):
            if tags(after.lanes[new]).get("participant:vehicle") != tags(before.lanes[original]).get("participant:vehicle"):
                raise ValueError("Traffic restriction changed")
    def stable_members(rel):
        return sorted(tuple(sorted(m.attrib.items())) for m in rel.findall("member")
                      if m.get("role") not in ("left", "right", "centerline"))

    for original, leg in zip(old, lane_ids):
        old_relation = before.lanes[original]
        for lane in leg:
            relation = after.lanes[lane]
            actual_tags = tags(relation)
            actual_tags.pop("int92l_segment", None)
            if actual_tags != tags(old_relation) or stable_members(relation) != stable_members(old_relation):
                raise ValueError("Existing lanelet tags or regulatory members changed")
    for kind, items in before.objects.items():
        for key, element in items.items():
            if kind == "relation" and key in old:
                continue
            if ET.tostring(element) != ET.tostring(after.objects[kind][key]):
                raise ValueError(f"Existing OSM {kind} {key} was modified")


def atomic_write(path, render, *, new_only=False):
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=f".{path.name}.", delete=False) as stream:
        tmp = Path(stream.name)
        try:
            render(stream)
            stream.flush()
            if new_only:
                os.link(tmp, path)
            else:
                os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)


def inputs():
    boundary_prior = read(BOUNDARY_REPORT)
    pairs = boundary_prior["route_candidates"]
    if len(pairs) != 15 or len({(p["source"], p["destination"]) for p in pairs}) != 15:
        raise ValueError("INT92K candidate list must identify 15 unique pairs")
    correction = boundary_prior["coordinate_transform"]
    offset = np.array([correction["dx"], correction["dy"], -correction["dz"]])
    loop_geometry = read(next(SOURCE.glob("conversion_artifacts/kcity_loop/*geometry.json")))
    if offset[2] != -loop_geometry["height_offset_candidate"]["median_offset"]:
        raise ValueError("INT92K Z correction differs from loop artifact")
    info = read(SOURCE / "MGeo/global_info.json")
    origin = np.array(info["local_origin_in_global"], dtype=float)
    crs = CRS.from_user_input(info["global_coordinate_system"])
    if crs.to_epsg() != 32652 or not np.isfinite(origin).all():
        raise ValueError("Invalid MGeo projection or origin")
    if load_yaml(MAP / "map_projector_info.yaml") != {"projector_type": "Local"}:
        raise ValueError("Expected a Local projector for INT76")
    return pairs, offset, loop_geometry["height_offset_candidate"], info, origin, crs


def run(report):
    pairs, offset, height_fit, info, origin, crs = inputs()
    route = list(map(str, read(FIXTURE)["expected_lanelets"]))
    root = ET.parse(ORIGINAL).getroot()
    osm = Osm(root)
    links, marks, nodes, roads = (records(k) for k in ("link", "lane_boundary", "node", "road"))
    road_geometries = {k: (xyz(links[k]), LineString(xyz(links[k])[:, :2])) for k in osm.source}
    crosswalks = {k: Polygon(xyz(r)[:, :2]) for k, r in records("singlecrosswalk").items()}
    light_links = defaultdict(list)
    for k, light in records("traffic_light").items():
        for link in light["link_id_list"]:
            light_links[link].append(k)
    report["junction_sets"] = {k: len(records(k)) for k in ("junction", "junction_group")}
    report["source_osm_sha256"] = hashlib.sha256(ORIGINAL.read_bytes()).hexdigest()
    report["baseline"] = baseline_summary(osm, route)
    report["coordinate_audit"] = coordinate_audit(osm, links, marks, pairs, origin, crs, offset)
    report["coordinate_audit"].update(workspace_origin=info["workspace_origin"], legacy_height_fit=height_fit)
    space = read(GEOMETRY_REPORT)
    screen = {
        "vehicle_width_m": space["sample_vehicle_width_m"],
        "obstacle_width_m": space["obstacle_width_m"],
        "obstacle_offset_m": space["obstacle_offset_m"],
        # INT92B vehicle/avoidance fixture and static avoidance parameters.
        "obstacle_length_m": 4.0, "fixture_speed_m_s": 4.0,
        "obstacle_margin_m": 0.7, "envelope_m": 0.1, "boundary_margin_m": 0.3,
        "nominal_jerk_m_s3": 0.2, "lateral_accel_m_s2": 0.5,
        "prepare_time_s": 1.0, "goal_buffer_m": 3.0,
    }
    report["geometry_screen"] = screen
    rows, groups, probes = zip(*(candidate_audit(
        p, osm, links, marks, nodes, roads, crosswalks, light_links, road_geometries, screen
    ) for p in pairs))
    report["candidates"] = rows
    report["pcd"] = pcd_checks(probes, rows, offset)
    report["pcd"].update({"xy_probe_m": PCD_XY, "z_probe_m": PCD_Z,
                          "projector": "Local", "frame_used_for_generation": "native"})
    coord = report["coordinate_audit"]
    coord["centerline_comparison_xy_m"] = CENTER_XY_EPS
    coord["centerline_comparison_z_m"] = CENTER_Z_EPS
    # INT76 contains both faithfully copied and estimated connector centers.
    # Validate exact origin globally, and exact source/destination center geometry
    # independently for each replacement corridor before attempting modification.
    archive_pass = (coord["osm_origin_pass"] and
                    all(edge["shared_both_end_nodes"] for edge in report["baseline"]["fixture_route_edges"]))
    attempts = []
    for index, row in enumerate(rows):
        reasons = []
        if not archive_pass:
            reasons.append("int76_coordinate_origin_or_fixture_endpoint_graph_failed")
        if not row["pcd"]["native"]["passes"]:
            reasons.append("native_pcd_xy_z_coverage_failed")
        if not row["forward_allowed_mgeo"] or not row["reverse_allowed_mgeo"] or not row["same_direction"]:
            reasons.append("mgeo_reciprocal_direction_failed")
        if row["destination_vehicle_osm"] != "yes":
            reasons.append("destination_vehicle_restricted_in_base_osm")
        if row["junction_evidence"]:
            reasons.append("junction_signal_stop_or_crosswalk_evidence")
        if not row["boundary_verified"]:
            reasons.append("raw_boundary_coverage_order_or_joins_failed")
        if any(mark["shape"] not in (["solid"], ["broken"])
               for group in row["mark_groups"] for mark in group):
            reasons.append("directional_double_stripe_mapping_unverified")
        if not any(part["geometry_screen"] for part in row["broken_runs"]):
            reasons.append("broken_run_width_or_length_screen_failed")
        center_errors = {}
        for link in (row["source"], row["destination"]):
            raw = xyz(links[link])
            existing = osm.points(osm.members[osm.source[link]]["centerline"])
            original_samples = sample(raw, grid(0, stations(raw)[-1]))
            counterpart = sample(existing, grid(0, stations(existing)[-1]))
            matched, _ = project(original_samples, existing)
            matched_reverse, _ = project(counterpart, raw)
            center_errors[link] = error_stats(np.vstack((original_samples - matched, counterpart - matched_reverse)))
        row["symmetric_center_error_native"] = center_errors
        if any(result["xy_m"]["max"] > CENTER_XY_EPS or result["abs_z_m"]["max"] > CENTER_Z_EPS
               for result in center_errors.values()):
            reasons.append("candidate_osm_center_differs_from_raw_geometry")
        row["generation_blockers"] = reasons
        if not reasons:
            try:
                candidate_root = ET.parse(ORIGINAL).getroot()
                change = generate(candidate_root, row, groups[index], links, origin, crs, route)
                report.update(status="PASS", selected_pair=[row["source"], row["destination"]],
                              map_change=change, failed_generation_attempts=attempts)
                return candidate_root
            except ValueError as err:
                attempts.append({"source": row["source"], "destination": row["destination"], "reason": str(err)})
    geometry_only = [row for row in rows if row["boundary_verified"] and not row["junction_evidence"]
                     and row["forward_allowed_mgeo"] and row["reverse_allowed_mgeo"] and row["same_direction"]
                     and any(part["geometry_screen"] for part in row["broken_runs"])]
    geometry_only.sort(key=lambda row: (
        "directional_double_stripe_mapping_unverified" in row["generation_blockers"],
        -max(part["length_m"] for part in row["broken_runs"] if part["geometry_screen"]),
    ))
    report["geometry_only_shortlist"] = [
        {"source": row["source"], "destination": row["destination"],
         "generation_blockers": row["generation_blockers"]} for row in geometry_only
    ]
    report.update(status="PARTIAL" if archive_pass else "FAIL", selected_pair=None,
                  map_change=None, failed_generation_attempts=attempts)
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    output = args.output_dir.resolve()
    if not output.is_dir() or output == ORIGINAL.parent:
        parser.error("Use an existing output directory separate from the input OSM")
    output_map = output / "int92l_test_map.osm"
    if output_map.exists() or output_map.is_symlink():
        parser.error("The output map already exists. Use a fresh directory.")
    report = {"status": "FAIL", "control": "CONTROL_BLOCKED", "driving_permitted": False,
              "review_only": True, "map_file": None}
    try:
        result = run(report)
        if result is not None:
            ET.indent(result)
            atomic_write(output_map, lambda s: ET.ElementTree(result).write(s, encoding="utf-8",
                                                                           xml_declaration=True),
                         new_only=True)
            report["map_file"] = str(output_map)
    except (OSError, KeyError, TypeError, ValueError, ET.ParseError) as err:
        report.update(status="FAIL", error=str(err))
    atomic_write(output / "verification.json",
                 lambda s: s.write((json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n").encode()))
    print(f'{report["status"]} | map={report["map_file"]} | {output / "verification.json"}')
    return {"PASS": 0, "PARTIAL": 2, "FAIL": 1}[report["status"]]


if __name__ == "__main__":
    sys.exit(main())
