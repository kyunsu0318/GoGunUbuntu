#!/usr/bin/env python3
"""Create and route an isolated, read-only-via-inputs vector-map test fixture."""
import hashlib
import json
import math
import os
import sys
import tempfile
from collections import deque
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from pyproj import Transformer
from shapely.geometry import LineString, Polygon

OUT = Path(__file__).resolve().parent
PRIOR = OUT.parent / "int92l.CmuLyvfs"
sys.path.insert(0, str(PRIOR))
import generate_test_map as prior

LEGACY_GLOBAL = Path.home() / "morai_project_backup/20261110/mgeo_data/kcity/global_info.json"
REFERENCE_VARIANT = prior.MAP / "lanelet2_map_erp42_centerline_v2_1797087111765655325.osm"
STEM = "int92m_vector_fixture.osm"
TRIM = 0.5  # keep end transects inside all measured lines
GROUND_RADIUS = 0.75
GROUND_MIN_RETURNS = 5
GROUND_BAND = 0.30


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def candidate_geometry(row, links, marks):
    source, destination, side = (row[k] for k in ("source", "destination", "side"))
    raw_a, raw_b = links[source], links[destination]
    center, dest = map(prior.xyz, (raw_a, raw_b))
    other = "left" if side == "right" else "right"
    marking_ids = [raw_a[f"lane_mark_{other}"], sorted(row["shared_raw_marks"]), raw_b[f"lane_mark_{side}"]]
    groups = [prior.mark_intervals(center, ids, marks) for ids in marking_ids]
    return center, dest, groups


def seam_report(base, row, groups):
    src, dst = (base.source[row[k]] for k in ("source", "destination"))
    side = row["side"]
    other = "left" if side == "right" else "right"
    owners = [[(src, other)], [(src, side), (dst, other)], [(dst, side)]]
    results = []
    for group, sides in zip(groups, owners):
        for end in (0, -1):
            part = group[end]
            for lane, role in sides:
                way = base.members[lane][role]
                delta = part[3][end] - base.points(way)[end]
                results.append({"lane": lane, "role": role, "end": "start" if end == 0 else "end",
                                "mark": part[2]["idx"], "node": base.ways[way][end],
                                "xy_m": float(np.linalg.norm(delta[:2])), "abs_z_m": abs(float(delta[2])),
                                "xyz_m": float(np.linalg.norm(delta))})
    return {"endpoints": results, "max_xyz_m": max(r["xyz_m"] for r in results),
            "shared_way_nodes_match": all(
                base.ways[base.members[src][side]][e] == base.ways[base.members[dst][other]][e] for e in (0, -1)
            )}


def clip_fixture(center, dest, groups, row):
    need(all(len(group) == 1 for group in groups), "Selected fixture requires raw-piece junction review")
    pieces = [group[0] for group in groups]
    need(pieces[1][2]["lane_shape"] == ["broken"], "The shared marking is not wholly broken")
    lo = max(piece[0] for piece in pieces) + TRIM
    hi = min(piece[1] for piece in pieces) - TRIM
    cut = (lo + hi) / 2
    need(hi - lo >= row["broken_runs"][0]["round_trip_screen_m"], "Insufficient measured fixture length")
    boundaries = [piece[3] for piece in pieces]
    points = []
    for s in (lo, cut, hi):
        section = prior.cross_section(center, s, boundaries + [dest])
        need(section is not None, "Station does not cross both lanes and all three measured boundaries")
        points.append(section[0])
    stations = [[float(prior.project(point[j:j+1], line)[1][0]) for point in points]
                for j, line in enumerate(boundaries + [dest])]
    clip_a = prior.clip_polyline(center, lo, hi)
    clip_b = prior.clip_polyline(dest, stations[3][0], stations[3][2])
    length = float(prior.stations(clip_a)[-1])
    mid = cut - lo
    clipped_groups = [
        [(start, end, piece[2], prior.clip_polyline(piece[3], s0, s1))
         for start, end, s0, s1 in zip((0.0, mid), (mid, length), along, along[1:])]
        for piece, along in zip(pieces, stations)
    ]
    # Confirm every dense transect is present and correctly ordered in the clipped corridor.
    sections, _ = prior.width_sections(clip_a, clip_b, row["side"], clipped_groups, 0, length)
    need(len(sections) == len(prior.grid(0, length)) - 1 and all(item["order_ok"] for _, item in sections),
         "Clipped fixture has an invalid or missing measured cross section")
    return clip_a, clip_b, clipped_groups, {"source_stations_m": [lo, cut, hi],
                                          "length_m": length, "cross_sections": len(sections),
                                          "corridor_min_width_m": min(v["corridor_width"] for _, v in sections)}


def scaffold(root, baseline, row, groups, origin, crs):
    """Supply exact raw seam IDs to the existing generator on an isolated subgraph."""
    relations = {e.get("id"): e for e in root.findall("relation")}
    oid = max(int(i) for objects in baseline.objects.values() for i in objects)
    projection = Transformer.from_crs(crs, 4326, always_xy=True)

    def new(kind, **attrs):
        nonlocal oid
        oid += 1
        return ET.SubElement(root, kind, id=str(oid), visible="true", **attrs)

    way_ids = []
    for group in groups:
        way = new("way")
        way_ids.append(way.get("id"))
        # Only endpoints are needed by the INT92L generator's seam checks.
        for point in (group[0][3][0], group[-1][3][-1]):
            lon, lat = projection.transform(*(point[:2] + origin[:2]))
            node = new("node", lon=f"{lon:.10f}", lat=f"{lat:.10f}")
            for k, v in zip(("local_x", "local_y", "ele"), point):
                ET.SubElement(node, "tag", k=k, v=f"{v:.9f}")
            ET.SubElement(way, "nd", ref=node.get("id"))
    a, b = (baseline.source[row[k]] for k in ("source", "destination"))
    for i, lane in enumerate((a, b)):
        left, right = way_ids[i:i+2]
        if row["side"] == "left":
            left, right = right, left
        for member in relations[lane].findall("member"):
            if member.get("role") in ("left", "right"):
                member.set("ref", left if member.get("role") == "left" else right)
    return set(way_ids)


def fixture(root, baseline, row, links, marks, origin, crs, route):
    center, dest, groups = candidate_geometry(row, links, marks)
    clip_a, clip_b, isolated_groups, measurements = clip_fixture(center, dest, groups, row)
    source, destination = (row[k] for k in ("source", "destination"))
    ids = {baseline.source[source], baseline.source[destination]}
    need(not ids.intersection(route), "Test fixture would replace a lane in the INT92B route")
    for link in (source, destination):
        data = links[link]
        need(not any(data.get(flag) for flag in ("lazy_init", "is_lane_change_link", "opp_traffic", "hov"))
             and data.get("link_type") == "6" and data.get("road_type") == "1",
             f"Selected raw link {link} is not an unrestricted general road link")
    working_links = {source: {**links[source], "points": clip_a.tolist()},
                     destination: {**links[destination], "points": clip_b.tolist()}}
    temporary_ways = scaffold(root, baseline, row, isolated_groups, origin, crs)
    change = prior.generate(root, row, isolated_groups, working_links, origin, crs, route)
    destination_ids = set(change["pairs"][1])
    for element in list(root):
        if element.tag == "way" and element.get("id") in temporary_ways:
            root.remove(element)
        if element.tag == "relation" and element.get("id") in destination_ids:
            member = element.find("tag[@k='participant:vehicle']")
            need(member is not None and member.get("v") == "no", "Unexpected source vehicle restriction")
            member.set("v", "yes")
    root.set("generator", "INT92M isolated offline vector fixture")
    root.set("int92m_driving_permitted", "false")
    change["offline_destination_vehicle_yes"] = sorted(destination_ids)
    change["fixture_geometry"] = measurements
    # INT92L's assertion applies to the isolated seed; record actual full baseline edges below.
    change.pop("existing_longitudinal_edges_preserved")
    return change


def same_element(a, b):
    """Compare XML content independently of indentation."""
    return (a.tag == b.tag and a.attrib == b.attrib and (a.text or "").strip() == (b.text or "").strip()
            and len(a) == len(b) and all(same_element(p, q) for p, q in zip(a, b)))


def route_path(graph, start, goal):
    pending = deque([(start, [start])])
    seen = {start}
    while pending:
        at, path = pending.popleft()
        if at == goal:
            return path
        for adj in sorted(graph.get(at, ())):
            if adj not in seen:
                seen.add(adj)
                pending.append((adj, path + [adj]))
    return None


def verify_vector(path, baseline, change, row, original_route, origin, crs, marks):
    """Reload serialized XML; verify regulatory objects, marks and ID-based reachability."""
    output = prior.Osm(ET.parse(path).getroot())
    a, b = change["pairs"]
    selected = set(a + b)
    replaced = {a[0], b[0]}
    need(set(output.lanes) == set(baseline.lanes).union(selected), "Unexpected lanelet change")
    for kind, objects in baseline.objects.items():
        for i, element in objects.items():
            if kind != "relation" or i not in replaced:
                need(i in output.objects[kind] and same_element(element, output.objects[kind][i]),
                     f"Existing {kind} {i} changed")
    edges = output.edges()
    original_edges = baseline.edges()
    removed = {edge for edge in original_edges if set(edge) & replaced}
    fixture_edges = {(a[0], a[1]), (b[0], b[1])}
    need(edges == (original_edges - removed) | fixture_edges,
         "External connection was introduced or an unaffected baseline edge changed")
    need(all(edge in edges for edge in zip(original_route, original_route[1:])),
         "INT92B route continuity changed")
    side = row["side"]
    other = "left" if side == "right" else "right"
    lane_change = set()
    trace = []
    projected = Transformer.from_crs(4326, crs, always_xy=True)
    for src, dest, common in zip(a, b, change["shared_ways"]):
        need(output.members[src][side] == output.members[dest][other] == common,
             "Selected lanelets do not share the same way")
        common_tags = prior.tags(output.objects["way"][common])
        if common_tags.get("subtype") == "dashed" and common_tags.get("lane_change") == "yes":
            lane_change.update({(src, dest), (dest, src)})
        for lane in (src, dest):
            attrs = prior.tags(output.lanes[lane])
            need(attrs.get("participant:vehicle") == "yes" and attrs.get("review_only") == "yes",
                 "Fixture tags do not permit an isolated vehicle routing check")
            refs = output.members[lane]
            left, right, center = (output.points(refs[r]) for r in ("left", "right", "centerline"))
            polygon = Polygon(np.vstack((left[:, :2], right[::-1, :2])))
            need(polygon.is_valid and polygon.buffer(prior.JOIN_EPS).covers(LineString(center[:, :2])),
                 "Reloaded polygon fails centerline containment")
            for role in ("left", "right"):
                way = refs[role]
                way_attrs = prior.tags(output.objects["way"][way])
                raw = marks[way_attrs["mgeo_boundary"]]
                pts = output.points(way)
                closest, _ = prior.project(pts, prior.xyz(raw))
                need(float(np.linalg.norm(pts - closest, axis=1).max()) <= prior.JOIN_EPS,
                     "A boundary vertex differs from its raw marking")
                nodes = [output.objects["node"][n] for n in output.ways[way]]
                x, y = projected.transform([float(n.get("lon")) for n in nodes],
                                           [float(n.get("lat")) for n in nodes])
                need(np.linalg.norm(np.c_[x, y] - pts[:, :2] - origin[:2], axis=1).max() <= prior.COORD_EPS,
                     "Projected boundary differs from local XY")
                need(way_attrs["subtype"] == ("dashed" if way == common else "solid")
                     and way_attrs["lane_change"] == ("yes" if way == common else "no"),
                     "Marking semantics changed on reloading the fixture")
                trace.append({"lane": lane, "way": way, "source_mark": raw["idx"],
                              "subtype": way_attrs["subtype"]})

    graph = {i: {p for o, p in fixture_edges | lane_change if o == i} for i in selected}
    cases = [(a[0], a[1], True), (b[0], b[1], True), (a[0], b[1], True),
             (b[0], a[1], True), (b[1], a[0], False), (a[1], a[0], False)]
    checks = []
    for start, goal, expected in cases:
        route = route_path(graph, start, goal)
        need(bool(route) == expected, f"Unexpected route result for {start} to {goal}")
        checks.append({"start": start, "goal": goal, "expected_route": expected, "route": route})
    for start, end in removed:
        inside = end if end in replaced else start
        external = start if end in replaced else end
        need((start, end) not in edges and route_path(graph, inside, external) is None,
             "Fixture routes to an external baseline lanelet")
    need(len(lane_change) == 4, "Bidirectional changes are missing on one of the two sections")
    waypoints = [a[0], b[0], b[1], a[1]]
    legs = [route_path(graph, start, end) for start, end in zip(waypoints, waypoints[1:])]
    need(all(path is not None and len(path) == 2 for path in legs),
         "Change, follow, and return waypoint route is incomplete")
    checks.append({"start": waypoints[0], "goal": waypoints[-1], "via": waypoints[1:-1],
                   "expected_route": True, "route": [waypoints[0], *(path[-1] for path in legs)]})
    reg = prior.baseline_summary(output, original_route)
    return {"offline_xml_load": "PASS", "offline_id_routing": "PASS", "autoware_lanelet2_runtime": "UNAVAILABLE",
            "route_cases": checks, "following_edges": sorted(fixture_edges),
            "lane_change_edges": sorted(lane_change), "isolated_external_baseline_edges": sorted(removed),
            "unchanged_external_following_edges": len(original_edges) - len(removed),
            "baseline_fixture_edges_preserved": sum(e["shared_both_end_nodes"] for e in reg["fixture_route_edges"]),
            "regulatory_elements_preserved": reg["regulatory_elements"],
            "regulatory_member_roles_preserved": reg["regulatory_member_roles"],
            "boundary_trace": trace}


class Pcd:
    def __init__(self, expected):
        self.cached = {}
        self.hashes = {}
        self.directory = prior.MAP / "pointcloud_map.pcd"
        meta = prior.MAP / "pointcloud_map_metadata.yaml"
        need(sha(meta) == expected["metadata_sha256"], "PCD metadata differs from validated INT92L input")
        entries = prior.load_yaml(meta)
        self.step = (entries.pop("x_resolution"), entries.pop("y_resolution"))
        need(self.step == (20, 20), "Unexpected tile step")
        self.cells = {tuple(origin): name for name, origin in entries.items()}
        need(len(self.cells) == len(entries), "Duplicate PCD origins")

    def tile(self, cell):
        if cell not in self.cells:
            return None
        if cell not in self.cached:
            name = self.cells[cell]
            data = (self.directory / name).read_bytes()
            head, payload = data.split(b"DATA binary\n", 1)
            hdr = dict(line.split(maxsplit=1) for line in head.decode("ascii").splitlines()
                       if not line.startswith("#"))
            need([hdr[key] for key in ("FIELDS", "SIZE", "TYPE", "COUNT")] ==
                 ["x y z intensity", "4 4 4 4", "F F F F", "1 1 1 1"], "Unexpected PCD encoding")
            count = int(hdr["POINTS"])
            need(len(payload) == count * 16 and count == int(hdr["WIDTH"]) * int(hdr["HEIGHT"])
                 and count > 0, "PCD count differs from metadata")
            cloud = np.frombuffer(payload, dtype="<f4").reshape(-1, 4)
            need(np.isfinite(cloud).all() and bool((cloud[:, :2].min(axis=0) >= np.array(cell) - 0.0001).all())
                 and bool((cloud[:, :2].max(axis=0) <= np.array(cell) + self.step + 0.0001).all()),
                 "Actual point coordinates lie outside the tile cell")
            self.cached[cell] = cloud[:, :3]
            self.hashes[name] = hashlib.sha256(data).hexdigest()
        return self.cached[cell]

    def ground(self, point):
        xy = point[:2]
        central = tuple((np.floor(xy / self.step) * self.step).astype(int))
        low, high = np.floor((xy - GROUND_RADIUS) / self.step), np.floor((xy + GROUND_RADIUS) / self.step)
        selected = []
        for ix in range(int(low[0]), int(high[0]) + 1):
            for iy in range(int(low[1]), int(high[1]) + 1):
                tile = self.tile((20 * ix, 20 * iy))
                if tile is not None:
                    selected.extend(tile[np.sum((tile[:, :2] - xy) ** 2, axis=1) <= GROUND_RADIUS**2, 2])
        if len(selected) < GROUND_MIN_RETURNS:
            return central in self.cells, len(selected), None
        low_z = np.quantile(selected, 0.20)
        surface = [z for z in selected if abs(z - low_z) <= GROUND_BAND]
        return central in self.cells, len(selected), float(np.median(surface)) if len(surface) >= GROUND_MIN_RETURNS else None


def ground_series(cloud, coords, xy_delta, dz):
    found = []
    details = []
    for point in coords:
        query = point.copy()
        query[:2] += xy_delta
        tile, local_returns, ground = cloud.ground(query)
        details.append({"xy": query[:2].tolist(), "tile": tile, "nearby_returns": local_returns,
                        "ground_proxy_z_m": ground, "vector_z_m": float(point[2])})
        if ground is not None:
            found.append([ground, ground - point[2], ground - (point[2] - dz)])
    found = np.array(found).reshape(-1, 3)
    return {"samples": len(coords), "tile_cell_hits": sum(r["tile"] for r in details),
            "nearby_xy_return_hits": sum(r["nearby_returns"] > 0 for r in details),
            "ground_proxy_hits": len(found), "ground_proxy_z_m": prior.stats(found[:, 0]),
            "ground_minus_unmodified_vector_z_m": prior.stats(found[:, 1]),
            "ground_minus_historical_vector_z_m": prior.stats(found[:, 2]),
            "abs_ground_minus_historical_vector_z_m": prior.stats(np.abs(found[:, 2])),
            "historical_z_residual_within_0_5_m": int(np.count_nonzero(np.abs(found[:, 2]) <= 0.5)),
            "samples_detail": details}


def one_meter(points):
    length = float(prior.stations(points)[-1])
    return prior.sample(points, np.linspace(0, length, math.ceil(length) + 1))


def pcd_evidence(audit, rows, links, info, offset):
    legacy = prior.read(LEGACY_GLOBAL)
    old_origin = np.asarray(legacy["local_origin_in_global"], dtype=float)
    new_origin = np.asarray(info["local_origin_in_global"], dtype=float)
    need(np.allclose(new_origin[:2] - old_origin[:2], offset[:2], rtol=0, atol=prior.COORD_EPS),
         "Archived legacy origin differs from the converter's XY offset")
    cloud = Pcd(audit["pcd"])
    results = {}
    for row in rows:
        pts = np.vstack([one_meter(prior.xyz(links[row[k]])) for k in ("source", "destination")])
        results[row["source"]] = {
            "native_vector_xyz": ground_series(cloud, pts, [0, 0], 0),
            "documented_legacy_xy_origin_diagnostic_only": ground_series(cloud, pts, offset[:2], -offset[2]),
        }
    legacy_xml = ET.parse(REFERENCE_VARIANT).getroot()
    nodes = {node.get("id"): node for node in legacy_xml.findall("node")}
    explicit = {member.get("ref") for rel in legacy_xml.findall("relation") for member in rel.findall("member")
                if member.get("role") == "centerline"}
    if not explicit:
        raise ValueError("Legacy comparison has no explicit centers")
    variant_xyz = []
    for way in legacy_xml.findall("way"):
        if way.get("id") in explicit:
            points = [prior.tags(nodes[n.get("ref")]) for n in way.findall("nd")]
            variant_xyz.append(one_meter(np.array([[float(p[k]) for k in ("local_x", "local_y", "ele")]
                                                   for p in points])))
    legacy_control = ground_series(cloud, np.vstack(variant_xyz), [0, 0], 0)
    return {"int92l_verified_payload_bounds_xyz": audit["pcd"]["bounds_xyz"],
            "int92l_verified_tiles": audit["pcd"]["tiles"], "int92l_verified_points": audit["pcd"]["points"],
            "metadata_fields": ["x_resolution", "y_resolution", "tile filename to XY origin"],
            "metadata_has_crs_or_height_datum": False, "pcd_header_viewpoint_establishes_world_datum": False,
            "tile_files_sampled_and_checked": cloud.hashes,
            "int76_projector": prior.load_yaml(prior.MAP / "map_projector_info.yaml"),
            "int76_and_mgeo_2025_origin": new_origin.tolist(),
            "legacy_mgeo_declared_origin": old_origin.tolist(), "legacy_mgeo_origin_file": str(LEGACY_GLOBAL),
            "legacy_mgeo_xy_translation_from_native": offset[:2].tolist(),
            "legacy_mgeo_z_origin_minus_converter_dz_m": float(old_origin[2] + offset[2]),
            "legacy_dz_is_unverified_fit": audit["coordinate_audit"]["legacy_height_fit"],
            "ground_proxy_sampling": {"station_step_max_m": 1, "xy_radius_m": GROUND_RADIUS,
                                      "minimum_returns": GROUND_MIN_RETURNS, "lower_quantile": 0.20,
                                      "height_band_about_quantile_m": GROUND_BAND},
            "legacy_explicit_centerline_variant": {"file": REFERENCE_VARIANT.name,
                                                   "comparison": legacy_control},
            "candidate_ground_comparisons": results,
            "verified_registered_pcd_in_int76_frame": False, "applied_coordinate_correction": False}


def run():
    audit = prior.read(PRIOR / "verification.json")
    need(sha(prior.ORIGINAL) == audit["source_osm_sha256"], "INT76 differs from the vetted OSM")
    _, offset, _, info, origin, crs = prior.inputs()
    links, marks = prior.records("link"), prior.records("lane_boundary")
    chosen = ["A2256W000304", "A2256W000420"]
    rows = sorted((r for r in audit["candidates"] if r["source"] in chosen),
                  key=lambda r: chosen.index(r["source"]))
    need([r["destination"] for r in rows] == ["A2256W000307", "A2256W000430"], "Unexpected fixture pairs")
    need(all(r["forward_allowed_mgeo"] and r["reverse_allowed_mgeo"] and r["same_direction"]
             and r["boundary_verified"] and not r["junction_evidence"]
             and any(s["geometry_screen"] for s in r["broken_runs"]) for r in rows),
         "INT92L did not validate the selected raw candidate geometry")
    root = ET.parse(prior.ORIGINAL).getroot()
    baseline = prior.Osm(ET.parse(prior.ORIGINAL).getroot())
    route = list(map(str, prior.read(prior.FIXTURE)["expected_lanelets"]))
    report = {"status": "PARTIAL", "control": "CONTROL_BLOCKED", "driving_permitted": False,
              "source_osm_sha256": sha(prior.ORIGINAL), "pcd": pcd_evidence(audit, rows, links, info, offset),
              "int92l_candidate_evidence": {
                  row["source"]: {
                      "destination": row["destination"],
                      "broken_runs": row["broken_runs"], "width_stats_m": row["width_stats_m"],
                      "full_map_raw_seam": seam_report(baseline, row, candidate_geometry(row, links, marks)[2]),
                  } for row in rows},
              "map": None, "runtime": {
                  "mode": "offline XML load and ID graph (no ROS or DDS)",
                  "native_lanelet2": "unavailable on host",
                  "docker": "socket access denied",
                  "package_recovery": "packages.ros.org DNS unavailable"},
              }
    row = rows[0]
    try:
        changes = fixture(root, baseline, row, links, marks, origin, crs, route)
        ET.indent(root)
        # Serialize to a temporary path inside the workspace. Publish only after an independent reread.
        with tempfile.TemporaryDirectory(prefix=".vector_", dir=OUT) as stage:
            candidate = Path(stage) / STEM
            ET.ElementTree(root).write(candidate, encoding="utf-8", xml_declaration=True)
            checks = verify_vector(candidate, baseline, changes, row, route, origin, crs, marks)
            target = OUT / STEM
            try:
                os.link(candidate, target)
            except FileExistsError:
                need(sha(candidate) == sha(target), "Output map exists with a different hash")
        projection = prior.MAP / "map_projector_info.yaml"
        local_projection = OUT / projection.name
        if local_projection.exists():
            need(sha(local_projection) == sha(projection), "Output projector differs from INT76 Local projector")
        else:
            prior.atomic_write(local_projection, lambda fp: fp.write(projection.read_bytes()), new_only=True)
        report.update(map=STEM, map_sha256=sha(target), projector=local_projection.name,
                      projector_sha256=sha(local_projection), generated_fixture=changes, checks=checks)
    except (ValueError, KeyError, OSError) as err:
        report["map_error"] = str(err)
    return report


def main():
    try:
        report = run()
    except (ValueError, KeyError, OSError) as err:
        report = {"status": "FAIL", "control": "CONTROL_BLOCKED", "driving_permitted": False, "error": str(err)}
    prior.atomic_write(OUT / "verification.json", lambda fp: fp.write(
        (json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n").encode()
    ))
    print(f'{report["status"]} | OSM={report.get("map")} | {report.get("map_error", report.get("error", ""))}')
    return 2 if report["status"] == "PARTIAL" else 1


if __name__ == "__main__":
    sys.exit(main())
