"""Read the INT-7 maps and replay Hjb requests through the blocked offline adapter."""
import ast
import csv
import hashlib
import json
import math
import runpy
import xml.etree.ElementTree as ET
from collections import Counter

import numpy as np
import yaml

from adapter import offline_system
from city30_checks import LIVE, WORKSPACE
from offline_http import request_http

BUNDLE = WORKSPACE / "latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION"
MAP = BUNDLE / "01_map"


class UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        keys = [self.construct_object(key, deep=deep) for key, _ in node.value]
        if len(keys) != len(set(keys)):
            raise ValueError("Duplicate YAML key")
        return super().construct_mapping(node, deep=deep)


def load_yaml(path):
    return yaml.load(path.read_text(), Loader=UniqueLoader)


def tags(element):
    return {tag.get("k"): tag.get("v") for tag in element.findall("tag")}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def bbox(points):
    x, y = zip(*(p[:2] for p in points))
    return min(x), min(y), max(x), max(y)


def read_osm(path):
    root = ET.parse(path).getroot()
    nodes = {}
    ways = {}
    relations = {}
    for node in root.findall("node"):
        attr = tags(node)
        point = tuple(float(attr[key]) for key in ("local_x", "local_y", "ele"))
        if node.get("id") in nodes or not all(map(math.isfinite, point)):
            raise ValueError(f"Duplicate ID or invalid position in {path}")
        nodes[node.get("id")] = point
    for way in root.findall("way"):
        key = way.get("id")
        if key in ways:
            raise ValueError(f"Duplicate way ID {key} in {path}")
        ways[key] = [ref.get("ref") for ref in way.findall("nd")]
    for rel in root.findall("relation"):
        key = rel.get("id")
        if key in relations:
            raise ValueError(f"Duplicate relation ID {key} in {path}")
        relations[key] = [(m.get("type"), m.get("ref"), m.get("role")) for m in rel.findall("member")], tags(rel)

    known = {"node": nodes, "way": ways, "relation": relations}
    missing = [(wid, "node", ref) for wid, refs in ways.items() for ref in refs if ref not in nodes]
    missing.extend((rid, typ, ref) for rid, (members, _) in relations.items()
                   for typ, ref, _ in members if ref not in known.get(typ, {}))
    roads = []
    invalid = []
    for key, (members, attr) in relations.items():
        if attr.get("type") != "lanelet":
            continue
        parts = {role: ways[ref] for typ, ref, role in members if typ == "way" and ref in ways}
        if not all(len(parts.get(role, ())) >= 2 for role in ("left", "right")):
            invalid.append(key)
            continue
        left, right = ([nodes[ref] for ref in parts[role]] for role in ("left", "right"))
        # Reverse the right boundary only when its endpoints run opposite to the left.
        if math.dist(left[0], right[-1]) + math.dist(left[-1], right[0]) < math.dist(left[0], right[0]) + math.dist(left[-1], right[-1]):
            right.reverse()
        polygon = left + right[::-1]
        center = [nodes[ref] for ref in parts.get("centerline", ())]
        roads.append((key, attr, polygon, bbox(polygon), center))
    stopping = Counter(f"{k}={v}" for typ in known for e in root.findall(typ) for k, v in tags(e).items()
                       if any(word in f"{k}={v}" for word in ("parking", "no_stopping", "shoulder", "pull_over", "stop_line")))
    return {
        "sha256": sha(path), "generator": root.get("generator"), "metadata": root.find("MetaInfo").attrib,
        "counts": {key: len(value) for key, value in known.items()}, "bounds_xy": bbox(nodes.values()),
        "z_range": [min(p[2] for p in nodes.values()), max(p[2] for p in nodes.values())],
        "dangling_references": missing, "invalid_lanelet_sides": invalid,
        "lanelets": len(roads), "vehicle_allow": sum(a.get("participant:vehicle") == "yes" for _, a, *_ in roads),
        "vehicle_disallow": sum(a.get("participant:vehicle") == "no" for _, a, *_ in roads),
        "centerlines": sum(bool(center) for *_, center in roads), "stopping_related_tags": dict(stopping),
    }, roads, nodes, ways, relations


def nearest_segment(xy, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    length2 = vx * vx + vy * vy
    t = 0 if length2 == 0 else min(1.0, max(0.0, ((xy[0] - a[0]) * vx + (xy[1] - a[1]) * vy) / length2))
    return math.hypot(a[0] + vx * t - xy[0], a[1] + vy * t - xy[1]), a[2] + (b[2] - a[2]) * t


def inside(xy, polygon):
    x, y = xy
    found = False
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        if nearest_segment(xy, a, b)[0] < 1e-7:
            return True
        if (a[1] > y) != (b[1] > y) and x < a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
            found = not found
    return found


def geometry(point, roads):
    xy = point[:2]
    lanelets = []
    allow = []
    closed = []
    best = (math.inf, None, None)
    for key, attrs, polygon, limits, _ in roads:
        dx = max(limits[0] - xy[0], xy[0] - limits[2], 0)
        dy = max(limits[1] - xy[1], xy[1] - limits[3], 0)
        bound = math.hypot(dx, dy)
        if bound == 0 and inside(xy, polygon):
            lanelets.append(key)
            if attrs.get("participant:vehicle") == "yes":
                allow.append(key)
            if attrs.get("participant:vehicle") == "no":
                closed.append(key)
        if bound <= best[0]:
            d, z = min(nearest_segment(xy, a, b) for a, b in zip(polygon, polygon[1:] + polygon[:1]))
            if d < best[0]:
                best = (d, z, key)
    return {"inside_lanelets": lanelets, "inside_vehicle_allowed": allow, "inside_vehicle_disallowed": closed,
            "nearest_polygon_edge_m": round(best[0], 3), "nearest_lanelet_id": best[2],
            "edge_z_minus_csv_z": None if len(point) == 2 else round(best[1] - point[2], 3)}


def audit_pcd(query):
    metadata = load_yaml(MAP / "pointcloud_map_metadata.yaml")
    size_x, size_y = metadata.pop("x_resolution"), metadata.pop("y_resolution")
    tiles = {path.name: path for path in (MAP / "pointcloud_map.pcd").glob("*.pcd")}
    if (size_x, size_y) != (20, 20) or set(tiles) != set(metadata):
        raise ValueError("Tile metadata and files differ")
    if len({tuple(xy) for xy in metadata.values()}) != len(metadata):
        raise ValueError("Duplicate metadata cell")
    totals = 0
    extents = [np.full(3, np.inf), np.full(3, -np.inf)]
    hashes = {}
    nearest = {}
    for name, path in sorted(tiles.items()):
        x, y = metadata[name]
        if name != f"kcity_0605_{x}_{y}.pcd" or x % size_x or y % size_y:
            raise ValueError(f"Unexpected metadata coordinates {name}")
        raw = path.read_bytes()
        hashes[name] = hashlib.sha256(raw).hexdigest()
        header, payload = raw.split(b"DATA binary\n", maxsplit=1)
        fields = dict(line.split(maxsplit=1) for line in header.decode().splitlines() if not line.startswith("#"))
        if (fields["FIELDS"], fields["SIZE"], fields["TYPE"], fields["COUNT"]) != (
                "x y z intensity", "4 4 4 4", "F F F F", "1 1 1 1"):
            raise ValueError(f"Unexpected PCD format {name}")
        count = int(fields["POINTS"])
        if len(payload) != 16 * count or count != int(fields["WIDTH"]) * int(fields["HEIGHT"]) or count == 0:
            raise ValueError(f"Invalid binary length {name}")
        cloud = np.frombuffer(payload, dtype="<f4").reshape(-1, 4)
        if not np.isfinite(cloud).all():
            raise ValueError(f"Nonfinite PCD samples {name}")
        lo, hi = cloud.min(axis=0), cloud.max(axis=0)
        if lo[0] < x - 0.0001 or hi[0] > x + size_x + 0.0001 or lo[1] < y - 0.0001 or hi[1] > y + size_y + 0.0001:
            raise ValueError(f"PCD outside metadata cell {name}")
        extents[0] = np.minimum(extents[0], lo[:3])
        extents[1] = np.maximum(extents[1], hi[:3])
        for index, point in query.items():
            if x <= point[0] < x + size_x and y <= point[1] < y + size_y:
                d2 = (cloud[:, 0] - point[0]) ** 2 + (cloud[:, 1] - point[1]) ** 2
                pick = int(d2.argmin())
                nearest[index] = {"tile": name, "nearest_xy_m_in_tile": round(math.sqrt(float(d2[pick])), 3),
                                  "nearest_z": round(float(cloud[pick, 2]), 3)}
        totals += count
    return ({"tiles": len(tiles), "points": totals, "bounds_xyz": [v.tolist() for v in extents],
             "metadata_sha256": sha(MAP / "pointcloud_map_metadata.yaml"), "tile_sha256": hashes}, nearest)


def main():
    if load_yaml(MAP / "map_projector_info.yaml") != {"projector_type": "Local"}:
        raise ValueError("Audit expects supplied Local projector")
    maps = {path.name: read_osm(path) for path in sorted(MAP.glob("*.osm"))}
    assert all(not row[0]["dangling_references"] and not row[0]["invalid_lanelet_sides"] for row in maps.values())
    first, second = [value for key, value in maps.items() if "centerline" in key]
    changed = [key for key in first[2] if first[2][key] != second[2][key]]
    assert first[3:] == second[3:] and first[2].keys() == second[2].keys()

    web = runpy.run_path(str(LIVE / "kcity.py"))
    with (LIVE / "path.csv").open(newline="") as stream:
        path = [tuple(float(row[k]) for k in ("x", "y", "z")) for row in csv.DictReader(stream)]
    indexes = [web["INDEX"][xy] for xy in web["STOPS"]]
    source = BUNDLE / "06_execution/city30_autoware_continuous_destination.py"
    dest = next(ast.literal_eval(node.value) for node in ast.parse(source.read_bytes()).body
                if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "DESTINATION" for t in node.targets))
    pcd, local_tiles = audit_pcd({**{i: path[i] for i in (0, *indexes)}, "city30": dest})
    rows = []
    with offline_system() as (web_peer, mock):
        for i in (0, *indexes):
            point = path[i]
            nx, ny, _ = path[i + 1]
            body = {"x": point[0], "y": point[1], "yaw": math.atan2(ny - point[1], nx - point[0]),
                    "frame_id": "map", "dispatch": True}
            status, response = request_http(web_peer, "POST", "/goal", body)
            assert status == 409 and response["error"] == "coordinate_identity_unverified" and not response["queued"]
            rows.append({"csv_index": i, "raw_xyz": point, "map_geometry": {k: geometry(point, v[1]) for k, v in maps.items()},
                         "pcd": local_tiles.get(i), "approved_stop": False,
                         "adapter_status": status, "adapter_message": response["error"]})
        assert not mock.calls
    print(json.dumps({
        "projector": "Local", "projector_sha256": sha(MAP / "map_projector_info.yaml"),
        "maps": {k: v[0] for k, v in maps.items()},
        "centerline_v2": {"changed_nodes": changed, "max_xyz_delta_m": max(math.dist(first[2][k], second[2][k]) for k in changed),
                          "same_ways_relations": True},
        "pcd": pcd, "city30_goal": {"xy": dest, "maps": {k: geometry(dest, v[1]) for k, v in maps.items()}, "pcd": local_tiles.get("city30")},
        "csv_sha256": sha(LIVE / "path.csv"), "rows": rows, "mock_route_calls": 0, "real_route_blocked": True,
    }, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
