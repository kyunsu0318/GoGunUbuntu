"""Sampled XY footprint checks on the observed planner paths."""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path


def attributes(element):
    return {tag.get("k"): tag.get("v") for tag in element.findall("tag")}


def map_geometry(path):
    root = ET.parse(path).getroot()
    nodes = {node.get("id"): attributes(node) for node in root.findall("node")}
    ways = {way.get("id"): [nd.get("ref") for nd in way.findall("nd")] for way in root.findall("way")}
    lanes = {r.get("id"): {m.get("role"): m.get("ref") for m in r.findall("member")}
             for r in root.findall("relation") if r.get("id") in ("3006520", "5112272", "5039556", "5112489")}

    def points(lane, role):
        return [tuple(float(nodes[nd][k]) for k in ("local_x", "local_y", "ele"))
                for nd in ways[lanes[lane][role]]]

    def joined(first, second, side):
        a, b = points(first, side), points(second, side)
        if a[-1] != b[0]:
            raise ValueError(f"Broken physical seam on {first}/{second} {side}")
        return a + b[1:]

    center = joined("3006520", "5112272", "centerline")
    source_left = joined("3006520", "5112272", "left")
    shared = joined("3006520", "5112272", "right")
    outer_right = joined("5039556", "5112489", "right")

    def polygon(left, right):
        return [(p[0], p[1]) for p in left + right[::-1]]

    return center, polygon(source_left, shared), polygon(source_left, outer_right)


def position_at(line, station):
    for a, b in zip(line, line[1:]):
        distance = math.hypot(b[0] - a[0], b[1] - a[1])
        if distance == 0:
            continue
        if station <= distance:
            t = station / distance
            values = [u + t * (v - u) for u, v in zip(a, b)]
            return dict(zip(("x", "y", "z", "yaw"),
                            values + [math.atan2(b[1] - a[1], b[0] - a[0])]))
        station -= distance
    raise ValueError("Fixture centerline shorter than requested station")


def yaw(pose):
    q = pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def xy_pose(pose):
    return pose.position.x, pose.position.y, yaw(pose)


def rectangle(pose, front, rear, half):
    x, y, hd = pose
    c, s = math.cos(hd), math.sin(hd)
    return [(x + c * longitudinal - s * lateral, y + s * longitudinal + c * lateral)
            for longitudinal, lateral in ((front, half), (-rear, half), (-rear, -half), (front, -half))]


def edges(poly):
    return zip(poly, poly[1:] + poly[:1])


def segment(p, a, b):
    x, y = b[0] - a[0], b[1] - a[1]
    norm = x * x + y * y
    if norm == 0:
        return math.dist(p, a), 0.0, 0.0
    dx, dy = p[0] - a[0], p[1] - a[1]
    t = min(1.0, max(0.0, (x * dx + y * dy) / norm))
    return math.hypot(dx - x * t, dy - y * t), (x * dy - y * dx) / math.sqrt(norm), t


def nearest(p, line):
    candidates = []
    station = 0.0
    for a, b in zip(line, line[1:]):
        span = math.dist(a, b)
        if span > 1e-9:
            distance, lateral, ratio = segment(p, a, b)
            candidates.append((distance, lateral, station + span * ratio))
        station += span
    return min(candidates, key=lambda e: e[0])


def inside(point, poly):
    x, y = point
    result = False
    for a, b in edges(poly):
        if (a[1] > y) != (b[1] > y):
            cross = a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1])
            result ^= x < cross
    return result


def crosses(a, b, c, d):
    def sign(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return sign(a, b, c) * sign(a, b, d) < 0 and sign(c, d, a) * sign(c, d, b) < 0


def contained(body, poly):
    return (all(inside(p, poly) for p in body)
            and not any(crosses(a, b, c, d) for a, b in edges(body) for c, d in edges(poly)))


def overlaps(a, b):
    for poly in (a, b):
        for p, q in edges(poly):
            axis = (p[1] - q[1], q[0] - p[0])
            aa = [x * axis[0] + y * axis[1] for x, y in a]
            bb = [x * axis[0] + y * axis[1] for x, y in b]
            if max(aa) < min(bb) or max(bb) < min(aa):
                return False
    return True


def gap(a, b):
    if overlaps(a, b):
        return 0.0
    return min(min(segment(p, u, v)[0] for p in a for u, v in edges(b)),
               min(segment(p, u, v)[0] for p in b for u, v in edges(a)))


def read_points(msg):
    samples = []
    for item in msg.points:
        p = item.point if hasattr(item, "point") else item
        pose = xy_pose(p.pose)
        velocity = float(p.longitudinal_velocity_mps)
        if not all(math.isfinite(v) for v in (*pose, velocity)):
            raise ValueError("Non-finite path pose or velocity")
        samples.append((*pose, velocity))
    return samples


def interpolate(samples):
    for a, b in zip(samples, samples[1:]):
        delta = math.remainder(b[2] - a[2], 2 * math.pi)
        count = max(1, math.ceil(math.dist(a[:2], b[:2]) / 0.20), math.ceil(abs(delta) / 0.05))
        for i in range(count):
            t = i / count
            yield (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t,
                   a[2] + delta * t, a[3] + (b[3] - a[3]) * t)
    yield samples[-1]


def evaluate(normal, final, candidates, obstacle_pose, track, vehicle, start):
    center, source, corridor = track
    baseline = read_points(normal)
    base_xy = [p[:2] for p in baseline]
    obstacle_center = xy_pose(obstacle_pose)
    obstacle = rectangle(obstacle_center, 2.0, 2.0, 0.9)
    reference = [p[:2] for p in center]
    obstacle_station = nearest(obstacle_center[:2], reference)[2]
    start_station = nearest((start["x"], start["y"]), reference)[2]
    total = sum(math.dist(a, b) for a, b in zip(reference, reference[1:]))

    def assess(msg):
        if msg is None:
            return None
        samples = read_points(msg)
        center_shifts = []
        checked = intrusion = collision = 0
        minimum_gap = math.inf
        farthest = -math.inf
        last_after = None
        for x, y, hd, speed in interpolate(samples):
            station = nearest((x, y), reference)[2]
            # Ignore only the historical path behind the synthetic ego start.
            if station < start_station - 0.2:
                continue
            body = rectangle((x, y, hd), vehicle["front"], vehicle["rear"], vehicle["half_width"])
            checked += 1
            farthest = max(farthest, station)
            fits = contained(body, corridor)
            intrusion += not fits
            if station > obstacle_station + 8:
                last_after = contained(body, source)
            if abs(station - obstacle_station) < 15:
                center_shifts.append(nearest((x, y), base_xy)[1])
            clearance = gap(body, obstacle)
            collision += clearance == 0
            minimum_gap = min(minimum_gap, clearance)
        return {"poses": len(samples), "scored_footprints": checked,
                "boundary_intrusions": intrusion, "obstacle_intersection_footprints": collision,
                "minimum_obstacle_clearance_m": minimum_gap if checked else None,
                "signed_lateral_from_normal_m": [min(center_shifts), max(center_shifts)] if center_shifts else None,
                "peak_abs_lateral_m": max(map(abs, center_shifts), default=None),
                "past_obstacle_m": farthest - obstacle_station if checked else None,
                "returned_to_source_footprint_after_obstacle": last_after,
                "last_path_speed_mps": samples[-1][3]}

    result = {"normal": assess(normal), "final": assess(final),
              "candidates": {name: assess(msg) for name, msg in candidates.items()},
              "scoring": {"kind": "sampled oriented footprint on physical vector corridor",
                          "max_sampling_m": 0.20, "max_yaw_step_rad": 0.05,
                          "vehicle": vehicle, "obstacle_xy": obstacle_center[:2],
                          "obstacle_station_m": obstacle_station, "fixture_length_m": total,
                          "normal_collision_is_against_the_later_obstacle_pose": True}}
    Path("geometry_report.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result
