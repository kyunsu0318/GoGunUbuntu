"""Compare native XYZ and heading against the unmodified K-City centerlines."""
import math
import xml.etree.ElementTree as ET


class Centerlines:
    def __init__(self, osm):
        root = ET.parse(osm).getroot()
        centers = {member.get("ref"): relation.get("id")
                   for relation in root.findall("relation")
                   for member in relation.findall("member") if member.get("role") == "centerline"}
        all_nodes = {node.get("id"): node for node in root.findall("node")}
        self.segments = []
        for way in root.findall("way"):
            lane = centers.get(way.get("id"))
            if lane is None:
                continue
            points = []
            for ref in way.findall("nd"):
                tags = {tag.get("k"): tag.get("v") for tag in all_nodes[ref.get("ref")].findall("tag")}
                points.append(tuple(float(tags[k]) for k in ("local_x", "local_y", "ele")))
            for a, b in zip(points, points[1:]):
                dx, dy = b[0]-a[0], b[1]-a[1]
                norm = dx*dx + dy*dy
                if norm > 1e-10:
                    self.segments.append((lane, *a, dx, dy, b[2]-a[2], norm, math.atan2(dy, dx)))

    def nearest(self, pose):
        x, y, z, yaw = pose
        best = (math.inf, "", 0.0, 0.0)
        for lane, ax, ay, az, dx, dy, dz, norm, heading in self.segments:
            u = max(0.0, min(1.0, ((x-ax)*dx + (y-ay)*dy)/norm))
            distance = (x-ax-u*dx)**2 + (y-ay-u*dy)**2
            if distance < best[0]:
                dh = math.atan2(math.sin(yaw-heading), math.cos(yaw-heading))
                best = distance, lane, z-(az+u*dz), math.degrees(dh)
        if not math.isfinite(best[0]):
            raise RuntimeError("K-City centerlines unavailable")
        return {"lanelet": best[1], "xy_to_center_m": math.sqrt(best[0]),
                "z_minus_center_m": best[2], "heading_delta_deg": best[3]}
