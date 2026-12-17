"""Make a separate synthetic road with a physically modeled shoulder."""
from pathlib import Path
import json
import sys
import xml.etree.ElementTree as ET

import numpy as np
from pyproj import CRS, Transformer
from shapely.geometry import Polygon

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "int92l.CmuLyvfs"))
import generate_test_map as prior

CRS_UTM = CRS.from_epsg(32652)
ORIGIN = np.array([302595.0, 4124145.0, 0.0])
LANES = [[3006520, 5112272], [5039556, 5112489]]
SHARED = [5111389, 5111979]
A, B = "synthetic_source", "synthetic_neighbor"
Z = 0.0


def tags(element, values):
    for key, value in values.items():
        ET.SubElement(element, "tag", k=key, v=str(value))


def build():
    root = ET.Element("osm", version="0.6", generator="INT92R synthetic algorithm fixture")
    ET.SubElement(root, "MetaInfo", format_version="1", map_version="1.0")
    transformer = Transformer.from_crs(CRS_UTM, 4326, always_xy=True)
    counter = 8000000

    def new_id():
        nonlocal counter
        counter += 1
        return str(counter)

    def points(y, start, end):
        return np.array([(x, y, Z) for x in np.linspace(start, end, 5)])

    def way(coords, attrs, start_id=None):
        item = ET.SubElement(root, "way", id=new_id(), visible="true")
        ids = []
        for i, (x, y, z) in enumerate(coords):
            if i == 0 and start_id is not None:
                ids.append(start_id)
                continue
            lon, lat = transformer.transform(x + ORIGIN[0], y + ORIGIN[1])
            elem = ET.SubElement(root, "node", id=new_id(), lat=f"{lat:.10f}", lon=f"{lon:.10f}",
                                 visible="true")
            tags(elem, {"local_x": x, "local_y": y, "ele": z})
            ids.append(elem.get("id"))
        for ref in ids:
            ET.SubElement(item, "nd", ref=ref)
        tags(item, attrs)
        return item.get("id"), ids[-1]

    def lane(id_, link, ways, subtype="road"):
        rel = ET.SubElement(root, "relation", id=str(id_), visible="true")
        for role, reference in zip(("left", "right", "centerline"), ways):
            ET.SubElement(rel, "member", type="way", ref=reference, role=role)
        tags(rel, {"type": "lanelet", "subtype": subtype, "one_way": "yes",
                   "participant:vehicle": "yes" if subtype == "road" else "no",
                   "speed_limit": "30 km/h", "review_only": "yes", "source_link": link})
        return rel

    def mark(name, shape):
        return {"idx": name, "lane_shape": [shape], "lane_color": ["white"], "lane_type": [503],
                "lane_type_offset": [0.0], "lane_width": 0.15, "pass_restr": ""}

    edge_y = (1.75, -1.75, -5.25)
    raw = [mark("SYNTH_INNER_SHOULDER_SOLID", "solid"), mark("SYNTH_SHARED_DASHED", "broken"),
           mark("SYNTH_RIGHT_SOLID", "solid")]
    edge_ways = [way(points(y, 0, 220), prior.mark_tags(m, i == 1, True))[0]
                 for i, (y, m) in enumerate(zip(edge_y, raw))]
    links = {A: {"points": points(0.0, 0, 220).tolist()},
             B: {"points": points(-3.5, 0, 220).tolist()}}
    for index, (id_, name) in enumerate(zip((LANES[0][0], LANES[1][0]), (A, B))):
        lane(id_, name, (*edge_ways[index:index+2], way(prior.xyz(links[name]), {})[0]))
    groups = [[(lo, hi, m, points(y, lo, hi)) for lo, hi in ((0, 110), (110, 220))]
              for y, m in zip(edge_y, raw)]
    built = prior.generate(root, {"source": A, "destination": B, "side": "right"},
                           groups, links, ORIGIN, CRS_UTM, [])
    # Keep the geometry checker lane IDs. All synthetic IDs are local to this separate map.
    remap = {}
    for old, new in zip(built["pairs"], LANES):
        remap.update(zip(old, map(str, new)))
    remap.update(zip(built["shared_ways"], map(str, SHARED)))
    for element in root:
        if element.get("id") in remap:
            element.set("id", remap[element.get("id")])
        for member in element.findall("member"):
            ref = member.get("ref")
            if ref in remap:
                member.set("ref", remap[ref])
    # The shoulder is real geometry in this synthetic map. Main-lane routing cannot
    # cross its shared solid boundary and the shoulder is closed to through traffic.
    model = prior.Osm(root)
    counter = max(int(id_) for objects in model.objects.values() for id_ in objects)
    shoulder_previous = None
    for i, (lo, hi) in enumerate(((0, 110), (110, 220))):
        shoulder_left, shoulder_previous = way(points(4.5, lo, hi),
                                              {"type": "road_border", "lane_change": "no"}, shoulder_previous)
        shoulder_center, _ = way(points(3.125, lo, hi), {"type": "virtual"})
        lane(5300001 + i, f"synthetic_shoulder_{i}", (shoulder_left,
             model.members[str(LANES[0][i])]["left"], shoulder_center), "road_shoulder")

    # Remove unused seed ways/nodes after generation, retaining the serialized lane boundaries.
    used_ways = {m.get("ref") for r in root.findall("relation") for m in r.findall("member")}
    for item in root.findall("way"):
        if item.get("id") not in used_ways:
            root.remove(item)
    used_nodes = {n.get("ref") for w in root.findall("way") for n in w.findall("nd")}
    for item in root.findall("node"):
        if item.get("id") not in used_nodes:
            root.remove(item)
    root[:] = root.findall("MetaInfo") + root.findall("node") + root.findall("way") + root.findall("relation")
    return root


def validate(root):
    osm = prior.Osm(root)
    assert len(osm.lanes) == 6
    assert osm.edges() == {(str(a), str(b)) for a, b in LANES + [[5300001, 5300002]]}
    for i in range(2):
        source, target, shoulder = (osm.members[str(id_)] for id_ in
                                    (LANES[0][i], LANES[1][i], 5300001 + i))
        assert source["right"] == target["left"] == str(SHARED[i])
        assert source["left"] == shoulder["right"]
        assert prior.tags(osm.objects["way"][source["left"]])["subtype"] == "solid"
        assert prior.tags(osm.objects["way"][source["right"]])["subtype"] == "dashed"
    # CAR is 4 x 1.8 m with 0.1 m envelope. Its centroid is on the shoulder and its
    # envelope partly occupies the source lane, calling for real clearance.
    envelope = Polygon([(52.9, 1.02), (57.1, 1.02), (57.1, 3.02), (52.9, 3.02)])
    roadway = Polygon([(0, -5.25), (220, -5.25), (220, 4.5), (0, 4.5)])
    source = Polygon([(0, -1.75), (220, -1.75), (220, 1.75), (0, 1.75)])
    assert roadway.contains(envelope)
    assert source.intersection(envelope).area > 0
    return {"classification_expected": "CAR parked on mapped synthetic shoulder",
            "shoulder_width_m": 2.75, "lanes_width_m": [3.5, 3.5],
            "obstacle_pose": {"x": 55.0, "y": 2.02, "z": 0.75, "yaw": 0.0},
            "obstacle_envelope_overlap_source_m2": source.intersection(envelope).area,
            "raw_source_link_tags_are_synthetic": True,
            "longitudinal_edges": sorted(osm.edges()), "shared_dashed": SHARED}


if __name__ == "__main__":
    root = build()
    ET.indent(root)
    path = HERE / "synthetic.osm"
    data = ET.tostring(root, encoding="utf-8", xml_declaration=True)
    checked = validate(ET.fromstring(data))
    prior.atomic_write(path, lambda file: file.write(data))
    (HERE / "synthetic_geometry.json").write_text(json.dumps(checked, indent=2) + "\n")
