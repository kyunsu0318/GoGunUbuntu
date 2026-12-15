import json
import math
import xml.etree.ElementTree as ET

from pathlib import Path
from collections import defaultdict, Counter
from shapely.geometry import LineString
from pyproj import Transformer

BASE = Path.home()/"morai_ws/tools/kcity_city"

SRC = BASE/"kcity2025_NATIVE_REVIEW_ONLY.osm"

data = json.loads(
    (BASE/"kcity2025_signal_lanelet_candidates.json")
    .read_text()
)

MGeo = Path(data["source_map"])

def records(name):
    d = json.loads(
        (MGeo/name).read_text(encoding="utf-8-sig")
    )
    if isinstance(d,list):
        return d
    return next(v for v in d.values()
                if isinstance(v,list))

signals = {
    str(r["idx"]):r
    for r in records("traffic_light_set.json")
}

links = {
    str(r["idx"]):r
    for r in records("link_set.json")
}

root = ET.parse(SRC).getroot()

def tags(e):
    return {
        t.get("k"):t.get("v")
        for t in e.findall("tag")
    }

nodes = {}

for n in root.findall("node"):
    t = tags(n)
    nodes[n.get("id")] = (
        float(t["local_x"]),
        float(t["local_y"]),
        float(t["ele"])
    )

ways = {
    w.get("id"):[
        nodes[n.get("ref")]
        for n in w.findall("nd")
    ]
    for w in root.findall("way")
}

lanes = {
    tags(r)["source_link"]:r
    for r in root.findall("relation")
    if tags(r).get("type")=="lanelet"
}

uid = max(
    int(e.get("id"))
    for e in root if e.get("id")
)

def new_id():
    global uid
    uid += 1
    return str(uid)

def tag(e,k,v):
    ET.SubElement(e,"tag",k=k,v=str(v))

projection = Transformer.from_crs(
    "EPSG:32652","EPSG:4326",
    always_xy=True
)

def make_way(points,attributes):

    ids = []

    for x,y,z in points:

        nid = new_id()

        lon,lat = projection.transform(
            x+302595,y+4124145
        )

        n = ET.SubElement(
            root,"node",
            id=nid,
            lat=f"{lat:.10f}",
            lon=f"{lon:.10f}",
            visible="true"
        )

        tag(n,"local_x",x)
        tag(n,"local_y",y)
        tag(n,"ele",z)

        ids.append(nid)

    wid = new_id()

    w = ET.SubElement(
        root,"way",id=wid,visible="true"
    )

    for nid in ids:
        ET.SubElement(w,"nd",ref=nid)

    for k,v in attributes.items():
        tag(w,k,v)

    return wid

groups = defaultdict(list)

for a in data["associations"]:
    groups[a["approach_link"]].append(a)

print("===== BUILD TRAFFIC REGULATORY MAP =====")

summary = Counter()
mapping = []
review = []
stop_cache = {}
direction_proposals = defaultdict(set)

for lid,rows in groups.items():

    candidates = [
        r for r in rows
        if r["status"]=="REGULATORY_CANDIDATE"
    ]

    if not candidates:
        continue

    def reject(reason):
        summary[reason] += 1
        review.append({
            "approach":lid,
            "reason":reason
        })

    # A shared approach must not receive
    # contradictory traffic-light associations.
    if len(candidates)!=len(rows):
        reject("INCOMPLETE_MOVEMENT_ASSOCIATION")
        continue

    pairs = {
        (
            r["live_valid_signals"][0],
            r["stop_markings"][0]["id"]
        )
        for r in candidates
    }

    if len(pairs)!=1:
        reject("CONFLICTING_SIGNAL_ASSOCIATION")
        continue

    sid,stop_id = next(iter(pairs))

    signal = signals[sid]

    successors = {
        r["successor_link"]
        for r in candidates
    }

    linked = {
        str(x.get("idx")) if isinstance(x,dict)
        else str(x)
        for x in signal.get("link_id_list",[])
    }

    if lid not in linked and not successors<=linked:
        reject("SOURCE_LINK_ASSOCIATION_UNCLEAR")
        continue

    lane = lanes[lid]

    assert tags(lane).get("participant:vehicle")=="no"

    members = {
        m.get("role"):m.get("ref")
        for m in lane.findall("member")
        if m.get("type")=="way"
    }

    stop = candidates[0]["stop_markings"][0]["points"]

    line = LineString(stop)

    # Require the original stop marking to
    # reach the lane center and both boundaries.
    gaps = {
        side:line.distance(
            LineString(ways[members[side]])
        )
        for side in ["left","right","centerline"]
    }

    if max(gaps.values())>0.20:
        reject("STOP_LINE_GEOMETRY_MISMATCH")
        continue

    if min(
        abs(p[2]-links[lid]["points"][-1][2])
        for p in stop
    )>0.30:
        reject("STOP_LINE_HEIGHT_MISMATCH")
        continue

    # Preserve the original stop-line geometry.
    if stop_id not in stop_cache:

        stop_cache[stop_id] = make_way(
            stop,{
                "type":"stop_line",
                "source_marking":stop_id,
                "review_only":"yes"
            }
        )

    stop_way = stop_cache[stop_id]

    movement_data = {}

    for nxt in sorted(successors):

        raw = links[nxt]

        direction = str(
            raw.get("related_signal") or ""
        ).strip().lower()

        movement_data[nxt] = direction

        if direction in [
            "left","right","straight"
        ]:
            direction_proposals[nxt].add(direction)

    # Use source dimensions if provided.
    try:
        point = list(map(float,signal["point"]))
        width = float(signal["width"])
        height = float(signal["height"])

        if (
            len(point)!=3
            or not all(math.isfinite(x)
                       for x in point)
            or not math.isfinite(width)
            or not math.isfinite(height)
            or width<=0 or height<=0
        ):
            raise ValueError("invalid dimensions")

    except (KeyError,TypeError,ValueError):
        reject("SIGNAL_DIMENSIONS_UNAVAILABLE")
        continue

    points = links[lid]["points"]

    end = points[-1]

    previous = next(
        (p for p in reversed(points[:-1])
         if math.dist(p[:2],end[:2])>=0.5),
        points[0]
    )

    dx = end[0]-previous[0]
    dy = end[1]-previous[1]

    norm = math.hypot(dx,dy)

    if norm<1e-6:
        reject("SIGNAL_ORIENTATION_UNCLEAR")
        continue

    nx,ny = -dy/norm,dx/norm

    x,y,z = point

    # REVIEW ONLY:
    # approximate housing orientation and base
    # from approach tangent and source dimensions.
    z -= height/2

    light_way = make_way([
        (x+nx*width/2,y+ny*width/2,z),
        (x-nx*width/2,y-ny*width/2,z)
    ],{
        "type":"traffic_light",
        "height":height,
        "source_signal":sid,
        "geometry_estimated":"yes",
        "review_only":"yes"
    })

    rid = new_id()

    reg = ET.SubElement(
        root,"relation",
        id=rid,visible="true"
    )

    ET.SubElement(
        reg,"member",
        type="way",ref=stop_way,
        role="ref_line"
    )

    ET.SubElement(
        reg,"member",
        type="way",ref=light_way,
        role="refers"
    )

    tag(reg,"type","regulatory_element")
    tag(reg,"subtype","traffic_light")
    tag(reg,"source_signal",sid)
    tag(reg,"review_only","yes")

    ET.SubElement(
        lane,"member",
        type="relation",
        ref=rid,
        role="regulatory_element"
    )

    mapping.append({
        "approach_link":lid,
        "lanelet_id":lane.get("id"),
        "traffic_light_group_id":int(rid),
        "morai_signal_id":sid,
        "stop_line_id":stop_way,
        "successor_movements":movement_data,
        "housing_geometry_estimated":True,
        "verified":False
    })

    summary["REGULATORY_ELEMENT_CREATED"]+=1

    print(
        "CREATED:",
        lid,"SIGNAL:",sid,
        "GROUP:",rid,
        "MOVEMENTS:",movement_data
    )

turn_tags = 0

for lid,values in direction_proposals.items():

    if lid not in lanes or len(values)!=1:
        continue

    r = lanes[lid]
    direction = next(iter(values))

    if "turn_direction" not in tags(r):
        tag(r,"turn_direction",direction)
        turn_tags+=1

# Keep every driving lane disabled.
for r in lanes.values():
    assert tags(r).get("participant:vehicle")=="no"

# Put member references before tags.
for r in root.findall("relation"):
    r[:] = r.findall("member")+r.findall("tag")

root[:] = (
    root.findall("MetaInfo")
    +root.findall("node")
    +root.findall("way")
    +root.findall("relation")
)

target = BASE/"kcity2025_REGULATORY_REVIEW_ONLY.osm"

ET.ElementTree(root).write(
    target,
    encoding="utf-8",
    xml_declaration=True
)

report = BASE/"kcity2025_regulatory_mapping.json"

report.write_text(json.dumps({
    "drive_authorized":False,
    "candidate_only":True,
    "summary":dict(summary),
    "turn_direction_tags":turn_tags,
    "mapping":mapping,
    "review":review
},indent=2))

print("\n===== SOURCE SIGNAL SAMPLE =====")

for sid in ["C1256W000078","C1256W000051"]:
    print(json.dumps(signals[sid],ensure_ascii=False))

print("\n===== REGULATORY MAP SUMMARY =====")
print("TOTAL LANELETS:",len(lanes))
print("STOP LINES CREATED:",len(stop_cache))
print("REGULATORY ELEMENTS:",len(mapping))
print("TURN DIRECTION TAGS:",turn_tags)

for k,v in summary.items():
    print(k+":",v)

print("NEW MAP:",target)
print("MAPPING REPORT:",report)
print("ACTIVE MAP UNCHANGED")
print("DRIVING AUTHORIZED: NO")
print("===== DONE =====")
