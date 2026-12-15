import json
import csv
import math
import bisect
import time
import xml.etree.ElementTree as ET

from pathlib import Path
from collections import defaultdict, Counter, deque
from shapely.geometry import Point, LineString, Polygon
from shapely.ops import substring
from pyproj import Transformer

OUT = Path.home()/"morai_ws/tools/kcity_city"

candidate = json.loads(
    (OUT.parent/"kcity_loop/kcity_loop_candidate.json").read_text()
)

geometry = json.loads(
    (OUT.parent/"kcity_loop/kcity_loop_geometry.json").read_text()
)

BASE = Path(candidate["source_map"])

DX = 135.058
DY = 1509.463

DZ = geometry["height_offset_candidate"]["median_offset"]

ANCHOR = "A2256W000748"

def load(name):
    data = json.loads(
        (BASE/name).read_text(encoding="utf-8-sig")
    )

    if isinstance(data,list):
        return data

    for value in data.values():
        if isinstance(value,list):
            return value

    raise RuntimeError(name)

def refs(value):
    if not value:
        return []

    if isinstance(value,list):
        return [
            str(v.get("idx")) if isinstance(v,dict)
            else str(v) for v in value
        ]

    return [str(value)]

def xyz(points):
    return [
        (
            float(p[0])+DX,
            float(p[1])+DY,
            float(p[2])-DZ
        )
        for p in points
    ]

raw_links = load("link_set.json")
raw_nodes = load("node_set.json")
raw_bounds = load("lane_boundary_set.json")
signals = load("traffic_light_set.json")

nodes = {
    str(n["idx"]):n for n in raw_nodes
}

bounds = {
    str(b["idx"]):LineString(xyz(b["points"]))
    for b in raw_bounds
    if len(b.get("points",[]))>=2
}

links = {}
incoming = defaultdict(list)
outgoing = defaultdict(list)

print("===== BUILD ENTIRE CITY NETWORK =====")

for raw in raw_links:

    if (
        raw.get("lazy_init") is True
        or raw.get("is_lane_change_link") is True
    ):
        continue

    lid = str(raw["idx"])
    a = str(raw.get("from_node_idx"))
    b = str(raw.get("to_node_idx"))

    if a not in nodes or b not in nodes:
        continue

    if len(raw.get("points",[]))<2:
        continue

    line = LineString(xyz(raw["points"]))

    if line.length<=0:
        continue

    links[lid] = {
        "raw":raw,
        "from":a,
        "to":b,
        "line":line
    }

    outgoing[a].append(lid)
    incoming[b].append(lid)

print("SOURCE LINKS:",len(raw_links))
print("GENERAL ROAD LINKS:",len(links))
print("SOURCE BOUNDARIES:",len(bounds))
print("SOURCE SIGNALS:",len(signals))

for lid,d in links.items():

    d["next"] = [
        n for n in outgoing[d["to"]]
        if n!=lid
    ]

    d["prev"] = [
        n for n in incoming[d["from"]]
        if n!=lid
    ]

def reachable(start,direction):

    seen = {start}
    queue = deque([start])

    while queue:

        lid = queue.popleft()

        for nxt in links[lid][direction]:

            if nxt not in seen:
                seen.add(nxt)
                queue.append(nxt)

    return seen

assert ANCHOR in links

forward = reachable(ANCHOR,"next")
reverse = reachable(ANCHOR,"prev")

roundtrip = forward & reverse

print("REACHABLE FROM ERP42 LINK:",len(forward))
print("CAN RETURN TO ERP42 LINK:",len(roundtrip))

print("\n===== SAMPLE ACTUAL LANE BOUNDARIES =====")

def tangent(line,s):

    a = line.interpolate(max(0,s-0.5))
    b = line.interpolate(min(line.length,s+0.5))

    yaw = math.atan2(b.y-a.y,b.x-a.x)

    return -math.sin(yaw),math.cos(yaw)

def point_hits(g):

    if g.is_empty:
        return []

    if g.geom_type=="Point":
        return [g]

    if hasattr(g,"geoms"):
        return [
            p for child in g.geoms
            for p in point_hits(child)
        ]

    return []

for index,(lid,d) in enumerate(links.items(),1):

    line = d["line"]

    count = max(2,math.ceil(line.length))

    samples = []

    for j in range(count+1):

        s = line.length*j/count

        p = line.interpolate(s)
        x,y,z = p.coords[0]

        nx,ny = tangent(line,s)

        cross = LineString([
            (x-6*nx,y-6*ny),
            (x+6*nx,y+6*ny)
        ])

        item = {
            "s":s,
            "center":(x,y,z),
            "normal":(nx,ny)
        }

        for side,sign in [
            ("left",1),("right",-1)
        ]:

            widths = []

            for bid in refs(
                d["raw"].get("lane_mark_"+side)
            ):

                if bid not in bounds:
                    continue

                for q in point_hits(
                    bounds[bid].intersection(cross)
                ):

                    w = sign*(
                        (q.x-x)*nx+(q.y-y)*ny
                    )

                    if 0.75<=w<=5.0:
                        widths.append(w)

            item[side] = min(widths) if widths else None

            item[side+"_source"] = (
                "source" if widths else "missing"
            )

        samples.append(item)

    d["samples"] = samples

    if index%50==0:
        print("SAMPLED:",index,"/",len(links))

print("\n===== RECOVER CONNECTED BOUNDARY ENDPOINTS =====")

def endpoint_width(lid,side,end):

    samples = links[lid]["samples"]

    ordered = reversed(samples) if end else iter(samples)

    target = samples[-1]["s"] if end else 0.0

    for p in ordered:

        if abs(p["s"]-target)>3.0:
            break

        if p[side] is not None:
            return p[side]

    return None

# First-pass estimates are kept separate from
# the source boundary measurements.

pending = []

for lid,d in links.items():

    for side in ["left","right"]:

        for end in [False,True]:

            sample = d["samples"][-1 if end else 0]

            if sample[side] is not None:
                continue

            neighbors = d["next" if end else "prev"]

            values = []

            for nid in neighbors:

                nd = links[nid]

                endpoint = nd["samples"][0 if end else -1]

                if math.dist(
                    endpoint["center"][:2],
                    sample["center"][:2]
                )>0.25:
                    continue

                dot = sum(
                    a*b for a,b in zip(
                        endpoint["normal"],
                        sample["normal"]
                    )
                )

                if dot<math.cos(math.radians(25)):
                    continue

                w = endpoint_width(
                    nid,side,not end
                )

                if w is not None:
                    values.append(w)

            if values and max(values)-min(values)<=0.25:

                pending.append((
                    sample,side,
                    sum(values)/len(values)
                ))

for sample,side,width in pending:

    sample[side] = width
    sample[side+"_source"] = "neighbor_estimate"

print("RECOVERED ENDPOINTS:",len(pending))

print("\n===== CONSTRUCT REVIEW GEOMETRY =====")

reports = []
ready = {}

for lid,d in links.items():

    samples = d["samples"]

    missing_original = sum(
        p[side+"_source"]!="source"
        for p in samples
        for side in ["left","right"]
    )

    for side in ["left","right"]:

        known = [
            (p["s"],p[side])
            for p in samples
            if p[side] is not None
        ]

        stations = [s for s,w in known]

        for p in samples:

            if p[side] is not None:
                continue

            if len(known)<2:
                continue

            k = bisect.bisect_right(stations,p["s"])

            if k==0 or k==len(known):
                continue

            a,wa = known[k-1]
            b,wb = known[k]

            # Do not fill large unsupported gaps.

            if b-a>40:
                continue

            ratio = (p["s"]-a)/(b-a)

            p[side] = wa+(wb-wa)*ratio
            p[side+"_source"] = "interpolated"

    unresolved = sum(
        p[side] is None
        for p in samples
        for side in ["left","right"]
    )

    report = {
        "link_id":lid,
        "length_m":round(d["line"].length,3),
        "reachable":lid in forward,
        "roundtrip":lid in roundtrip,
        "source_missing_samples":missing_original,
        "unresolved_samples":unresolved,
        "status":""
    }

    if unresolved:

        report["status"] = "CENTERLINE_ONLY"
        reports.append(report)
        continue

    for p in samples:

        x,y,z = p["center"]
        nx,ny = p["normal"]

        for side,sign in [
            ("left",1),("right",-1)
        ]:

            w = p[side]

            p[side+"_point"] = (
                x+sign*w*nx,
                y+sign*w*ny,
                z
            )

    ready[lid] = samples
    reports.append(report)

print("LANELET GEOMETRY CANDIDATES:",len(ready))

print("\n===== CONNECT SHARED BOUNDARY NODES =====")

pools = defaultdict(list)

for lid,samples in ready.items():

    d = links[lid]

    for end in [False,True]:

        p = samples[-1 if end else 0]

        node = d["to" if end else "from"]

        for side in ["left","right"]:

            key = (node,side)
            pt = p[side+"_point"]

            match = []

            for q,normal in pools[key]:

                dot = sum(
                    a*b for a,b in zip(
                        normal,p["normal"]
                    )
                )

                if (
                    math.dist(pt,q)<=0.15
                    and dot>=math.cos(math.radians(25))
                ):
                    match.append(q)

            if len(match)==1:

                p[side+"_point"] = match[0]

            else:

                pools[key].append((pt,p["normal"]))

print("\n===== VALIDATE AND EXPORT OSM =====")

root = ET.Element(
    "osm",
    version="0.6",
    generator="KCity-FullCity-Review"
)

ET.SubElement(
    root,"MetaInfo",
    format_version="1",
    map_version="0.1"
)

projection = Transformer.from_crs(
    "EPSG:32652",
    "EPSG:4326",
    always_xy=True
)

uid = 5000000
node_cache = {}

def new_id():
    global uid
    uid+=1
    return str(uid)

def tag(obj,k,v):
    ET.SubElement(obj,"tag",k=k,v=str(v))

def osm_node(point,key=None):

    if key is not None and key in node_cache:
        return node_cache[key]

    x,y,z = point

    lon,lat = projection.transform(
        x+302459.942,
        y+4122635.537
    )

    nid = new_id()

    n = ET.SubElement(
        root,"node",
        id=nid,
        lat=f"{lat:.10f}",
        lon=f"{lon:.10f}",
        visible="true"
    )

    tag(n,"local_x",f"{x:.9f}")
    tag(n,"local_y",f"{y:.9f}")
    tag(n,"ele",f"{z:.9f}")

    if key is not None:
        node_cache[key] = nid

    return nid

def make_way(lid,role,points):

    wid = new_id()

    way = ET.SubElement(
        root,"way",id=wid,visible="true"
    )

    for j,p in enumerate(points):

        key = None

        if j==0 or j==len(points)-1:

            source_node = links[lid][
                "from" if j==0 else "to"
            ]

            key = (
                source_node,role,
                tuple(round(v,8) for v in p)
            )

        ET.SubElement(
            way,"nd",ref=osm_node(p,key)
        )

    tag(way,"type","virtual")
    tag(way,"review_role",role)

    return wid

relations = {}
report_map = {
    r["link_id"]:r for r in reports
}

for lid,d in links.items():

    r = report_map[lid]

    if lid not in ready:

        make_way(
            lid,"centerline_only",
            list(d["line"].coords)
        )

        continue

    samples = ready[lid]

    left = [p["left_point"] for p in samples]
    right = [p["right_point"] for p in samples]
    center = [p["center"] for p in samples]

    polygon = Polygon(
        [p[:2] for p in left]
        +[p[:2] for p in reversed(right)]
    )

    line = LineString([p[:2] for p in center])

    valid = (
        polygon.is_valid
        and polygon.area>0
        and line.is_simple
        and polygon.buffer(0.001).covers(line)
    )

    if not valid:

        r["status"] = "INVALID_GEOMETRY"

        make_way(lid,"centerline_only",center)

        continue

    ways = {
        role:make_way(lid,role,points)
        for role,points in [
            ("left",left),
            ("right",right),
            ("centerline",center)
        ]
    }

    rid = new_id()
    relations[lid] = rid

    rel = ET.SubElement(
        root,"relation",id=rid,visible="true"
    )

    for role,wid in ways.items():

        ET.SubElement(
            rel,"member",
            type="way",ref=wid,role=role
        )

    tag(rel,"type","lanelet")
    tag(rel,"subtype","road")
    tag(rel,"one_way","yes")

    # Review-only: no vehicle operation.

    tag(rel,"participant:vehicle","no")
    tag(rel,"review_only","yes")
    tag(rel,"source_link",lid)

    tag(
        rel,"source_speed_limit",
        d["raw"].get("max_speed",0)
    )

    r["status"] = (
        "ESTIMATED_BOUNDARY"
        if r["source_missing_samples"]
        else "SOURCE_BOUNDARY_SAMPLED"
    )

    r["lanelet_id"] = rid

# Keep all nodes before ways and relations.

root[:] = (
    root.findall("MetaInfo")
    +root.findall("node")
    +root.findall("way")
    +root.findall("relation")
)

stamp = time.time_ns()

osm = OUT/f"kcity_full_REVIEW_ONLY_{stamp}.osm"

ET.indent(root)

ET.ElementTree(root).write(
    osm,
    encoding="utf-8",
    xml_declaration=True
)

print("\n===== SAVE COMPLETE CITY ROUTING GRAPH =====")

signal_by_link = defaultdict(list)

for signal in signals:

    for lid in refs(signal.get("link_id_list")):

        if lid in links:

            signal_by_link[lid].append({
                "id":signal.get("idx"),
                "type":signal.get("type")
            })

graph = {}

for lid,d in links.items():

    graph[lid] = {
        "from_node":d["from"],
        "to_node":d["to"],
        "next":d["next"],
        "previous":d["prev"],
        "centerline":list(d["line"].coords),
        "length_m":d["line"].length,
        "source_speed":d["raw"].get("max_speed"),
        "left_lane_change_candidate":
            d["raw"].get("left_lane_change_dst_link_idx"),
        "right_lane_change_candidate":
            d["raw"].get("right_lane_change_dst_link_idx"),
        "signals":signal_by_link[lid],
        "stop_line_node":
            nodes[d["to"]].get("on_stop_line"),
        "lanelet_id":relations.get(lid),
        "geometry_status":report_map[lid]["status"]
    }

graph_path = OUT/f"city_graph_{stamp}.json"

graph_path.write_text(json.dumps({
    "candidate_only":True,
    "drive_authorized":False,
    "anchor":ANCHOR,
    "links":graph
},ensure_ascii=False,indent=2))

report_path = OUT/f"city_review_{stamp}.csv"

with report_path.open("w",newline="") as f:

    fields = sorted({
        k for r in reports for k in r
    })

    writer = csv.DictWriter(f,fieldnames=fields)

    writer.writeheader()
    writer.writerows(reports)

print("\n===== CREATE FULL CITY PREVIEW =====")

all_points = [
    p for d in links.values()
    for p in d["line"].coords
]

xmin = min(p[0] for p in all_points)
xmax = max(p[0] for p in all_points)
ymin = min(p[1] for p in all_points)
ymax = max(p[1] for p in all_points)

W,H = 1400,1100

scale = min(
    (W-100)/(xmax-xmin),
    (H-150)/(ymax-ymin)
)

def screen(p):
    return (
        50+(p[0]-xmin)*scale,
        H-50-(p[1]-ymin)*scale
    )

svg = [
    f'<svg xmlns="http://www.w3.org/2000/svg" '
    f'width="{W}" height="{H}">',
    '<rect width="100%" height="100%" fill="#111827"/>'
]

colors = {
    "SOURCE_BOUNDARY_SAMPLED":"#22c55e",
    "ESTIMATED_BOUNDARY":"#eab308",
    "CENTERLINE_ONLY":"#ef4444",
    "INVALID_GEOMETRY":"#ef4444"
}

for lid,d in links.items():

    coords = " ".join(
        f"{x:.2f},{y:.2f}"
        for x,y in map(screen,d["line"].coords)
    )

    color = colors[report_map[lid]["status"]]

    svg.append(
        f'<polyline points="{coords}" '
        f'fill="none" stroke="{color}" '
        'stroke-width="1.6"/>'
    )

x,y = screen((34.4579773,1137.2198486))

svg.append(
    f'<circle cx="{x}" cy="{y}" r="6" '
    'fill="#38bdf8" stroke="white"/>'
)

svg.append(
    '<text x="20" y="25" fill="white" '
    'font-size="20">K-City Full Road Network</text>'
)

for i,(color,label) in enumerate([
    ("#22c55e","Source boundary sampled"),
    ("#eab308","Estimated boundary"),
    ("#ef4444","Unresolved geometry"),
    ("#38bdf8","ERP42 last known position")
]):

    svg.append(
        f'<text x="20" y="{48+i*19}" '
        f'fill="{color}" font-size="14">'
        f'{label}</text>'
    )

svg.append("</svg>")

preview = OUT/"city_full_preview.svg"
preview.write_text("\n".join(svg))

print("\n===== CITY BUILD SUMMARY =====")

counts = Counter(r["status"] for r in reports)

for key,value in counts.items():
    print(key+":",value)

print("GENERAL ROAD LINKS:",len(links))
print("EXPORTED LANELETS:",len(relations))
print("REACHABLE FROM ERP42:",len(forward))
print("ROUNDTRIP REACHABLE:",len(roundtrip))

print("OSM:",osm)
print("GRAPH:",graph_path)
print("REPORT:",report_path)
print("PREVIEW:",preview)

print("TRAFFIC REGULATIONS: NOT CONVERTED")
print("DRIVING AUTHORIZED: NO")
print("ACTIVE MAP UNCHANGED")
print("VEHICLE UNCHANGED")
print("===== DONE =====")
