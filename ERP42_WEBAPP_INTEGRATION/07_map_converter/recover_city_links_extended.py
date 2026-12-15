import json
import math
import time
import xml.etree.ElementTree as ET

from pathlib import Path
from collections import deque, Counter
from shapely.geometry import LineString, Polygon
from pyproj import Transformer

BASE = Path.home()/"morai_ws/tools/kcity_city"

SRC = BASE/"kcity_city_FRONTIER_REVIEW_ONLY_1797100122357646173.osm"
GRAPH = BASE/"city_graph_frontier_1797100122357646173.json"

data = json.loads(GRAPH.read_text())
graph = data["links"]
anchor = data["anchor"]

root = ET.parse(SRC).getroot()

def tags(e):
    return {
        t.attrib["k"]:t.attrib["v"]
        for t in e.findall("tag")
    }

nodes = {}

for n in root.findall("node"):
    t = tags(n)

    nodes[n.attrib["id"]] = (
        float(t["local_x"]),
        float(t["local_y"]),
        float(t["ele"])
    )

ways = {
    w.attrib["id"]:[
        n.attrib["ref"]
        for n in w.findall("nd")
    ]
    for w in root.findall("way")
}

lanes = {}

for r in root.findall("relation"):

    t = tags(r)

    if t.get("type")!="lanelet":
        continue

    lanes[t["source_link"]] = {
        m.attrib["role"]:ways[m.attrib["ref"]]
        for m in r.findall("member")
        if m.attrib["type"]=="way"
    }

original = set(lanes)

def coverage():

    adjacency = {}

    for lid,a in lanes.items():

        adjacency[lid] = []

        for nxt in graph[lid]["next"]:

            if nxt not in lanes:
                continue

            b = lanes[nxt]

            if (
                a["left"][-1]==b["left"][0]
                and a["right"][-1]==b["right"][0]
            ):
                adjacency[lid].append(nxt)

    reverse = {lid:[] for lid in lanes}

    for lid,targets in adjacency.items():
        for target in targets:
            reverse[target].append(lid)

    def reach(g):

        if anchor not in g:
            return set()

        seen = {anchor}
        q = deque([anchor])

        while q:

            for nxt in g[q.popleft()]:

                if nxt not in seen:
                    seen.add(nxt)
                    q.append(nxt)

        return seen

    forward = reach(adjacency)
    backward = reach(reverse)

    return {
        "connections":sum(map(len,adjacency.values())),
        "reachable":len(forward),
        "roundtrip":len(forward & backward)
    }

before = coverage()

print("===== BEFORE RECOVERY =====")
print("LANELETS:",len(lanes))
print("SHARED NODE COVERAGE:",before)

uid = max(
    int(e.attrib["id"])
    for e in root
    if "id" in e.attrib
)

def new_id():
    global uid
    uid+=1
    return str(uid)

def tag(e,k,v):
    ET.SubElement(e,"tag",k=k,v=str(v))

projection = Transformer.from_crs(
    "EPSG:32652","EPSG:4326",
    always_xy=True
)

def make_node(p):

    x,y,z = p
    nid = new_id()

    lon,lat = projection.transform(
        x+302459.942,
        y+4122635.537
    )

    n = ET.SubElement(
        root,"node",id=nid,
        lat=f"{lat:.10f}",
        lon=f"{lon:.10f}",
        visible="true"
    )

    tag(n,"local_x",f"{x:.9f}")
    tag(n,"local_y",f"{y:.9f}")
    tag(n,"ele",f"{z:.9f}")

    nodes[nid] = p

    return nid

def make_way(ids,role):

    wid = new_id()
    w = ET.SubElement(
        root,"way",id=wid,visible="true"
    )

    for nid in ids:
        ET.SubElement(w,"nd",ref=nid)

    tag(w,"type","virtual")
    tag(w,"review_role",role)

    return wid

def direction(line,s):

    a = line.interpolate(max(0,s-0.5))
    b = line.interpolate(min(line.length,s+0.5))

    yaw = math.atan2(b.y-a.y,b.x-a.x)

    return math.cos(yaw),math.sin(yaw)

def get_anchor(lid,line,end):

    s = line.length if end else 0.0

    p = line.interpolate(s)
    x,y,z = p.coords[0]

    tx,ty = direction(line,s)
    nx,ny = -ty,tx

    adjacent = graph[lid][
        "next" if end else "previous"
    ]

    choices = []

    for other in adjacent:

        # Only use anchors from the original draft.
        if other not in original:
            continue

        o = lanes[other]
        k = 0 if end else -1

        neighbor = LineString(
            graph[other]["centerline"]
        )

        ux,uy = direction(
            neighbor,
            0 if end else neighbor.length
        )

        if tx*ux+ty*uy < math.cos(math.radians(35)):
            continue

        ids = (
            o["left"][k],
            o["right"][k]
        )

        l,r = [nodes[i] for i in ids]

        wl = (l[0]-x)*nx+(l[1]-y)*ny
        wr = -((r[0]-x)*nx+(r[1]-y)*ny)

        if not (
            0.75<=wl<=5.0 and
            0.75<=wr<=5.0
        ):
            continue

        if any(
            abs((q[0]-x)*tx+(q[1]-y)*ty)>0.5
            or abs(q[2]-z)>0.3
            for q in [l,r]
        ):
            continue

        choices.append((ids,wl,wr,other))

    if not choices:
        return None

    # Reject ambiguous junction geometry.
    first = choices[0]

    for choice in choices[1:]:

        if any(
            math.dist(nodes[a],nodes[b])>0.25
            for a,b in zip(first[0],choice[0])
        ):
            return None

    return first


# Source boundary measurements for long roads.
import bisect

candidate = json.loads(
    (BASE.parent/"kcity_loop/kcity_loop_candidate.json")
    .read_text()
)

mgeo = Path(candidate["source_map"])

def records(name):
    obj = json.loads((mgeo/name).read_text(
        encoding="utf-8-sig"
    ))
    if isinstance(obj,list):
        return obj
    return next(
        v for v in obj.values()
        if isinstance(v,list)
    )

raw_links = {
    str(r["idx"]):r
    for r in records("link_set.json")
}

raw_boundaries = {
    str(r["idx"]):LineString([
        (p[0]+135.058,p[1]+1509.463)
        for p in r["points"]
    ])
    for r in records("lane_boundary_set.json")
    if len(r.get("points",[]))>=2
}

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

def measured_widths(lid,line,start,end,count):

    result = {}

    for side,sign,index in [
        ("left",1,1),("right",-1,2)
    ]:

        refs = raw_links[lid].get(
            "lane_mark_"+side
        ) or []

        if not isinstance(refs,list):
            refs = [refs]

        refs = [
            str(r.get("idx"))
            if isinstance(r,dict) else str(r)
            for r in refs
        ]

        boundaries = [
            raw_boundaries[r]
            for r in refs
            if r in raw_boundaries
        ]

        if not boundaries:
            return None

        widths = [None]*(count+1)

        for i in range(count+1):

            s = line.length*i/count
            p = line.interpolate(s)

            tx,ty = direction(line,s)
            nx,ny = -ty,tx

            cross = LineString([
                (p.x-5*nx,p.y-5*ny),
                (p.x+5*nx,p.y+5*ny)
            ])

            values = []

            for boundary in boundaries:

                for q in point_hits(
                    boundary.intersection(cross)
                ):

                    w = sign*(
                        (q.x-p.x)*nx+
                        (q.y-p.y)*ny
                    )

                    if 0.75<=w<=5:
                        values.append(w)

            if values:
                widths[i] = min(values)

        known = [
            i for i,w in enumerate(widths)
            if w is not None
        ]

        # Require extensive source boundary coverage.
        if len(known)/(count+1)<0.90:
            return None

        # Endpoints must agree with nearby measurements.
        if known[0]*line.length/count>3:
            return None

        if (count-known[-1])*line.length/count>3:
            return None

        if abs(widths[known[0]]-start[index])>0.25:
            return None

        if abs(widths[known[-1]]-end[index])>0.25:
            return None

        widths[0] = start[index]
        widths[-1] = end[index]

        known = [
            i for i,w in enumerate(widths)
            if w is not None
        ]

        for a,b in zip(known,known[1:]):

            if b-a<=1:
                continue

            gap = (b-a)*line.length/count

            if gap>5:
                return None

            for j in range(a+1,b):

                f = (j-a)/(b-a)

                widths[j] = (
                    widths[a]*(1-f)+widths[b]*f
                )

        result[side] = widths

    return result


recovered = []
remaining = Counter()

print("\n===== RECOVER MISSING CONNECTORS =====")

for lid,g in graph.items():

    if lid in lanes:
        continue

    line = LineString(g["centerline"])

    # Long unsupported boundaries are not invented.
    if not 0<line.length:
        remaining["LONG_OR_EMPTY_LINK"]+=1
        continue

    start = get_anchor(lid,line,False)
    end = get_anchor(lid,line,True)

    if start is None or end is None:
        remaining["NO_UNAMBIGUOUS_ANCHORS"]+=1
        continue


    count = max(2,math.ceil(line.length))

    measured = None

    if line.length>40:

        measured = measured_widths(
            lid,line,start,end,count
        )

        if measured is None:
            remaining["INSUFFICIENT_SOURCE_BOUNDARY"]+=1
            continue


    left = [nodes[start[0][0]]]
    right = [nodes[start[0][1]]]
    center = [line.coords[0]]

    for i in range(1,count):

        f = i/count
        s = line.length*f

        x,y,z = line.interpolate(s).coords[0]

        tx,ty = direction(line,s)
        nx,ny = -ty,tx


        if measured is not None:
            wl = measured["left"][i]
            wr = measured["right"][i]
        else:
            wl = start[1]*(1-f)+end[1]*f
            wr = start[2]*(1-f)+end[2]*f


        left.append(
            (x+wl*nx,y+wl*ny,z)
        )

        right.append(
            (x-wr*nx,y-wr*ny,z)
        )

        center.append((x,y,z))

    left.append(nodes[end[0][0]])
    right.append(nodes[end[0][1]])
    center.append(line.coords[-1])

    poly = Polygon(
        [p[:2] for p in left]
        +[p[:2] for p in reversed(right)]
    )

    centerline = LineString(
        [p[:2] for p in center]
    )

    if not (
        poly.is_valid
        and poly.area>0
        and centerline.is_simple
        and poly.buffer(0.001).covers(centerline)
    ):
        remaining["GEOMETRY_ERROR"]+=1
        continue

    ids = {
        "left":[start[0][0]]+
            [make_node(p) for p in left[1:-1]]+
            [end[0][0]],

        "right":[start[0][1]]+
            [make_node(p) for p in right[1:-1]]+
            [end[0][1]],

        "centerline":[make_node(p) for p in center]
    }

    members = {
        role:make_way(nids,role)
        for role,nids in ids.items()
    }

    rid = new_id()

    r = ET.SubElement(
        root,"relation",id=rid,visible="true"
    )

    for role,wid in members.items():
        ET.SubElement(
            r,"member",
            type="way",ref=wid,role=role
        )

    tag(r,"type","lanelet")
    tag(r,"subtype","road")
    tag(r,"one_way","yes")
    tag(r,"participant:vehicle","no")
    tag(r,"review_only","yes")
    tag(r,"source_link",lid)
    tag(r,"boundary_origin","estimated_connector")

    lanes[lid] = ids

    graph[lid]["lanelet_id"] = rid
    graph[lid]["geometry_status"] = "ESTIMATED_CONNECTOR"

    recovered.append(lid)

    print(
        "RECOVERED:",lid,
        "LENGTH:",round(line.length,2),
        "FROM:",start[3],
        "TO:",end[3]
    )


print("===== CHECK UNEXPECTED CONNECTIONS =====")

starts = {}

for lid,lane in lanes.items():

    key = (
        lane["left"][0],
        lane["right"][0]
    )

    starts.setdefault(key,[]).append(lid)

unexpected = []

for lid,lane in lanes.items():

    key = (
        lane["left"][-1],
        lane["right"][-1]
    )

    for target in starts.get(key,[]):

        if lid==target:
            continue

        if target not in graph[lid]["next"]:
            unexpected.append((lid,target))

print("UNEXPECTED CONNECTIONS:",len(unexpected))

assert not unexpected,unexpected[:20]


root[:] = (
    root.findall("MetaInfo")
    +root.findall("node")
    +root.findall("way")
    +root.findall("relation")
)

stamp = time.time_ns()

target = BASE/f"kcity_city_EXTENDED_REVIEW_ONLY_{stamp}.osm"

ET.indent(root)

ET.ElementTree(root).write(
    target,encoding="utf-8",
    xml_declaration=True
)

after = coverage()

data["candidate_only"] = True
data["drive_authorized"] = False
data["recovery_summary"] = {
    "before":before,
    "after":after,
    "recovered":recovered
}

graph_out = BASE/f"city_graph_extended_{stamp}.json"

graph_out.write_text(
    json.dumps(data,indent=2)
)

print("\n===== RECOVERY SUMMARY =====")
print("ORIGINAL LANELETS:",len(original))
print("NEW LANELETS:",len(recovered))
print("TOTAL LANELETS:",len(lanes))
print("REMAINING LINKS:",len(graph)-len(lanes))

for key,value in remaining.items():
    print(key+":",value)

print("BEFORE COVERAGE:",before)
print("AFTER COVERAGE:",after)
print("OSM:",target)
print("GRAPH:",graph_out)
print("DRIVING AUTHORIZED: NO")
print("ACTIVE MAP UNCHANGED")
print("VEHICLE UNCHANGED")
print("===== DONE =====")


print("\n===== HIGH PRIORITY CONNECTION GAPS =====")

priority = json.loads(
    (BASE/"city_routing_priority.json").read_text()
)

for item in priority["frontier"][:15]:

    a,b = item["from"],item["to"]

    if a not in lanes or b not in lanes:

        print(
            "MISSING:",a,"->",b,
            "LENGTH:",item["length_m"],
            "GAIN:",item["potential_gain"]
        )

        continue

    gaps = {}

    for side in ["left","right"]:

        x = lanes[a][side][-1]
        y = lanes[b][side][0]

        p,q = nodes[x],nodes[y]

        gaps[side+"_xy_m"] = round(
            math.dist(p[:2],q[:2]),4
        )

        gaps[side+"_z_m"] = round(
            abs(p[2]-q[2]),4
        )

        gaps[side+"_shared"] = x==y

    print(
        "JOIN:",a,"->",b,
        "GAIN:",item["potential_gain"],
        "GAPS:",gaps
    )
