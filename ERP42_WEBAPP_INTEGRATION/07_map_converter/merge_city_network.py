import json
import math
import time
import copy
import xml.etree.ElementTree as ET

from pathlib import Path
from collections import defaultdict, deque
from shapely.geometry import Polygon, LineString

BASE = Path.home()/"morai_ws/tools"
OUT = BASE/"kcity_city"

CITY = OUT/"kcity_city_RECOVERED_REVIEW_ONLY_1797099706674328003.osm"

LOOP = BASE/"kcity_loop/kcity_loop_REVIEW_ONLY_1797098615352731398.osm"

GRAPH = OUT/"city_graph_recovered_1797099706674328003.json"

data = json.loads(GRAPH.read_text())
graph = data["links"]
anchor = data["anchor"]

root = ET.parse(CITY).getroot()
loop = ET.parse(LOOP).getroot()

def tags(e):
    return {
        t.attrib["k"]:t.attrib["v"]
        for t in e.findall("tag")
    }

def relations(r):
    return {
        tags(e)["source_link"]:e
        for e in r.findall("relation")
        if tags(e).get("type")=="lanelet"
    }

city_rel = relations(root)
loop_rel = relations(loop)

print("===== MERGE CITY AND LOOP MAP =====")
print("ANCHOR:",anchor)
print("ANCHOR IN CITY:",anchor in city_rel)
print("ANCHOR IN LOOP:",anchor in loop_rel)

assert anchor in loop_rel
assert set(loop_rel)<=set(graph)

removed_ways = set()

for lid in loop_rel:

    if lid not in city_rel:
        continue

    r = city_rel[lid]

    removed_ways.update(
        m.attrib["ref"]
        for m in r.findall("member")
        if m.attrib["type"]=="way"
    )

    root.remove(r)

used = {
    m.attrib["ref"]
    for r in root.findall("relation")
    for m in r.findall("member")
    if m.attrib["type"]=="way"
}

for w in list(root.findall("way")):

    if (
        w.attrib["id"] in removed_ways
        and w.attrib["id"] not in used
    ):
        root.remove(w)

existing_ids = {
    e.attrib["id"]
    for e in root
    if "id" in e.attrib
}

protected = set()

for e in loop:

    if e.tag not in ["node","way","relation"]:
        continue

    assert e.attrib["id"] not in existing_ids

    root.append(copy.deepcopy(e))
    existing_ids.add(e.attrib["id"])

    if e.tag=="node":
        protected.add(e.attrib["id"])

rels = relations(root)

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

lanes = {
    lid:{
        m.attrib["role"]:ways[m.attrib["ref"]]
        for m in r.findall("member")
        if m.attrib["type"]=="way"
    }
    for lid,r in rels.items()
}

print("CITY LANELETS BEFORE:",len(city_rel))
print("LOOP LANELETS:",len(loop_rel))
print("NEW UNIQUE LANELETS:",len(rels)-len(city_rel))
print("MERGED LANELETS:",len(rels))

# Preserve the previously constructed loop geometry.
parent = {}

def resolve(n):
    while n in parent:
        n = parent[n]
    return n

def ends(lid,end):

    k = -1 if end else 0

    return tuple(
        resolve(lanes[lid][side][k])
        for side in ["left","right"]
    )

def topology():

    starts = defaultdict(list)

    for lid in lanes:
        starts[ends(lid,False)].append(lid)

    adj = {lid:[] for lid in lanes}
    rev = {lid:[] for lid in lanes}

    unexpected = []

    for lid in lanes:

        for target in starts[ends(lid,True)]:

            if lid==target:
                continue

            if target not in graph[lid]["next"]:
                unexpected.append((lid,target))
                continue

            adj[lid].append(target)
            rev[target].append(lid)

    def reach(g):

        seen = {anchor}
        q = deque([anchor])

        while q:

            for nxt in g[q.popleft()]:

                if nxt not in seen:
                    seen.add(nxt)
                    q.append(nxt)

        return seen

    f = reach(adj)
    r = reach(rev)

    result = {
        "connections":sum(map(len,adj.values())),
        "reachable":len(f),
        "roundtrip":len(f&r),
        "unexpected_connections":len(unexpected)
    }

    return result,f,adj,unexpected

before,_,_,_ = topology()

print("\n===== BEFORE CONNECTION REPAIR =====")
print(before)

# Track all affected lanelets before merging nodes.
owners = defaultdict(set)
groups = {}

for lid,lane in lanes.items():

    for side in ["left","right"]:

        for n in [lane[side][0],lane[side][-1]]:
            owners[n].add(lid)
            groups.setdefault(n,{n})

def valid(lid):

    lane = lanes[lid]

    def xy(role):
        return [
            nodes[resolve(n)][:2]
            for n in lane[role]
        ]

    l = xy("left")
    r = xy("right")
    c = LineString(xy("centerline"))
    p = Polygon(l+r[::-1])

    return (
        p.is_valid
        and p.area>0
        and c.is_simple
        and p.buffer(0.001).covers(c)
    )

MAX_SHIFT = 0.25

def attempt_merge(a,b):

    source = ends(a,True)
    target = ends(b,False)

    if source==target:
        return False

    changes = []
    affected = set()

    for x,y in zip(source,target):

        if x==y:
            continue

        # Never move the existing loop boundary nodes.
        if x in protected and y in protected:
            return False

        if x in protected:
            old,new = y,x
        else:
            old,new = x,y

        if any(
            math.dist(nodes[n],nodes[new])>MAX_SHIFT
            for n in groups.get(old,{old})
        ):
            return False

        affected.update(owners[old])
        affected.update(owners[new])

        changes.append((old,new))

    if not changes:
        return False

    for old,new in changes:
        parent[old] = new

    if not all(valid(lid) for lid in affected):

        for old,new in changes:
            del parent[old]

        return False

    for old,new in changes:

        owners[new].update(owners[old])

        groups.setdefault(new,{new}).update(
            groups.get(old,{old})
        )

    return True

print("\n===== REPAIR CITY CONNECTIONS =====")

repairs = 0

for iteration in range(3):

    count = 0

    for lid in lanes:

        for nxt in graph[lid]["next"]:

            if nxt not in lanes:
                continue

            if attempt_merge(lid,nxt):
                count += 1

    repairs += count

    result,_,_,_ = topology()

    print(
        "PASS:",iteration+1,
        "REPAIRED:",count,
        "COVERAGE:",result
    )

    if count==0:
        break

print("\n===== FINAL GEOMETRY VALIDATION =====")

invalid = [
    lid for lid in lanes
    if not valid(lid)
]

print("INVALID GEOMETRY:",len(invalid))

assert not invalid,invalid

after,reachable,adj,unexpected = topology()

# Apply the validated node references to the new OSM.
for w in root.findall("way"):

    for n in w.findall("nd"):
        n.set("ref",resolve(n.attrib["ref"]))

for lid,r in rels.items():

    graph[lid]["lanelet_id"] = r.attrib["id"]

    for t in r.findall("tag"):

        if t.attrib["k"]=="participant:vehicle":
            t.set("v","no")

# Remove orphan nodes.
used_nodes = {
    n.attrib["ref"]
    for w in root.findall("way")
    for n in w.findall("nd")
}

for n in list(root.findall("node")):

    if n.attrib["id"] not in used_nodes:
        root.remove(n)

root[:] = (
    root.findall("MetaInfo")
    +root.findall("node")
    +root.findall("way")
    +root.findall("relation")
)

stamp = time.time_ns()

osm = OUT/f"kcity_city_MERGED_REVIEW_ONLY_{stamp}.osm"

ET.indent(root)

ET.ElementTree(root).write(
    osm,
    encoding="utf-8",
    xml_declaration=True
)

frontier = []

for lid in sorted(reachable):

    for nxt in graph[lid]["next"]:

        if nxt in reachable:
            continue

        frontier.append({
            "from":lid,
            "to":nxt,
            "reason":(
                "BOUNDARY_JOIN_MISMATCH"
                if nxt in lanes
                else "MISSING_LANELET"
            )
        })

data["drive_authorized"] = False
data["candidate_only"] = True

data["merged_coverage"] = {
    "before":before,
    "after":after,
    "repaired_connections":repairs,
    "reachable_links":sorted(reachable),
    "frontier":frontier,
    "unexpected_connections":unexpected
}

graph_out = OUT/f"city_graph_merged_{stamp}.json"

graph_out.write_text(
    json.dumps(data,indent=2)
)

print("\n===== FINAL MERGE RESULT =====")
print("TOTAL LANELETS:",len(lanes))
print("ANCHOR PRESENT:",anchor in lanes)
print("MISSING LINKS:",len(graph)-len(lanes))
print("REPAIRED CONNECTIONS:",repairs)
print("COVERAGE BEFORE:",before)
print("COVERAGE AFTER:",after)

print("\n===== NEXT PRIORITY CONNECTIONS =====")
print("FRONTIER COUNT:",len(frontier))

for item in frontier[:20]:
    print(item)

print("\nOSM:",osm)
print("GRAPH:",graph_out)
print("DRIVING AUTHORIZED: NO")
print("ACTIVE MAP UNCHANGED")
print("VEHICLE UNCHANGED")
print("===== DONE =====")
