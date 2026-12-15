import json
import math
import sys
import time
import xml.etree.ElementTree as ET

from pathlib import Path
from collections import defaultdict, Counter

BASE = Path.home()/"morai_ws/tools/kcity_city"

sys.path.insert(0,str(BASE.parent))

import morai_grpc_gear_bridge as bridge

from morai.infrastructure.infrastructure_pb2_grpc import InfrastructureStub
from morai.infrastructure.traffic_light_pb2 import GetTrafficLightInfoParam

MGeo = Path.home()/(
    "MORAI/MoraiLauncher_Lin/"
    "MoraiLauncher_Lin_Data/"
    "ScenarioRunner/"
    "scenario_runner_v1.7.0_linux/"
    "data/openscenario/"
    "R_KR_PR_K-city_2025/MGeo"
)

GRAPH = BASE/"city_graph_joined_1797100499598534812.json"
OSM = BASE/"kcity2025_NATIVE_REVIEW_ONLY.osm"

graph = json.loads(GRAPH.read_text())["links"]

def records(name):

    data = json.loads(
        (MGeo/name).read_text(
            encoding="utf-8-sig"
        )
    )

    if isinstance(data,list):
        return data

    return next(
        v for v in data.values()
        if isinstance(v,list)
    )

raw_links = {
    str(r["idx"]):r
    for r in records("link_set.json")
}

raw_signals = {
    str(r["idx"]):r
    for r in records("traffic_light_set.json")
}

boundaries = records("lane_boundary_set.json")

root = ET.parse(OSM).getroot()

lanelets = {}

for r in root.findall("relation"):

    tags = {
        t.get("k"):t.get("v")
        for t in r.findall("tag")
    }

    if tags.get("type")=="lanelet":

        lanelets[tags["source_link"]] = (
            r.get("id")
        )

print("===== KCITY 2025 SOURCE SIGNAL DATA =====")
print("SOURCE SIGNALS:",len(raw_signals))
print("CONVERTED LANELETS:",len(lanelets))

signal_by_link = defaultdict(set)

for lid,item in graph.items():

    for s in item.get("signals",[]):

        if s.get("type")=="car":

            signal_by_link[lid].add(
                str(s["id"])
            )

for sid,s in raw_signals.items():

    if str(s.get("type","")).lower()!="car":
        continue

    for lid in s.get("link_id_list") or []:

        if isinstance(lid,dict):
            lid = lid.get("idx")

        if lid is not None:
            signal_by_link[str(lid)].add(sid)

signal_ids = sorted({
    sid
    for ids in signal_by_link.values()
    for sid in ids
})

print("VEHICLE SIGNAL IDS:",len(signal_ids))

channel = bridge.grpc.insecure_channel(
    "127.0.0.1:7789"
)

bridge.grpc.channel_ready_future(
    channel
).result(timeout=3)

stub = InfrastructureStub(channel)

live = {}

print("\n===== LIVE KCITY 2025 SIGNAL QUERY =====")

try:

    for sid in signal_ids:

        item = {
            "id":sid,
            "valid":False
        }

        try:

            response = stub.GetTrafficLightInfo(
                GetTrafficLightInfoParam(
                    type=2,value=sid
                ),
                timeout=0.25
            )

            color = int(response.color)

            enum = response.DESCRIPTOR.fields_by_name[
                "color"
            ].enum_type

            entry = enum.values_by_number.get(color)

            item.update({
                "returned_id":response.id.value,
                "color":color,
                "color_name":(
                    entry.name if entry
                    else "UNKNOWN"
                ),
                "valid":(
                    response.id.value==sid
                    and color>0
                    and entry is not None
                )
            })

        except Exception as e:

            item["error"] = str(e)

        live[sid] = item

        print(
            "SIGNAL:",sid,
            "VALID:",item["valid"],
            "STATE:",item.get("color_name"),
            flush=True
        )

        time.sleep(0.01)

finally:
    channel.close()

live_report = BASE/"kcity2025_live_signals.json"

live_report.write_text(json.dumps({
    "drive_authorized":False,
    "signals":live
},indent=2))

print("\n===== FIND SOURCE STOP LINE MARKINGS =====")

stop_markings = []

for b in boundaries:

    types = b.get("lane_type") or []

    if not isinstance(types,list):
        types = [types]

    if "530" not in [
        str(t) for t in types
    ]:
        continue

    points = b.get("points",[])

    if len(points)>=2:

        stop_markings.append({
            "id":str(b["idx"]),
            "points":points
        })

print("SOURCE STOP MARKINGS:",len(stop_markings))

def nearest_segment(p,a,b):

    dx = b[0]-a[0]
    dy = b[1]-a[1]

    norm = dx*dx+dy*dy

    if norm<1e-10:
        return None

    t = (
        (p[0]-a[0])*dx+
        (p[1]-a[1])*dy
    )/norm

    t = max(0,min(1,t))

    q = (
        a[0]+t*dx,
        a[1]+t*dy
    )

    return (
        math.dist(p[:2],q),
        dx,dy
    )

def stop_candidates(lid):

    points = raw_links[lid]["points"]

    p = points[-1]

    previous = next(
        (
            q for q in reversed(points[:-1])
            if math.dist(q[:2],p[:2])>=0.5
        ),
        points[0]
    )

    dx = p[0]-previous[0]
    dy = p[1]-previous[1]

    norm = math.hypot(dx,dy)

    if norm<1e-6:
        return []

    ux,uy = dx/norm,dy/norm

    result = []

    for marking in stop_markings:

        best = None

        for a,b in zip(
            marking["points"],
            marking["points"][1:]
        ):

            hit = nearest_segment(p,a,b)

            if hit is None:
                continue

            distance,sx,sy = hit

            if distance>5.0:
                continue

            dot = abs(
                (ux*sx+uy*sy)/
                math.hypot(sx,sy)
            )

            angle = math.degrees(
                math.acos(min(1.0,dot))
            )

            if angle<45:
                continue

            if best is None or distance<best[0]:
                best = (distance,angle)

        if best is not None:

            result.append({
                "id":marking["id"],
                "distance_m":round(best[0],3),
                "crossing_angle_deg":round(
                    best[1],2
                ),
                "points":marking["points"]
            })

    return sorted(
        result,
        key=lambda r:r["distance_m"]
    )

print("\n===== BUILD SIGNAL AND LANELET ASSOCIATIONS =====")

associations = []
summary = Counter()

for lid,item in graph.items():

    if lid not in lanelets:
        continue

    if not item.get("stop_line_node"):
        continue

    if lid not in raw_links:
        continue

    markings = stop_candidates(lid)

    direct = signal_by_link.get(lid,set())

    for nxt in item.get("next",[]):

        successor = signal_by_link.get(
            nxt,set()
        )

        candidates = sorted(
            direct | successor
        )

        valid_ids = [
            sid for sid in candidates
            if live.get(sid,{}).get("valid")
        ]

        if not candidates:

            status = "NO_SIGNAL_ASSOCIATION"

        elif len(candidates)!=1:

            status = "AMBIGUOUS_SIGNAL"

        elif candidates[0].startswith("LCS"):

            status = "SPECIAL_SIGNAL_REVIEW"

        elif not valid_ids:

            status = "NO_LIVE_SIGNAL"

        elif not markings:

            status = "NO_STOP_MARKING"

        elif len(markings)!=1:

            status = "AMBIGUOUS_STOP_MARKING"

        elif nxt not in lanelets:

            status = "MISSING_SUCCESSOR_LANELET"

        else:

            status = "REGULATORY_CANDIDATE"

        record = {
            "approach_link":lid,
            "approach_lanelet_id":lanelets[lid],
            "successor_link":nxt,
            "successor_lanelet_id":lanelets.get(nxt),
            "stop_node_xyz":raw_links[lid]["points"][-1],
            "direct_signals":sorted(direct),
            "successor_signals":sorted(successor),
            "signal_candidates":candidates,
            "live_valid_signals":valid_ids,
            "stop_markings":markings,
            "status":status,
            "verified":False
        }

        associations.append(record)
        summary[status]+=1

        if status=="REGULATORY_CANDIDATE":

            print(
                "CANDIDATE:",
                lid,"->",nxt,
                "SIGNAL:",valid_ids[0],
                "STOP:",markings[0]["id"],
                "GAP:",markings[0]["distance_m"]
            )

target = BASE/"kcity2025_signal_lanelet_candidates.json"

target.write_text(json.dumps({
    "drive_authorized":False,
    "candidate_only":True,
    "source_map":str(MGeo),
    "signal_count":len(signal_ids),
    "associations":associations,
    "summary":dict(summary)
},indent=2))

print("\n===== KCITY 2025 SIGNAL SUMMARY =====")

print("VEHICLE SIGNALS:",len(signal_ids))

print("VALID LIVE SIGNALS:",sum(
    r["valid"] for r in live.values()
))

print("INVALID LIVE SIGNALS:",sum(
    not r["valid"] for r in live.values()
))

print("STOP LINE MARKINGS:",len(stop_markings))
print("ASSOCIATIONS:",len(associations))

for k,v in summary.items():
    print(k+":",v)

print("LIVE REPORT:",live_report)
print("MAPPING REPORT:",target)
print("SIGNAL CONTROL REQUESTS: NONE")
print("ACTIVE MAP UNCHANGED")
print("VEHICLE UNCHANGED")
print("DRIVING AUTHORIZED: NO")
print("===== DONE =====")
