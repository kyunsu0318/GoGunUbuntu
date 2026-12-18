"""Read-only V4 route client. Never writes live route requests or sends vehicle commands."""
import hashlib, json, math
from pathlib import Path
import requests
BASE=Path.home()/"Downloads/erp42_v4_click_planner"
URL="http://127.0.0.1:8767"
MAP_SHA="0cf4e2ec99237a365bc28bc657fafd1abb5bae59ada2d78ddc528b8cc737e492"

def require(ok,msg):
    if not ok: raise RuntimeError(msg)

def load_graph(target_file):
    d=json.loads((BASE/"navigation_graph.json").read_text())
    require(d["map_sha256"]==MAP_SHA,"V4 map identity mismatch")
    require(hashlib.sha256(Path(target_file).read_bytes()).hexdigest()==d["target_sha256"],"Destination catalogue mismatch")
    return d

def validate_response(out,goal,graph):
    require(out.get("isolated") is True and out.get("drive_authorized") is False,"Not an isolated preview response")
    if out.get("success") is not True:
        raise RuntimeError(out.get("message","V4 routing failed"))
    require(out.get("map_sha256")==MAP_SHA and out.get("target_id")==goal["id"],"V4 route identity mismatch")
    require(out.get("goal")==goal,"V4 destination changed")
    ids=out.get("route_ids")
    require(isinstance(ids,list) and bool(ids) and all(type(i) is int and str(i) in graph["lanes"] for i in ids),"Invalid route lanelets")
    require(ids[-1]==goal["lanelet_id"],"Wrong goal lanelet")
    xyz=out.get("origin",{}).get("xyz",[])
    require(len(xyz)==3 and all(isinstance(v,(int,float)) and math.isfinite(v) for v in xyz),"Invalid origin")
    return out

def request_route(goal,graph):
    h=requests.get(URL+"/health",timeout=3).json()
    require(h.get("ready") is True and h.get("domain")=="71" and h.get("drive_authorized") is False and h.get("map_sha256")==MAP_SHA,"V4 isolated planner not ready")
    r=requests.post(URL+"/route",json={"target_id":goal["id"]},timeout=65)
    return validate_response(r.json(),goal,graph)

def route_line(graph,ids):
    x,y=[],[]
    for i in ids:
        c=graph["lanes"][str(i)]["center"]
        x.extend([p[0] for p in c]+[None]);y.extend([p[1] for p in c]+[None])
    return x,y
