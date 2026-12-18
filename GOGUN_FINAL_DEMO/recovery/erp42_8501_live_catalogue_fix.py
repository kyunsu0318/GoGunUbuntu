#!/usr/bin/env python3
"""Refresh 8501 destination catalogue from verified live V4 map. No route or motion requests."""
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import shutil
import time
import uuid
import xml.etree.ElementTree as ET

H=Path.home()
APP=H/'gogun_live_test/GoGunUbuntu/06_GoGun_Live'
READY=H/'Downloads/erp42_v4_domain0_switch_1797476893822558088/domain0_map_ready.json'
SHA='0cf4e2ec99237a365bc28bc657fafd1abb5bae59ada2d78ddc528b8cc737e492'
HASH_TOPIC='/api/autoware/get/map/info/hash'
MAP_TOPIC='/map/vector_map'

def require(v, msg):
    if not v: raise RuntimeError(msg)

def digest(p): return hashlib.sha256(p.read_bytes()).hexdigest()

def ui_patch(s):
    # Accept either of the two previously installed radio variants; leave routing logic intact.
    if '# ERP42_LIVE_V4_CATALOGUE_FIX' in s: return s
    lines=s.splitlines(keepends=True)
    found=[i for i,l in enumerate(lines) if 'mode = st.radio("경로 생성 지도"' in l]
    require(len(found)==1,'Expected existing V4 mode selector not found; UI unchanged')
    i=found[0]
    lines[i]='    # ERP42_LIVE_V4_CATALOGUE_FIX\n    mode = "실행 환경"\n    st.info("ERP42 V4 실행 지도 · Domain 0 · 경로 생성만 수행 (자동 출발 없음)")\n'
    s=''.join(lines)
    # The preview catalogue is bound to the old target IDs. No preview imports in live mode.
    s=s.replace('    from v4_preview_client import load_graph, request_route, route_line\n','    # V4 preview disabled after live map migration.\n',1)
    # Force the plot widget to discard any selection tied to the previous catalogue.
    old='key="gogun_dynamic_map",'
    require(s.count(old)==1,'Plot widget source differs')
    s=s.replace(old,'key="gogun_dynamic_map_" + str(data.get("fingerprint")),',1)
    old='if previous and (previous.get("goal") or {}).get("id") != selected_id:'
    require(s.count(old)==1,'Route result reset code differs')
    s=s.replace(old,'if previous and previous.get("ui_target_id", (previous.get("goal") or {}).get("id")) != selected_id:',1)
    old='''                st.session_state[
                    "gogun_dynamic_result"
                ] = result'''
    require(s.count(old)==1,'Route result store differs')
    s=s.replace(old,'''                result["ui_target_id"] = selected_id
                st.session_state[
                    "gogun_dynamic_result"
                ] = result''',1)
    old='''            except Exception as exc:

                st.error(
                    f"경로 요청 결과 확인 필요: {exc}"
                )'''
    require(s.count(old)==1,'Route exception handling differs')
    s=s.replace(old,'''            except Exception as exc:

                st.session_state["gogun_dynamic_result"] = {
                    "success": False, "ui_target_id": selected_id,
                    "message": str(exc), "result_uncertain": True,
                }
                st.error(
                    f"경로 요청 결과 확인 필요: {exc}"
                )''',1)
    compile(s,'live_dynamic_destination.py','exec')
    return s

def validate_catalog(data, path):
    lanes={int(e.get('id')) for e in ET.parse(path).getroot().findall('relation')
           if any(t.get('k')=='type' and t.get('v')=='lanelet' for t in e.findall('tag'))}
    pts=data['points']; require(data.get('frame_id')=='map' and data.get('source')==MAP_TOPIC,'Unexpected catalogue source')
    require(isinstance(data.get('fingerprint'),str) and len(data['fingerprint'])==64,'Invalid catalogue fingerprint')
    require(len(pts)>1000,'Too few exported points')
    for j,p in enumerate(pts):
        require(p['id']==j and p['lanelet_id'] in lanes and p.get('frame_id')=='map','Invalid exported target: '+str(j))
        require(all(math.isfinite(float(p[k])) for k in ('x','y','z','yaw')),'Nonfinite exported target')
    return len(pts),len(set(p['lanelet_id'] for p in pts))

def map_identity(n, path):
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rosidl_runtime_py.utilities import get_message
    from rclpy.qos import QoSProfile
    deadline=time.monotonic()+15
    ep=None; types=[]; he=[]
    while time.monotonic()<deadline:
        rclpy.spin_once(n,timeout_sec=.1)
        es=n.get_publishers_info_by_topic(MAP_TOPIC)
        he=n.get_publishers_info_by_topic(HASH_TOPIC)
        types=dict(n.get_topic_names_and_types()).get(HASH_TOPIC,[])
        if len(es)==1 and len(he)==1 and len(types)==1:
            ep=es[0];break
    require(ep is not None,'Unique vector map and map hash publishers required')
    gid=tuple(ep.endpoint_gid); hgid=tuple(he[0].endpoint_gid)
    nodepath=ep.node_namespace.rstrip('/')+'/'+ep.node_name
    q=he[0].qos_profile; received=[]
    sub=n.create_subscription(get_message(types[0]),HASH_TOPIC,lambda m:received.append(str(m.lanelet)),QoSProfile(depth=1,reliability=q.reliability,durability=q.durability))
    c=n.create_client(GetParameters,nodepath+'/get_parameters')
    try:
        require(c.wait_for_service(timeout_sec=5),'Map loader parameter service unavailable')
        req=GetParameters.Request();req.names=['lanelet2_map_path']
        f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=8)
        require(f.done() and f.result() is not None,'Map loader parameter request failed')
        vals=f.result().values
        require(len(vals)==1 and vals[0].type==4 and Path(vals[0].string_value).resolve()==path.resolve(),'Actual loader map path differs')
        end=time.monotonic()+10
        while not received and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
        require(received and set(received)=={SHA},'Live map SHA256 differs or unavailable')
        es=n.get_publishers_info_by_topic(MAP_TOPIC);he=n.get_publishers_info_by_topic(HASH_TOPIC)
        require(len(es)==1 and tuple(es[0].endpoint_gid)==gid and len(he)==1 and tuple(he[0].endpoint_gid)==hgid,'Map publisher changed')
        return gid,hgid
    finally:
        n.destroy_subscription(sub);n.destroy_client(c)

def atomic(p, b):
    tmp=p.with_name(p.name+'.'+uuid.uuid4().hex+'.tmp');tmp.write_bytes(b);tmp.replace(p)

def main():
    import fcntl
    import rclpy
    require(os.environ.get('ROS_DOMAIN_ID')=='0' and os.environ.get('ROS_LOCALHOST_ONLY')=='0','Use Domain 0 ROS environment')
    ready=json.loads(READY.read_text());require(ready['map_sha256']==SHA and ready['drive_authorized'] is False,'Map switch record mismatch')
    path=Path(ready['map_path'])/'lanelet2_map.osm';require(digest(path)==SHA,'V4 map file mismatch')
    ui=APP/'live_dynamic_destination.py';catalog=APP/'dynamic_targets.json'
    source=ui.read_bytes();old= catalog.read_bytes();patched=ui_patch(source.decode('utf-8')).encode('utf-8')
    spec=importlib.util.spec_from_file_location('gogun_route_catalogue',APP/'dynamic_route_cli.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
    with (APP/'.gogun_navigation_route.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        rclpy.init(args=[]);n=rclpy.create_node('erp42_v4_catalogue_refresh')
        try:
            before=map_identity(n,path);print('LIVE V4 MAP IDENTITY: PASS',flush=True)
            # Same exporter and fingerprint algorithm used by the existing route CLI.
            data=m.read_map(n);cnt,lc=validate_catalog(data,path)
            require(map_identity(n,path)==before and digest(path)==SHA,'Map changed during export')
            print('OLD TARGET COUNT:',len(json.loads(old)['points']),'NEW TARGET COUNT:',cnt,'LANELETS:',lc,flush=True)
            print('CATALOGUE FINGERPRINT CHANGED:',json.loads(old).get('fingerprint')!=data['fingerprint'],flush=True)
            require(ui.read_bytes()==source and catalog.read_bytes()==old,'App files changed concurrently')
            backup=APP/('v4_live_catalogue_backup_'+str(time.time_ns()));backup.mkdir()
            shutil.copy2(ui,backup/ui.name);shutil.copy2(catalog,backup/catalog.name)
            try:
                atomic(catalog,json.dumps(data).encode('utf-8'));atomic(ui,patched)
            except Exception:
                atomic(catalog,old);atomic(ui,source);raise
            print('BACKUP:',backup,flush=True)
            print('8501 LIVE V4 CATALOGUE READY',flush=True)
            print('RESELECT DESTINATION AFTER REFRESH; TARGET IDS MAY CHANGE',flush=True)
        finally:n.destroy_node();rclpy.shutdown()

if __name__=='__main__':
    try:main()
    except (Exception,KeyboardInterrupt) as e:print('CATALOGUE UPDATE BLOCKED:',repr(e))
    print('LIVE MAP MODIFIED: NO | ROUTE REQUEST SENT: NO | VEHICLE COMMAND SENT: NO | TERMINAL REMAINS OPEN')
