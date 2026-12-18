#!/usr/bin/env python3
"""Keep 8501 and target IDs intact; screen out intersection/stop-line goals. No ROS calls or motion."""
import json, hashlib, math, time, fcntl, shutil, os, xml.etree.ElementTree as ET
from pathlib import Path
H=Path.home(); APP=H/'gogun_live_test/GoGunUbuntu/06_GoGun_Live'
READY=H/'Downloads/erp42_v4_domain0_switch_1797476893822558088/domain0_map_ready.json'
MAP_SHA='0cf4e2ec99237a365bc28bc657fafd1abb5bae59ada2d78ddc528b8cc737e492'
NATIVE_SHA='f141f5a08950cb165f8de342931ddc69d80c4d56001a79be2f0b644de0016991'
MARK='# ERP42_STOP_GOAL_FILTER_V1'
def require(ok,msg):
    if not ok: raise RuntimeError(msg)
def sha(b):return hashlib.sha256(b).hexdigest()
def tags(e):return {t.get('k'):t.get('v') for t in e.findall('tag')}
def lane_filter(map_bytes,native_bytes):
    root=ET.fromstring(map_bytes);native={r['idx']:r for r in json.loads(native_bytes)}
    rels={int(r.get('id')):r for r in root.findall('relation')}
    allowed=set(); excluded={}
    for lid,e in rels.items():
        t=tags(e)
        if t.get('type')!='lanelet':continue
        a=native.get(t.get('source_link'));reason=None
        if not a:reason='missing native source'
        elif a.get('related_signal') not in (None,''):reason='intersection movement'
        elif t.get('turn_direction') not in (None,''):reason='turn connector'
        elif t.get('boundary_origin')=='estimated_connector':reason='estimated connector'
        elif t.get('participant:vehicle')!='yes' or t.get('subtype')!='road':reason='not a vehicle road'
        elif any(m.get('role')=='regulatory_element' for m in e.findall('member')):reason='regulated approach'
        if reason:excluded[lid]=reason
        else:allowed.add(lid)
    return allowed,excluded

def patch_ui(s):
    require('ERP42_LIVE_V4_CATALOGUE_FIX' in s,'Expected LIVE V4 UI not installed')
    if MARK in s:return s
    def rep(a,b):
        nonlocal s
        require(s.count(a)==1,'UI anchor mismatch: '+a[:90]);s=s.replace(a,b,1)
    rep('        points = data["points"]','''        points = data["points"]
        # ERP42_STOP_GOAL_FILTER_V1
        from erp42_stop_goal_rules import eligible_ids
        allowed_ids = eligible_ids(data)
        stop_points = [p for p in points if p["id"] in allowed_ids]
        if not stop_points:
            raise ValueError("No screened stopping candidates")''')
    rep('    display_points = points if spacing == 0 else thin_display_points(points, spacing=float(spacing))','''    st.caption(f"일반 도로 정차 후보 {len(stop_points):,}개 · 교차로 연결차로 및 규제 접근차로 제외 · 실제 정차 공간 별도 검토 필요")
    display_points = stop_points if spacing == 0 else thin_display_points(stop_points, spacing=float(spacing))''')
    rep('    if st.session_state.get("gogun_target_fingerprint") != data.get("fingerprint"):', '''    if st.session_state.get("gogun_dynamic_target") not in allowed_ids:
        st.session_state.pop("gogun_dynamic_target", None)
        st.session_state.pop("gogun_dynamic_result", None)
    if st.session_state.get("gogun_target_fingerprint") != data.get("fingerprint"):''')
    rep('            and 0 <= index < len(points)','            and 0 <= index < len(points) and index in allowed_ids')
    rep('near = sorted((p for p in points if math.hypot','near = sorted((p for p in stop_points if math.hypot')
    rep('        or not 0 <= selected_id < len(points)','        or not 0 <= selected_id < len(points) or selected_id not in allowed_ids')
    rep('key="gogun_dynamic_map_" + str(data.get("fingerprint")),','key="gogun_stop_map_v1_" + str(data.get("fingerprint")),')
    compile(s,'live_dynamic_destination.py','exec');return s

def patch_cli(s):
    if MARK in s:return s
    a='    goal = dict(saved["points"][target_id])'
    require(s.count(a)==1,'CLI anchor mismatch')
    s=s.replace(a,'''    # ERP42_STOP_GOAL_FILTER_V1
    from erp42_stop_goal_rules import eligible_ids
    if target_id not in eligible_ids(saved):
        raise RuntimeError("Select a normal-road stopping candidate; intersection/regulated approach excluded")
    goal = dict(saved["points"][target_id])''',1)
    compile(s,'dynamic_route_cli.py','exec');return s
HELPER='''import json
from pathlib import Path

def eligible_ids(data):
    p=Path(__file__).parent/'erp42_stop_goal_rules.json'
    x=json.loads(p.read_text())
    if x['fingerprint']!=data.get('fingerprint'):
        raise ValueError('Stop candidate catalogue changed; regenerate filter')
    allowed=set(x['allowed_lanes'])
    return {p['id'] for p in data['points'] if p['lanelet_id'] in allowed}
'''
def atomic(p,b):
    tmp=p.with_name(p.name+'.'+str(time.time_ns())+'.tmp');tmp.write_bytes(b);os.replace(tmp,p)
def main():
    ready=json.loads(READY.read_text());require(ready['map_sha256']==MAP_SHA and ready['drive_authorized'] is False,'wrong migration record')
    m=(Path(ready['map_path'])/'lanelet2_map.osm').read_bytes();require(sha(m)==MAP_SHA,'V4 map hash mismatch')
    n=(H/'GoGunUbuntu/maps/kcity_2025/MGeo/link_set.json').read_bytes();require(sha(n)==NATIVE_SHA,'Native MGeo hash mismatch')
    allowed,excluded=lane_filter(m,n);require(excluded.get(5054046)=='intersection movement','expected intersection classification not present')
    with (APP/'.gogun_navigation_route.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        c=APP/'dynamic_targets.json';raw=c.read_bytes();data=json.loads(raw);pts=data['points']
        require(all(p['id']==i and p['lanelet_id'] in allowed.union(excluded) for i,p in enumerate(pts)),'catalogue indexing/map mismatch')
        count=sum(p['lanelet_id'] in allowed for p in pts);require(count>0,'no stopping candidates')
        u=APP/'live_dynamic_destination.py';r=APP/'dynamic_route_cli.py';h=APP/'erp42_stop_goal_rules.py';j=APP/'erp42_stop_goal_rules.json'
        new={u:patch_ui(u.read_text()).encode(),r:patch_cli(r.read_text()).encode(),h:HELPER.encode(),j:json.dumps(dict(fingerprint=data['fingerprint'],allowed_lanes=sorted(allowed),excluded_lanes=excluded,map_sha256=MAP_SHA),indent=2).encode()}
        compile(HELPER,str(h),'exec');before={p:p.read_bytes() if p.exists() else None for p in new}
        b=APP/('stop_goal_filter_backup_'+str(time.time_ns()));b.mkdir()
        for p,x in before.items():
            if x is not None:shutil.copy2(p,b/p.name)
        require(c.read_bytes()==raw,'catalogue changed during install')
        try:
            for p in (j,h,r,u):atomic(p,new[p])
        except BaseException:
            for p,x in before.items():
                if x is None:p.unlink(missing_ok=True)
                else:atomic(p,x)
            raise
        print('8501 NORMAL ROAD GOAL FILTER INSTALLED')
        print('STOP CANDIDATES:',count,'/',len(pts));print('LANE 5054046:',excluded[5054046]);print('BACKUP:',b)
        print('TARGET IDS UNCHANGED | RESELECT IN 8501 | NOT A DRIVE APPROVAL')
if __name__=='__main__':
    try:main()
    except (Exception,KeyboardInterrupt) as e:print('INSTALL BLOCKED:',repr(e))
    print('LIVE MAP MODIFIED: NO | ROUTE REQUEST SENT: NO | VEHICLE COMMAND SENT: NO | TERMINAL REMAINS OPEN')
