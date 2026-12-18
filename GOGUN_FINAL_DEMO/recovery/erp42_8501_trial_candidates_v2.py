#!/usr/bin/env python3
"""Screen first V4 simulator trial goals on existing reviewed corridor. No route/control calls."""
import argparse, hashlib, importlib.util, json, math, os, shutil, subprocess, sys, time, fcntl
from pathlib import Path
import xml.etree.ElementTree as ET
H=Path.home(); D=H/'Downloads'; APP=H/'gogun_live_test/GoGunUbuntu/06_GoGun_Live'
READY=D/'erp42_v4_domain0_switch_1797476893822558088/domain0_map_ready.json'
GRAPH=D/'erp42_v4_click_planner/navigation_graph.json'; POSE=GRAPH.parent/'live_pose.py'
RUNNER=D/'erp42_v4_dynamic_drive_trial.py'; OUT=APP/'erp42_trial_candidates.json'
MAP_SHA='0cf4e2ec99237a365bc28bc657fafd1abb5bae59ada2d78ddc528b8cc737e492'
GRAPH_SHA='6ae413295ed363b9e233447c262b5215dc6faa39930ecdf760d12b12c329a34c'
RUNNER_SHA='e0ae2d43833cf48d6e752388d7ba9f9626f221f3ce3764e2c33ced5ec8963e4b'
NATIVE_SHA='f141f5a08950cb165f8de342931ddc69d80c4d56001a79be2f0b644de0016991'
MARK='# ERP42_TRIAL_CANDIDATES_V1'
def require(v,msg):
    if not v: raise RuntimeError(msg)
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def tags(e):return {t.get('k'):t.get('v') for t in e.findall('tag')}
def atomic(p,b):
    q=p.with_name(p.name+'.'+str(time.time_ns())+'.tmp');q.write_bytes(b);q.replace(p)
def angle(a,b):return abs(math.atan2(math.sin(a-b),math.cos(a-b)))
def project(xy, line):
    best=None; length=0.
    for a,b in zip(line,line[1:]):
        dx=b[0]-a[0];dy=b[1]-a[1];d=math.hypot(dx,dy)
        if d<1e-6:continue
        u=max(0.,min(1.,((xy[0]-a[0])*dx+(xy[1]-a[1])*dy)/d**2))
        dist=math.hypot(xy[0]-a[0]-u*dx,xy[1]-a[1]-u*dy)
        p=(dist,length+u*d,math.atan2(dy,dx))
        if best is None or p[0]<best[0]:best=p
        length+=d
    require(best is not None,'Empty lane geometry')
    return (*best,length)
def current_lane(lanes,xy,yaw):
    matches=[]
    for key,row in lanes.items():
        p=project(xy,row['center'])
        if p[0]<=1.2 and angle(p[2],yaw)<=math.radians(35):matches.append((p[0],int(key),p))
    matches.sort()
    require(matches,'No unique nearby forward lane; keep parked')
    require(len(matches)==1 or matches[1][0]-matches[0][0]>.35,'Ambiguous current lane; no trial candidates')
    return matches[0][1],matches[0][2]
def screen(points,lanes,xy,yaw,route_for,validate,approved):
    start,sp=current_lane(lanes,xy,yaw);require(start in approved,'Current lane is not in existing reviewed corridor')
    candidates={}; routes={}
    for lid in approved:
        ids=route_for(start,lid)
        if not ids:continue
        try:groups,_=validate(ids,{'lanelet_id':lid})
        except (RuntimeError,KeyError,ValueError,TypeError):continue
        # Only signal movements already admitted by the unchanged runner validator.
        routes[lid]=(ids,groups)
    for p in points:
        lid=p['lanelet_id'];entry=routes.get(lid)
        if not entry:continue
        ids,groups=entry
        gp=project((p['x'],p['y']),lanes[str(lid)]['center'])
        if gp[0]>.8 or angle(gp[2],p['yaw'])>math.radians(20) or min(gp[1],gp[3]-gp[1])<5:continue
        if lid==start: distance=gp[1]-sp[1]
        else: distance=sp[3]-sp[1]+sum(project(lanes[str(i)]['center'][0],lanes[str(i)]['center'])[3] for i in ids[1:-1])+gp[1]
        if 15<=distance<=160:candidates[str(p['id'])]={'lanelet_id':lid,'distance_estimate_m':round(distance,1),'route_ids':ids,'required_signal_groups':groups}
    return start,candidates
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
    if "# ERP42_STOP_GOAL_FILTER_V1" in s:return s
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

HELPER='''import json, math
from pathlib import Path

def eligible_ids(data):
    x=json.loads((Path(__file__).parent/'erp42_stop_goal_rules.json').read_text())
    if x['fingerprint']!=data.get('fingerprint'):raise ValueError('Stop candidate catalogue changed; regenerate filter')
    allowed=set(x['allowed_lanes'])
    return {p['id'] for p in data['points'] if p['lanelet_id'] in allowed}

def trial_ids(data,telemetry):
    x=json.loads((Path(__file__).parent/'erp42_trial_candidates.json').read_text())
    if x['fingerprint']!=data.get('fingerprint'):raise ValueError('목적지 데이터 변경: 주행 후보 다시 계산')
    if not telemetry.get('localization_fresh') or telemetry.get('frame')!='map':raise ValueError('현재 위치 미수신')
    if math.hypot(float(telemetry['x'])-x['xy'][0],float(telemetry['y'])-x['xy'][1])>.5:raise ValueError('차량 위치 변경: 주행 후보 다시 계산')
    return {int(i) for i in x['candidates']}
'''
def patch_trial_ui(s):
    if MARK in s:return s
    s=patch_ui(s)
    anchor='    st.subheader("실시간 목적지 선택")'
    require(s.count(anchor)==1,'UI header changed')
    s=s.replace(anchor,anchor+'''
    # ERP42_TRIAL_CANDIDATES_V1
    trial_only = st.checkbox("첫 V4 주행 시험 후보만 표시", value=True, key="erp42_trial_only_v1")
    if trial_only:
        st.info("현재 위치 기준 기존 승인 차로 · 기존 검토 범위의 신호 교차로 포함 가능 · 실제 신호 및 이동 방향 수동 대조 필수 · 예상 15~160m 후보만 표시. 실제 경로 및 정차 검사는 러너에서 별도 수행합니다.")
        if st.button("현재 위치에서 주행 후보 다시 계산", key="erp42_trial_refresh_v1"):
            shell = "source /opt/ros/humble/setup.bash; source \\\"$HOME/autoware/install/setup.bash\\\"; source \\\"$HOME/morai_ws/install/local_setup.bash\\\"; export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; export CYCLONEDDS_URI=\\\"file://$HOME/morai_ws/config/cyclonedds_city30.xml\\\"; /usr/bin/python3 -u \\\"$HOME/Downloads/erp42_8501_trial_candidates_v2.py\\\" --refresh-only"
            try:
                proc = subprocess.run(["bash", "-c", shell], capture_output=True, text=True, timeout=90)
                if proc.returncode or "TRIAL CANDIDATES READY" not in proc.stdout:
                    st.error(proc.stdout[-2000:] or proc.stderr[-2000:])
                else:
                    st.session_state.pop("gogun_dynamic_target", None)
                    st.session_state.pop("gogun_dynamic_result", None)
                    st.session_state.pop("gogun_last_map_selection", None)
                    st.success(proc.stdout[-1000:])
            except Exception as exc: st.error(str(exc))
    else:
        st.warning("일반 경로 생성 모드: 새 차로의 주행 승인은 아직 검증되지 않았습니다.")
''',1)
    anchor='        allowed_ids = eligible_ids(data)'
    require(s.count(anchor)==1,'Stop filter anchor missing')
    s=s.replace(anchor,anchor+'''
        if trial_only:
            from erp42_stop_goal_rules import trial_ids
            allowed_ids &= trial_ids(data,telemetry)
''',1)
    old='key="gogun_stop_map_v1_" + str(data.get("fingerprint")),'
    require(s.count(old)==1,'Plot key changed')
    s=s.replace(old,'key="gogun_stop_map_v1_" + str(data.get("fingerprint")) + ("_trial" if trial_only else "_general"),',1)
    compile(s,'live_dynamic_destination.py','exec');return s

def load_local():
    require(os.environ.get('ROS_DOMAIN_ID')=='0' and os.environ.get('ROS_LOCALHOST_ONLY')=='0','Use Domain 0')
    ready=json.loads(READY.read_text());require(ready['map_sha256']==MAP_SHA and ready['drive_authorized'] is False,'Migration record mismatch')
    mf=Path(ready['map_path'])/'lanelet2_map.osm';require(sha(mf)==MAP_SHA and sha(GRAPH)==GRAPH_SHA and sha(RUNNER)==RUNNER_SHA,'Map/graph/runner digest mismatch')
    g=json.loads(GRAPH.read_text());require(g['map_sha256']==MAP_SHA,'Graph map mismatch')
    spec=importlib.util.spec_from_file_location('erp42_trial_readonly',RUNNER);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
    require(sha(m.EXPECTED)=='c555b4ae4527bf8d01164d7ac47b1275beebd35903380f9a09a9ed103e12fc4e','Historical release mismatch')
    release=json.loads(m.EXPECTED.read_text());require(sha(Path(release['map_path'])/'lanelet2_map.osm')==m.ORIGINAL_MAP_SHA,'Original map mismatch')
    t=m.TOOLS/'kcity_city';mp=t/'kcity2025_regulatory_mapping.json';pf=t/'city_loop_offline_plan.json';bf=t/'city_loop_signal_bridge_city30_ready.py'
    for p,h in [(mp,'d23f6dc9f791abcefc6daa05cdff19b746d994c01e586ba996608a666ae2a976'),(pf,'c4fef5b0eab42347e83c6026ff0368dea9186046be0ac03effe5baa5384e08f4'),(bf,'143b6ba5cbc351992482c4e9b0133e0889051ae4ddfa5f3191e54682992b0c7a')]:require(sha(p)==h,'Signal source mismatch')
    nf=H/'GoGunUbuntu/maps/kcity_2025/MGeo/link_set.json';require(sha(nf)==NATIVE_SHA,'Native source mismatch')
    nb=nf.read_bytes();native={x['idx']:x for x in json.loads(nb)};mapping={int(x['traffic_light_group_id']):x for x in json.loads(mp.read_text())['mapping']};bridge=set(json.loads(pf.read_text())['regulatory_ids']);rels={int(e.get('id')):e for e in ET.parse(mf).getroot().findall('relation')}
    catalog=APP/'dynamic_targets.json';raw=catalog.read_bytes();data=json.loads(raw);points=data['points'];require(all(p['id']==i and p['frame_id']=='map' for i,p in enumerate(points)),'Catalogue IDs/frame mismatch')
    from lanelet2 import io,projection,routing,traffic_rules
    lm,errs=io.loadRobust(str(mf),projection.UtmProjector(io.Origin(37.248,126.771)));require(not errs,'Lanelet map load errors')
    rules=traffic_rules.create(traffic_rules.Locations.Germany,traffic_rules.Participants.Vehicle);rg=routing.RoutingGraph(lm,rules);lanes={l.id:l for l in lm.laneletLayer if rules.canPass(l)}
    def route(a,b):
        if a==b:return [a]
        if a not in lanes or b not in lanes:return None
        p=rg.shortestPath(lanes[a],lanes[b]);return None if p is None else [l.id for l in p]
    def validate(ids,goal):return m.validate_v4_scope(ids,goal,release,rels,native,mapping,bridge)
    # Real fresh parked pose, using previously installed read-only helper.
    r=subprocess.run([sys.executable,str(POSE)],capture_output=True,text=True,timeout=15);require(r.returncode==0,r.stderr[-1000:] or r.stdout[-1000:]);line=next((l for l in r.stdout.splitlines() if l.startswith('POSE=')),None);require(line,'Live pose unavailable');pose=json.loads(line[5:]);xy=pose['xyz'][:2];qx,qy,qz,qw=pose['q'];yaw=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
    start,candidates=screen(points,g['lanes'],xy,yaw,route,validate,release['main_route_ids']);require(candidates,'No conservative first-trial candidates at current pose')
    require(catalog.read_bytes()==raw,'Catalogue changed during screening')
    allowed,excluded=lane_filter(mf.read_bytes(),nb);require(all(x['lanelet_id'] in allowed for x in candidates.values()),'Normal road screening mismatch')
    report={'fingerprint':data['fingerprint'],'map_sha256':MAP_SHA,'xy':xy,'yaw':yaw,'start_lanelet':start,'candidates':candidates,'drive_authorized':False}
    return raw,data,report,allowed,excluded

def main():
    p=argparse.ArgumentParser();p.add_argument('--refresh-only',action='store_true');a=p.parse_args()
    with (APP/'.gogun_navigation_route.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        raw,data,report,allowed,excluded=load_local()
        require((APP/'dynamic_targets.json').read_bytes()==raw,'Catalogue changed')
        if a.refresh_only:
            atomic(OUT,json.dumps(report).encode())
        else:
            ui=APP/'live_dynamic_destination.py';helper=APP/'erp42_stop_goal_rules.py';rules=APP/'erp42_stop_goal_rules.json'
            src=ui.read_text();new=patch_trial_ui(src)
            new=new.replace('신호 교차로 미경유','기존 검토 범위의 신호 교차로 포함 가능 · 실제 신호 및 이동 방향 수동 대조 필수').replace('erp42_8501_trial_candidates.py','erp42_8501_trial_candidates_v2.py')
            compile(new,str(ui),'exec')
            # Preserve existing helper's normal-road behavior, including any CLI use.
            if helper.exists():
                hs=helper.read_text();require('def eligible_ids(data):' in hs,'Unknown stop filter helper');helper_new=hs if 'def trial_ids(' in hs else hs+'\nimport math\n'+HELPER[HELPER.index('def trial_ids('):]
            else:helper_new=HELPER
            compile(helper_new,str(helper),'exec');newfiles={ui:new.encode(),helper:helper_new.encode(),rules:json.dumps(dict(fingerprint=data['fingerprint'],allowed_lanes=sorted(allowed),excluded_lanes=excluded,map_sha256=MAP_SHA)).encode(),OUT:json.dumps(report).encode()}
            backup=APP/('trial_candidate_backup_'+str(time.time_ns()));backup.mkdir();before={p:p.read_bytes() if p.exists() else None for p in newfiles}
            for q,b in before.items():
                if b is not None:shutil.copy2(q,backup/q.name)
            require(ui.read_text()==src,'UI changed concurrently')
            try:
                for q in (rules,helper,OUT,ui):atomic(q,newfiles[q])
            except BaseException:
                for q,b in before.items():
                    if b is None:q.unlink(missing_ok=True)
                    else:atomic(q,b)
                raise
            print('BACKUP:',backup)
        c=report['candidates'];print('CURRENT LANE:',report['start_lanelet'],'| CANDIDATES:',len(c),'| LANES:',sorted({v['lanelet_id'] for v in c.values()}));print('ESTIMATED DISTANCE RANGE:',min(v['distance_estimate_m'] for v in c.values()),'to',max(v['distance_estimate_m'] for v in c.values()),'m');print('REQUIRED SIGNAL GROUP SETS:',sorted({tuple(v['required_signal_groups']) for v in c.values()}));print('TRIAL CANDIDATES READY | NOT DRIVE APPROVAL')
if __name__=='__main__':
    try:main()
    except (Exception,KeyboardInterrupt) as e:
        print('CANDIDATE SCREEN BLOCKED:',repr(e));sys.exit(1)
    finally:print('LIVE MAP MODIFIED: NO | ROUTE REQUEST SENT: NO | VEHICLE COMMAND SENT: NO | TERMINAL REMAINS OPEN')
