#!/usr/bin/env python3
"""Keep 8501 map and request button; expose trial candidates and check real route before invoking unchanged V3 simulator runner."""
import argparse, hashlib, json, math, os, shutil, subprocess, tempfile, time
from pathlib import Path
H=Path.home(); APP=H/'gogun_live_test/GoGunUbuntu/06_GoGun_Live'; UI=APP/'live_dynamic_destination.py'
RUNNER=H/'Downloads/erp42_v4_dynamic_drive_trial_v3.py'; PY=H/'morai_ws/gear_bridge_venv/bin/python'
MARK='# ERP42_TRIAL_ROUTE_MATCH_V1'; MAP_SHA='0cf4e2ec99237a365bc28bc657fafd1abb5bae59ada2d78ddc528b8cc737e492'
RUNNER_SHA='69e4f99872d54c6843bc69c32cd4f15276414698b90c3b9590432d5090d236ad'

def verdict(c,a,catalog,stamp):
    r=a.get('result',{}); target=a.get('target_id'); q=c.get('candidates',{}).get(str(target)); actual=r.get('actual_route_ids'); expected=q.get('route_ids') if q else None
    errors=[]
    if c.get('map_sha256')!=MAP_SHA or c.get('drive_authorized') is not False or c.get('fingerprint')!=catalog.get('fingerprint'):errors.append('후보 지도 정보 불일치 — 후보 다시 계산')
    if not q:errors.append('선택 ID가 주행 시험 후보에 없음')
    if not isinstance(a.get('requested_at'),(float,int)) or not a['requested_at']>=stamp:errors.append('후보 계산 이후 새 경로 요청 필요')
    if a.get('reverse') is not False or r.get('success') is not True or r.get('code')!=0 or r.get('live_route_matched') is not True or r.get('auto_departure') is not False:errors.append('정차 상태 실제 경로 생성 미확인')
    if not expected or actual!=expected or actual[0]!=c.get('start_lanelet'):errors.append('실제 경로와 시험 후보 경로 불일치')
    try:
        p=r['start_xyz']; xy=c['xy']; d=float(r['remaining_distance_m']); g=r['goal']; points=catalog['points']; item=points[target]
        if type(target) is not int or target<0 or item['id']!=target or g!=item or g['lanelet_id']!=q['lanelet_id']:errors.append('목적지 데이터 불일치')
        if not all(math.isfinite(float(v)) for v in [p[0],p[1],xy[0],xy[1],d]) or math.hypot(p[0]-xy[0],p[1]-xy[1])>.5 or not 0<d<=170:errors.append('출발 위치 또는 경로 거리 불일치')
    except (KeyError,TypeError,ValueError,IndexError):errors.append('경로 좌표/거리 데이터 부족')
    return errors, actual, expected

def patch(s):
    if MARK in s:return s
    if '# ERP42_MAP_VIEW_RECOVERY_V1' not in s:raise RuntimeError('Expected map recovery UI missing; no change')
    start='    if trial_only and stop_points:\n        # Alternate selection UI'
    end='    with st.expander("좌표로 도로 목적지 선택"):'
    if s.count(start)!=1 or s.count(end)!=1:raise RuntimeError('UI list anchor mismatch')
    i=s.index(start);j=s.index(end,i)
    s=s[:i]+'''    # ERP42_TRIAL_ROUTE_MATCH_V1
    # Keep full map visible, but let user select a screened trial ID even in general mode.
    from erp42_trial_route_match_helper import verdict as trial_route_verdict
    try:
        from erp42_stop_goal_rules import trial_ids
        current_trial_ids = sorted(trial_ids(data, telemetry) & allowed_ids)
        trial_data = json.loads((APP / "erp42_trial_candidates.json").read_text())
    except (OSError, ValueError, KeyError, TypeError) as exc:
        current_trial_ids = []
        st.warning(f"주행 후보 다시 계산 필요: {exc}")
    if current_trial_ids:
        with st.expander("주행 시험 후보 목록에서 선택", expanded=True):
            st.caption("전체 지도는 유지됩니다. 아래 후보를 선택하면 실제 주행 범위와 대조할 수 있습니다.")
            choice = st.selectbox("주행 시험 목적지", current_trial_ids, index=None,
                placeholder="원하는 시험 목적지를 선택하세요",
                format_func=lambda i: f'ID {i} | {trial_data["candidates"][str(i)]["distance_estimate_m"]:.1f}m 예상 | 차로 {points[i]["lanelet_id"]}',
                key="erp42_trial_match_list_" + str(data.get("fingerprint")) + "_" + ",".join(map(str,current_trial_ids)))
            if st.button("선택한 후보 적용", key="erp42_trial_match_apply", disabled=choice is None):
                st.session_state["gogun_dynamic_target"] = choice
                st.session_state.pop("gogun_dynamic_result", None)
                st.session_state.pop("gogun_last_map_selection", None)
'''+s[j:]
    anchor='                scope = result.get("drive_scope", {})'
    if s.count(anchor)!=1:raise RuntimeError('UI result anchor mismatch')
    s=s.replace(anchor,'''                try:
                    candidate_path = APP / "erp42_trial_candidates.json"
                    attempt = json.loads((APP / "gogun_last_route_attempt.json").read_text())
                    if attempt.get("target_id") != selected_id or attempt.get("result", {}).get("actual_route_ids") != result.get("actual_route_ids"):
                        raise ValueError("다른 경로 요청이 기록됨")
                    errors, actual, expected = trial_route_verdict(json.loads(candidate_path.read_text()), attempt, data, candidate_path.stat().st_mtime)
                    if errors:
                        st.warning("주행 시험 범위 불일치 — 출발 금지: " + " / ".join(errors))
                        st.caption(f"실제 경로 {actual} | 예상 경로 {expected}")
                    else:
                        st.success("TRIAL ROUTE MATCH | 실제 경로와 시험 후보 일치 · 러너 안전 검사 및 수동 승인 별도 필요")
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    st.warning(f"주행 범위 확인 불가: {exc}")
                scope = result.get("drive_scope", {})''',1)
    compile(s,str(UI),'exec');return s

def atomic(p,b):
    fd,t=tempfile.mkstemp(prefix='.trial_match_',dir=p.parent)
    try:
        with os.fdopen(fd,'wb') as f:f.write(b)
        os.chmod(t,(p.stat().st_mode&0o777) if p.exists() else 0o644);os.replace(t,p)
    finally:Path(t).unlink(missing_ok=True)

def install():
    src=UI.read_text();out=patch(src);helper=APP/'erp42_trial_route_match_helper.py'
    import inspect
    h=('import math\nMAP_SHA='+repr(MAP_SHA)+'\n'+inspect.getsource(verdict)).encode();compile(h,str(helper),'exec')
    if out!=src or not helper.exists() or helper.read_bytes()!=h:
        backup=APP/('trial_route_match_backup_'+str(time.time_ns()));backup.mkdir();before={p:p.read_bytes() if p.exists() else None for p in (UI,helper)}
        for p,b in before.items():
            if b is not None:shutil.copy2(p,backup/p.name)
        if UI.read_text()!=src:raise RuntimeError('UI changed concurrently')
        try:atomic(helper,h);atomic(UI,out.encode())
        except BaseException:
            for p,b in before.items():
                if b is None:p.unlink(missing_ok=True)
                else:atomic(p,b)
            raise
        print('BACKUP:',backup)
    print('8501 TRIAL ROUTE MATCH UI READY | ORIGINAL MAP AND RED BUTTON PRESERVED')
    print('NO ROUTE OR VEHICLE COMMAND SENT')

def drive():
    p=APP/'erp42_trial_candidates.json';c=json.loads(p.read_text());a=json.loads((APP/'gogun_last_route_attempt.json').read_text());d=json.loads((APP/'dynamic_targets.json').read_text());errors,actual,expected=verdict(c,a,d,p.stat().st_mtime)
    print('TARGET:',a.get('target_id'),'ACTUAL ROUTE:',actual,'EXPECTED ROUTE:',expected,flush=True)
    if errors:raise RuntimeError(' / '.join(errors))
    if hashlib.sha256(RUNNER.read_bytes()).hexdigest()!=RUNNER_SHA:raise RuntimeError('Expected original V3 runner digest mismatch')
    print('TRIAL ROUTE MATCH | V3 LIVE SAFETY CHECK AND OPERATOR APPROVAL FOLLOW',flush=True)
    return subprocess.call([str(PY),'-u',str(RUNNER),'--sim-only-trial'])

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--drive',action='store_true');a=p.parse_args()
    try:
        if a.drive:drive()
        else:install()
    except (Exception,KeyboardInterrupt) as e:print('BLOCKED:',repr(e))
    finally:print('TERMINAL REMAINS OPEN')
