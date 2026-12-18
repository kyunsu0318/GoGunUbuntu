#!/usr/bin/env python3
"""UI-only recovery of the existing 8501 destination map. No ROS or vehicle calls."""
from pathlib import Path
import os, tempfile, shutil, time, re
APP = Path.home() / 'gogun_live_test/GoGunUbuntu/06_GoGun_Live/live_dynamic_destination.py'
MARK = '# ERP42_MAP_VIEW_RECOVERY_V1'

def patch(s):
    if MARK in s:
        compile(s, str(APP), 'exec')
        return s
    for mark in ('ERP42_LIVE_V4_CATALOGUE_FIX', 'ERP42_STOP_GOAL_FILTER_V1', 'ERP42_TRIAL_CANDIDATES_V1'):
        if mark not in s:
            raise RuntimeError('Expected installed UI marker missing: ' + mark)
    def replace(a,b):
        nonlocal s
        if s.count(a)!=1: raise RuntimeError('UI anchor mismatch: '+a[:100])
        s=s.replace(a,b,1)
    replace('options=[0, 5, 10, 20], value=10,','options=[0, 5, 10, 20], value=0,')
    replace('format_func=lambda x: "전체 후보" if x == 0 else str(x))','format_func=lambda x: "전체 후보" if x == 0 else str(x), key="erp42_map_spacing_recovery_v1")')
    replace('                size=4,\n                color="#16a34a",\n                opacity=0.55,','                size=9 if trial_only else 4,\n                color="#16a34a",\n                opacity=0.95 if trial_only else 0.55,')
    replace('    fig.update_layout(\n        clickmode="event+select"\n    )','''    # ERP42_MAP_VIEW_RECOVERY_V1
    view = st.radio("지도 보기", ["전체 지도", "현재 위치 + 목적지 후보"],
                    horizontal=True, key="erp42_map_view_recovery_v1")
    if st.button("지도 배율 초기화", key="erp42_map_reset_recovery_v1"):
        st.session_state["erp42_map_epoch_v1"] = st.session_state.get("erp42_map_epoch_v1", 0) + 1
        st.session_state.pop("gogun_last_map_selection", None)
    revision = "erp42-map-recovery-v1:" + view + ":" + str(st.session_state.get("erp42_map_epoch_v1", 0))
    fig.update_layout(clickmode="event+select", uirevision=revision,
                      dragmode="pan")
    fig.update_xaxes(range=None, autorange=True)
    fig.update_yaxes(range=None, autorange=True)
    if view == "현재 위치 + 목적지 후보":
        # Include every displayed trial destination and the current car, not just the car.
        # General-map mode keeps full bounds, avoiding an expensive full-catalogue fit.
        if trial_only and display_points:
            xs = [float(p["x"]) for p in display_points]
            ys = [float(p["y"]) for p in display_points]
            if telemetry.get("localization_fresh") and telemetry.get("frame") == "map":
                xs.append(float(telemetry["x"])); ys.append(float(telemetry["y"]))
            if all(math.isfinite(v) for v in xs + ys):
                fig.update_xaxes(range=[min(xs)-20, max(xs)+20], autorange=False)
                fig.update_yaxes(range=[min(ys)-20, max(ys)+20], autorange=False)
        else:
            st.caption("일반 지도 모드에서는 전체 지도 범위를 사용합니다.")
'''.rstrip())
    old='key="gogun_stop_map_v1_" + str(data.get("fingerprint")) + ("_trial" if trial_only else "_general"),'
    replace(old,'key="gogun_stop_map_recovery_v1_" + str(data.get("fingerprint")) + ("_trial" if trial_only else "_general") + revision,')
    replace('    with st.expander("좌표로 도로 목적지 선택"):', '''    if trial_only and stop_points:
        # Alternate selection UI for small or overlapping map markers. Same allowed_ids gate.
        trial_choices = sorted(p["id"] for p in stop_points)
        with st.expander("주행 시험 후보 목록에서 선택"):
            choice = st.selectbox("목적지 후보", trial_choices, index=None,
                placeholder="원하는 목적지를 선택하세요",
                format_func=lambda i: f'ID {i} | X {points[i]["x"]:.2f} / Y {points[i]["y"]:.2f} | 차로 {points[i]["lanelet_id"]}',
                key="erp42_trial_list_" + str(data.get("fingerprint")) + "_" + ",".join(map(str, trial_choices)))
            if st.button("선택한 후보 적용", key="erp42_trial_list_apply_v1", disabled=choice is None):
                if choice in allowed_ids:
                    st.session_state["gogun_dynamic_target"] = choice
    with st.expander("좌표로 도로 목적지 선택"):''')
    compile(s,str(APP),'exec')
    return s

def main():
    src=APP.read_text(encoding='utf-8')
    out=patch(src)
    if out!=src:
        backup=APP.with_name(APP.name+'.map_recovery_backup_'+str(time.time_ns()))
        shutil.copy2(APP,backup)
        fd,tmp=tempfile.mkstemp(prefix='.map_recovery_',suffix='.tmp',dir=APP.parent)
        try:
            with os.fdopen(fd,'w',encoding='utf-8') as f: f.write(out)
            os.chmod(tmp,APP.stat().st_mode & 0o777)
            if APP.read_text(encoding='utf-8')!=src: raise RuntimeError('UI changed concurrently; no overwrite')
            os.replace(tmp,APP)
        finally: Path(tmp).unlink(missing_ok=True)
        print('BACKUP:',backup)
    print('8501 MAP VIEW RECOVERED | FULL MAP DEFAULT | ALL TRIAL POINTS DEFAULT')
    print('MAP/ROUTE/VEHICLE COMMAND SENT: NO | TERMINAL REMAINS OPEN')

if __name__=='__main__':
    try: main()
    except Exception as e:
        print('UI RECOVERY BLOCKED:',repr(e))
        raise SystemExit(1)
