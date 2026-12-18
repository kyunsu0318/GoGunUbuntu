#!/usr/bin/env python3
"""Restore the original red request form even when no valid goal is selected.
UI only: no ROS calls, no route clearing, no vehicle commands.
"""
from pathlib import Path
import os, shutil, tempfile, time

UI = Path.home() / 'gogun_live_test/GoGunUbuntu/06_GoGun_Live/live_dynamic_destination.py'
MARK = '# ERP42_PERSISTENT_RED_REQUEST_V1'

def patch(s):
    if MARK in s:
        compile(s, str(UI), 'exec')
        return s
    for tag in ('ERP42_LIVE_V4_CATALOGUE_FIX', 'ERP42_STOP_GOAL_FILTER_V1', 'ERP42_TRIAL_CANDIDATES_V1', 'ERP42_MAP_VIEW_RECOVERY_V1'):
        if tag not in s:
            raise RuntimeError('Expected installed UI marker missing: ' + tag)
    def replace(a,b):
        nonlocal s
        if s.count(a)!=1:
            raise RuntimeError('UI anchor mismatch: '+a[:100])
        s=s.replace(a,b,1)
    # Preserve the original live submit handler verbatim. The no-goal form has
    # a separate key and never invokes call_router, even if pressed.
    replace('    st.subheader("실시간 목적지 선택")', '''    st.subheader("실시간 목적지 선택")
    # ERP42_PERSISTENT_RED_REQUEST_V1
    def show_request_without_goal(message):
        st.info(message)
        a, b, c = st.columns(3)
        a.metric("목적지 X", "—")
        b.metric("목적지 Y", "—")
        c.metric("목적지 Z", "—")
        with st.form("gogun_dynamic_request_no_goal"):
            st.number_input("현재 고객 배터리 (%)", min_value=0, max_value=99, value=20)
            st.number_input("목표 충전량 (%)", min_value=1, max_value=100, value=80)
            st.checkbox("MORAI 시뮬레이션 시험이며 차량 정차 및 퍼즈 상태를 유지합니다.",
                        key="erp42_confirm_no_goal", disabled=True)
            clicked = st.form_submit_button("충전 차량 호출 및 새 경로 생성",
                                            type="primary", use_container_width=True)
        if clicked:
            st.warning("먼저 지도 또는 후보 목록에서 유효한 목적지를 선택하세요. 경로 요청은 전송되지 않았습니다.")
'''.rstrip())
    replace('''        st.plotly_chart(
            fig,
            use_container_width=True,
        )

        return''','''        st.plotly_chart(
            fig,
            use_container_width=True,
        )
        show_request_without_goal("목적지 후보 확인 필요: 주행 후보를 다시 계산하거나 시험 후보만 표시를 해제하세요. 실제 주행 승인은 별도입니다.")
        return''')
    replace('''        st.info("지도에서 목적지를 선택하세요.")
        return''','''        show_request_without_goal("지도 또는 후보 목록에서 목적지를 선택하세요.")
        return''')
    # Restore the familiar full-catalogue display as the initial view. The
    # catalogue stopping filter and the runner's independent approval stay on.
    replace('value=True, key="erp42_trial_only_v1"','value=False, key="erp42_trial_only_persistent_form_v1"')
    # Do not replay the preceding plot selection after choosing a list entry.
    if '# ERP42_TRIAL_ROUTE_MATCH_V1' in s:
        replace('''                st.session_state["gogun_dynamic_target"] = choice
                st.session_state.pop("gogun_dynamic_result", None)
                st.session_state.pop("gogun_last_map_selection", None)''','''                st.session_state["gogun_dynamic_target"] = choice
                st.session_state.pop("gogun_dynamic_result", None)''')
    compile(s,str(UI),'exec')
    return s

def main():
    old=UI.read_text(encoding='utf-8'); new=patch(old)
    if old!=new:
        backup=UI.with_name(UI.name+'.red_button_backup_'+str(time.time_ns()))
        shutil.copy2(UI, backup)
        fd,tmp=tempfile.mkstemp(prefix='.red_button_',dir=UI.parent)
        try:
            with os.fdopen(fd,'w',encoding='utf-8') as f: f.write(new)
            os.chmod(tmp,UI.stat().st_mode & 0o777)
            if UI.read_text(encoding='utf-8')!=old: raise RuntimeError('UI changed concurrently')
            os.replace(tmp,UI)
        finally: Path(tmp).unlink(missing_ok=True)
        print('BACKUP:',backup)
    print('8501 RED REQUEST FORM RESTORED | ALWAYS VISIBLE')
    print('NO GOAL: RED BUTTON DISPLAYS WARNING ONLY')
    print('FULL MAP DEFAULT | EXISTING STOP FILTER AND ROUTE HANDLER PRESERVED')

if __name__=='__main__':
    try: main()
    except Exception as exc: print('UI PATCH BLOCKED:',repr(exc))
    finally: print('NO ROUTE OR VEHICLE COMMAND SENT | TERMINAL REMAINS OPEN')
