#!/usr/bin/env python3
"""UI-only patch: manual refresh by default, optional LIVE polling. No ROS calls."""
from pathlib import Path
import os
import shutil
import tempfile
import time

APP = Path.home() / 'gogun_live_test/GoGunUbuntu/06_GoGun_Live/app.py'
OLD = '    st.fragment(run_every=1)(live_panel)()'
MARK = '# ERP42_LIVE_MAP_STABLE_V1'
NEW = '''    # ERP42_LIVE_MAP_STABLE_V1
    auto_refresh = st.sidebar.checkbox("LIVE 화면 자동 갱신 (1초)", value=False,
                                       key="erp42_live_auto_refresh_v1")
    st.sidebar.button("현재 위치 및 지도 새로고침", key="erp42_live_manual_refresh_v1")
    if auto_refresh:
        st.sidebar.caption("자동 갱신 중 · 목적지 선택 시 끄세요.")
        st.fragment(run_every=1)(live_panel)()
    else:
        st.sidebar.caption("지도 고정 · 마지막 조회 화면입니다. 최신 위치는 새로고침하세요.")
        live_panel()'''

def patch(source):
    if MARK in source:
        if NEW not in source:
            raise RuntimeError('Existing patch differs; no changes made')
        return source
    if source.count(OLD) != 1 or 'from live_panel import live_panel' not in source:
        raise RuntimeError('Unexpected LIVE app source; no changes made')
    out = source.replace(OLD, NEW, 1)
    compile(out, 'app.py', 'exec')
    return out

def main():
    src = APP.read_text(encoding='utf-8')
    out = patch(src)
    if src != out:
        backup = APP.with_name('app.py.map_stability_backup_' + str(time.time_ns()))
        shutil.copy2(APP, backup)
        fd, tmp = tempfile.mkstemp(prefix='.app_map_stable_', suffix='.tmp', dir=APP.parent)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as f:
                f.write(out)
            os.chmod(tmp, APP.stat().st_mode & 0o777)
            if APP.read_text(encoding='utf-8') != src:
                raise RuntimeError('App changed concurrently; no overwrite')
            os.replace(tmp, APP)
        finally:
            Path(tmp).unlink(missing_ok=True)
        print('BACKUP:', backup)
    print('8501 LIVE MAP STABILITY PATCH READY')
    print('AUTO REFRESH DEFAULT: OFF | MANUAL REFRESH AVAILABLE')
    print('ROS/MORAI/ROUTE/VEHICLE COMMAND SENT: NO')

if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print('PATCH BLOCKED:', repr(exc))
        raise SystemExit(1)
