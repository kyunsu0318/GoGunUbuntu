"""Reconstructed virtual charging UI; not an exact copy of the local final file.

Consumes read-only route/telemetry + a successful trial report. It does not
dispatch, call Autoware services, change gear or contact a payment provider.
"""
import json
import os
import time
import uuid
from pathlib import Path

import requests
import streamlit as st
from charge_model import advance_soc, mock_receipt, validate_soc, verify_report

APP = Path(__file__).resolve().parent
BASE = os.getenv("GOGUN_BRIDGE_URL", "http://127.0.0.1:8765").rstrip("/")
REPORT_DIR = Path(os.getenv("GOGUN_REPORT_DIR", str(Path.home())))

def save_job(job):
    folder = APP / "live_requests"
    folder.mkdir(exist_ok=True)
    request = str(job["request_id"])
    if uuid.UUID(request).hex != request.replace("-", ""):
        raise ValueError("Invalid request ID")
    path = folder / (request + ".json")
    temp = path.with_name(path.name + "." + uuid.uuid4().hex + ".tmp")
    temp.write_text(json.dumps(job, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    temp.replace(path)
    st.session_state["gogun_last_live_request"] = job
    return job

def load_latest_job():
    paths = sorted((APP / "live_requests").glob("*.json"), key=lambda p: p.stat().st_mtime_ns, reverse=True)
    if not paths:
        return None
    # Do not pick an older, successful job if the current record is unreadable.
    try:
        return json.loads(paths[0].read_text(encoding="utf-8"))
    except (OSError, ValueError):
        st.warning("최신 충전 요청 파일 확인 필요")
        return None

def verify_arrival(job, route):
    reports = sorted(REPORT_DIR.glob("city30_autoware_commissioning_*.json"), reverse=True)
    if not reports:
        raise ValueError("주행 도착 결과 파일 없음")
    report_path = reports[0]
    report_time = int(report_path.stem.rsplit("_", 1)[-1]) / 1e9
    report = json.loads(report_path.read_text())
    response = requests.get(BASE + "/telemetry", timeout=1.5)
    response.raise_for_status()
    return verify_report(job, report, route, response.json(), report_time, time.time())

def render_charge_service(job, route):
    try:
        initial, target = validate_soc(job["initial_soc"], job["target_soc"])
        proof = verify_arrival(job, route)
        now = time.time()
        job = dict(job)
        phase = job.get("phase")
        if phase in ("REQUEST_ACCEPTED", "ROUTE_MATCHED"):
            job.update(phase="ARRIVAL_CONFIRMED", arrival_confirmed_at=now,
                       arrival_evidence=proof, virtual_charging=True, dispatch_enabled=False,
                       current_soc=initial)
            job = save_job(job)
            phase = job["phase"]
        st.success("ARRIVAL_CONFIRMED | 목적지 도착 및 안전 정차 기록 확인")
        a, b = st.columns(2)
        a.metric("목적지 도착 오차", f"{proof['arrival_error_m']:.3f} m")
        b.metric("최종 차량 속도", f"{proof['final_speed_kmh']:.5f} km/h")
        st.subheader("GoGun 가상 충전 서비스")
        if phase == "ARRIVAL_CONFIRMED":
            if st.button("가상 충전 시작", key="charge_" + job["request_id"], use_container_width=True):
                job.update(phase="CHARGING", charging_started_at=now, charge_sample_at=now)
                job = save_job(job)
        elif phase == "CHARGING":
            # An interrupted/stale refresh never adds offline elapsed time.
            dt = now - float(job["charge_sample_at"])
            if not 0 <= dt <= 3:
                dt = 0
                st.info("연속 데이터가 끊겨 해당 구간 충전량은 증가시키지 않았습니다.")
            soc = advance_soc(initial, target, job["current_soc"], dt)
            job.update(current_soc=soc, charge_sample_at=now)
            if soc == target:
                job.update(phase="CHARGING_COMPLETE", charging_completed_at=now)
            job = save_job(job)
        elif phase not in ("CHARGING_COMPLETE", "PAYMENT_COMPLETE"):
            raise ValueError("충전 서비스 상태 미확인")
        soc = float(job.get("current_soc", initial))
        a, b, c = st.columns(3)
        a.metric("초기 SOC", f"{initial:.0f}%")
        b.metric("현재 SOC", f"{soc:.0f}%")
        c.metric("목표 SOC", f"{target:.0f}%")
        st.progress(soc / 100)
        if job["phase"] == "CHARGING_COMPLETE":
            receipt = mock_receipt(job["request_id"], initial, target, soc)
            st.success("CHARGING_COMPLETE | 목표 충전량 달성")
            st.write(f"가상 충전량 {receipt['kwh']:.2f} kWh · 모의 요금 {receipt['amount_krw']:,}원")
            if st.button("모의 결제 완료", key="pay_" + job["request_id"], use_container_width=True):
                job.update(phase="PAYMENT_COMPLETE", receipt=receipt, paid_at=now)
                job = save_job(job)
        if job["phase"] == "PAYMENT_COMPLETE":
            st.success(f"PAYMENT_COMPLETE | 모의 결제 영수증 {job['receipt']['amount_krw']:,}원")
        elif job["phase"] == "CHARGING":
            st.info("CHARGING | 가상 충전 진행 중 · LIVE 자동 갱신(1초) 필요")
        st.caption("MORAI 전용 가상 SOC 및 모의 결제 · 실제 충전, 결제, 제어 명령 없음")
    except (OSError, ValueError, KeyError, TypeError, requests.RequestException) as exc:
        # Stop accumulating time when the arrival evidence becomes invalid.
        if job.get("phase") == "CHARGING":
            try:
                job = dict(job, charge_sample_at=None, phase="ARRIVAL_CONFIRMED")
                save_job(job)
            except (OSError, ValueError, TypeError):
                pass
        st.warning(f"충전 조건 미충족: {exc}")
