import math
import time
from datetime import datetime

import folium
import streamlit as st
from streamlit_folium import st_folium

st.set_page_config(page_title="이동식 EV 충전 서비스", page_icon="⚡", layout="wide")

DEFAULT_LOCATION = (36.6284, 127.4578)
TRAVEL_SECONDS = 12
# 시연용 가속 충전: 1초에 SOC 1% 증가. 실제 충전 속도가 아닙니다.
CHARGE_PERCENT_PER_SECOND = 1.0


def initialize():
    defaults = {
        "destination": None,
        "phase": "IDLE",
        "phase_started": None,
        "soc_start": 25,
        "soc": 25.0,
        "target_soc": 80,
        "last_updated": time.time(),
        "request_id": None,
        "notified": False,
    }
    for key, value in defaults.items():
        if key not in st.session_state:
            st.session_state[key] = value


def advance():
    now = time.time()
    s = st.session_state
    elapsed = max(0, now - s.last_updated)
    if s.phase == "DRIVING" and now - s.phase_started >= TRAVEL_SECONDS:
        s.phase = "ARRIVED"
        s.phase_started = now
    elif s.phase == "CHARGING":
        s.soc = min(float(s.target_soc), s.soc + elapsed * CHARGE_PERCENT_PER_SECOND)
        if s.soc >= s.target_soc:
            s.phase = "COMPLETED"
            s.phase_started = now
    s.last_updated = now


def call_vehicle():
    s = st.session_state
    s.phase = "DRIVING"
    s.phase_started = time.time()
    s.last_updated = s.phase_started
    s.soc = float(s.soc_start)
    s.request_id = datetime.now().strftime("EV-%Y%m%d-%H%M%S")
    s.notified = False


def start_charging():
    s = st.session_state
    s.phase = "CHARGING"
    s.phase_started = time.time()
    s.last_updated = s.phase_started


def reset():
    s = st.session_state
    s.phase = "IDLE"
    s.phase_started = None
    s.soc = float(s.soc_start)
    s.last_updated = time.time()
    s.request_id = None
    s.notified = False


initialize()
advance()
s = st.session_state
st.title("⚡ 이동식 전기차 충전 서비스")
st.caption("독립형 UI 데모 · 지도 좌표 선택 / 가상 차량 호출 / 충전 상태 / 완료 알림")
st.info("현재 버전은 시뮬레이션입니다. 실제 차량 이동, 충전기, MORAI, Autoware 또는 ROS 2와 연결되지 않았습니다.")

left, right = st.columns([1.7, 1], gap="large")
with left:
    st.subheader("📍 충전 위치 선택")
    center = DEFAULT_LOCATION
    m = folium.Map(location=center, zoom_start=15, control_scale=True)
    if s.destination:
        folium.Marker(
            location=[s.destination["lat"], s.destination["lng"]],
            tooltip="선택한 충전 위치",
            icon=folium.Icon(color="green", icon="flash", prefix="glyphicon"),
        ).add_to(m)
    result = st_folium(m, height=460, use_container_width=True, key="location_map")
    clicked = result.get("last_clicked") if result else None
    if clicked and s.phase == "IDLE":
        point = {"lat": round(clicked["lat"], 7), "lng": round(clicked["lng"], 7)}
        if point != s.destination:
            s.destination = point
            st.rerun()
    if s.destination:
        st.success(f"선택한 좌표: 위도 {s.destination['lat']:.7f}, 경도 {s.destination['lng']:.7f}")
    else:
        st.warning("지도에서 충전을 요청할 위치를 클릭하세요.")
    st.caption("지도 선택은 호출 전 대기 상태에서만 변경할 수 있습니다. 지도 좌표는 WGS84 위도·경도입니다.")

with right:
    st.subheader("🚙 서비스 요청")
    if s.phase == "IDLE":
        s.soc_start = st.slider("초기 배터리 잔량 (%)", 0, 99, s.soc_start)
        s.target_soc = st.slider("목표 충전량 (%)", s.soc_start + 1, 100, max(s.soc_start + 1, s.target_soc))
        s.soc = float(s.soc_start)
        if st.button("🚗 충전 차량 호출", type="primary", use_container_width=True, disabled=s.destination is None):
            call_vehicle()
            st.rerun()
    else:
        st.write(f"요청 번호: `{s.request_id}`")
        st.write(f"목표 충전량: **{s.target_soc}%**")
    labels = {
        "IDLE": "호출 대기", "DRIVING": "차량 이동 중", "ARRIVED": "차량 도착",
        "CHARGING": "충전 중", "PAUSED": "충전 일시 중지", "COMPLETED": "충전 완료",
    }
    st.metric("현재 서비스 상태", labels[s.phase])
    if s.phase == "DRIVING":
        remain = max(0, math.ceil(TRAVEL_SECONDS - (time.time() - s.phase_started)))
        st.progress(min(1.0, (TRAVEL_SECONDS - remain) / TRAVEL_SECONDS))
        st.write(f"차량 도착까지 약 **{remain}초** (데모)")
    elif s.phase == "ARRIVED":
        st.success("차량이 목적지에 도착했습니다. 충전을 시작하세요.")
        if st.button("⚡ 충전 시작", type="primary", use_container_width=True):
            start_charging()
            st.rerun()
    elif s.phase == "CHARGING":
        if st.button("⏸ 충전 일시 중지", use_container_width=True):
            s.phase = "PAUSED"
            st.rerun()
    elif s.phase == "PAUSED":
        if st.button("▶ 충전 재개", type="primary", use_container_width=True):
            s.phase = "CHARGING"
            s.last_updated = time.time()
            st.rerun()
    if s.phase != "IDLE":
        if st.button("🔄 새 요청 / 초기화", use_container_width=True):
            reset()
            st.rerun()

st.divider()
st.subheader("🔋 충전 현황")
metric1, metric2, metric3 = st.columns(3)
metric1.metric("현재 SOC", f"{s.soc:.1f}%")
metric2.metric("목표 SOC", f"{s.target_soc}%")
if s.phase == "CHARGING":
    remaining = math.ceil((s.target_soc - s.soc) / CHARGE_PERCENT_PER_SECOND)
    metric3.metric("예상 완료", f"{remaining}초 (데모)")
else:
    metric3.metric("충전 상태", labels[s.phase])

st.progress(min(1.0, s.soc / 100.0), text=f"배터리 충전량 {s.soc:.1f}% / 100%")
if s.phase == "COMPLETED":
    if not s.notified:
        st.toast("목표 충전량에 도달했습니다!", icon="🎉")
        s.notified = True
    st.success(f"🎉 충전 완료! 목표 충전량 {s.target_soc}%에 도달했습니다.")
    st.balloons()
elif s.phase == "CHARGING":
    st.info("충전이 진행 중입니다. 충전 속도는 시연을 위해 가속되어 있습니다.")
else:
    st.caption("차량 도착 후 '충전 시작' 버튼을 누르면 가상 배터리 잔량이 증가합니다.")

# 실행 중일 때만 UI를 주기적으로 새로 그립니다.
if s.phase in ("DRIVING", "CHARGING"):
    time.sleep(1)
    st.rerun()
