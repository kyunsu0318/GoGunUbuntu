import os
import math
import requests
import streamlit as st
import plotly.graph_objects as go

BASE = os.getenv("GOGUN_BRIDGE_URL", "http://127.0.0.1:8765").rstrip("/")
EXPECTED_FRAME = os.getenv("GOGUN_FRAME", "map")


def _number(value, digits=2, suffix=""):
    if value is None:
        return "—"
    try:
        value = float(value)
        if not math.isfinite(value):
            return "—"
        return f"{value:.{digits}f}{suffix}"
    except (TypeError, ValueError):
        return "—"


# GOGUN_LIVE_LANELET_MAP_V3
@st.cache_data(show_spinner=False)
def _load_gogun_map_v3(filename, modified_ns):
    import json
    from pathlib import Path
    return json.loads(Path(filename).read_text())


def live_panel():
    st.title("⚡ GoGun | MORAI LIVE 관제")
    st.caption(
        "ROS 2 실시간 데이터 연동 · 읽기 전용 · 차량 제어 및 자동 출발 기능 비활성화"
    )

    try:
        health = requests.get(BASE + "/health", timeout=1.5)
        health.raise_for_status()
        data = requests.get(BASE + "/telemetry", timeout=1.5)
        data.raise_for_status()
        d = data.json()
    except (requests.RequestException, ValueError) as exc:
        st.error(f"ROS 2 브리지에 연결할 수 없습니다: {exc}")
        st.info(
            "ROS 2 환경을 source한 터미널에서 `python3 bridge.py`를 실행했는지 확인하세요."
        )
        return

    morai = d.get("morai") or {}
    perception = d.get("perception") or {}
    localization_fresh = bool(d.get("localization_fresh"))
    map_fresh = bool(d.get("fresh")) and d.get("frame") == EXPECTED_FRAME
    morai_fresh = bool(d.get("morai_fresh"))
    route_fresh = bool(d.get("route_fresh"))
    route_frame = d.get("route_frame", "")

    status_cols = st.columns(3)
    status_cols[0].metric(
        "ROS 2 브리지",
        "연결됨" if d.get("bridge") == "ok" else "확인 필요",
    )
    status_cols[1].metric(
        "MORAI 차량 상태",
        "수신 중" if morai_fresh else "미수신 / 오래된 데이터",
    )
    status_cols[2].metric(
        "Autoware 지도 위치",
        "정상" if map_fresh else "미확인",
    )

    st.divider()
    st.subheader("실시간 차량 상태")

    speed_value = (
        morai.get("speed_kmh")
        if morai_fresh
        else d.get("speed")
    )
    speed_source = (
        "MORAI /ego_vehicle_status"
        if morai_fresh and morai.get("speed_kmh") is not None
        else d.get("speed_source") or "속도 데이터 미수신"
    )

    a, b, c, e = st.columns(4)
    a.metric("차량 속도", _number(speed_value, 2, " km/h"))
    b.metric("브레이크", _number(morai.get("brake") if morai_fresh else None, 2))
    c.metric(
        "전륜 조향각",
        _number(morai.get("front_steer_angle") if morai_fresh else None, 3, " rad"),
    )
    e.metric(
        "횡방향 오차 (CTE)",
        _number(morai.get("cross_track_error") if morai_fresh else None, 3, " m"),
    )
    st.caption(f"속도 데이터 출처: {speed_source}")

    with st.expander("차량 위치 및 주행 상태 상세", expanded=True):
        left, right = st.columns(2)
        with left:
            st.markdown("**MORAI 차량 피드백**")
            if morai_fresh:
                st.write(f"- 좌표계: `{morai.get('frame', '미확인')}`")
                st.write(
                    f"- 위치: X {_number(morai.get('x'))} / "
                    f"Y {_number(morai.get('y'))} / Z {_number(morai.get('z'))} m"
                )
                st.write(f"- Heading: {_number(morai.get('heading'), 2)}")
                st.write(f"- 가속 페달: {_number(morai.get('accel'), 3)}")
                st.write(f"- 브레이크: {_number(morai.get('brake'), 3)}")
                st.write(
                    f"- 후륜 조향각: "
                    f"{_number(morai.get('rear_steer_angle'), 3)} rad"
                )
                st.write(
                    f"- 좌/우 차선 경계 거리: "
                    f"{_number(morai.get('distance_left_lane_boundary'))} m / "
                    f"{_number(morai.get('distance_right_lane_boundary'))} m"
                )
            else:
                st.warning("`/ego_vehicle_status` 데이터를 수신하지 못했습니다.")

        with right:
            st.markdown("**Autoware 위치추정**")
            if localization_fresh:
                st.write(f"- Frame: `{d.get('frame') or '미확인'}`")
                st.write(
                    f"- 위치: X {_number(d.get('x'))} / "
                    f"Y {_number(d.get('y'))} m"
                )
                st.write(
                    "- 지도 프레임 일치: "
                    + ("확인됨" if map_fresh else "아직 확인되지 않음")
                )
            else:
                st.warning("`/localization/kinematic_state` 데이터를 수신하지 못했습니다.")

    st.divider()
    st.subheader("인지 상태")
    p1, p2, p3 = st.columns(3)
    for col, key, label in (
        (p1, "lane", "차선"),
        (p2, "signal", "신호등"),
        (p3, "obstacle", "장애물"),
    ):
        col.metric(
            label,
            str(perception.get(key, "미수신"))
            if d.get("perception_fresh")
            else "미연결",
        )
    if not d.get("perception_fresh"):
        st.caption(
            "인지 상태는 `/gogun/perception_status` 프로젝트 인터페이스가 "
            "연결되기 전까지 표시되지 않습니다."
        )

    # GOGUN_LIVE_REQUEST_V1
    # Dynamic destination form replaces the unused old live_request import.
    # GOGUN_ROUTE_BINDING_V1
    from live_route_binding import render_route_binding

    st.divider()
    st.subheader("Autoware 주행 경로")
    fig = go.Figure()
    # Static visualization only. Never used for routing or vehicle commands.
    from pathlib import Path
    try:
        map_path = Path(__file__).parent / "live_lanelet_map.json"
        road_map = _load_gogun_map_v3(str(map_path), map_path.stat().st_mtime_ns)
        if road_map.get("frame") == EXPECTED_FRAME:
            colors = {"left_lane_bound": "#8997aa", "right_lane_bound": "#8997aa",
                      "center_lane_line": "#52627a", "stop_lines": "#eab308",
                      "road_lanelets": "#8997aa"}
            labels = {"left_lane_bound": "좌측 차선 경계", "right_lane_bound": "우측 차선 경계",
                      "center_lane_line": "중앙선", "stop_lines": "정지선", "road_lanelets": "도로 외곽"}
            for name, lines in road_map["layers"].items():
                mx, my = [], []
                for line in lines:
                    mx.extend([p[0] for p in line] + [None])
                    my.extend([p[1] for p in line] + [None])
                if mx:
                    fig.add_trace(go.Scattergl(x=mx, y=my, mode="lines",
                        line=dict(color=colors.get(name,"#8997aa"), width=1),
                        name=labels.get(name,name), hoverinfo="skip"))
            detail = "차선 경계" if road_map["mode"] == "lane_detail" else "도로 외곽 요약"
            st.caption(f"K-City Lanelet2 · {detail} · 표시 단순화 {road_map['tolerance_m']} m · 정적 지도")
    except (OSError, ValueError, KeyError, TypeError):
        st.caption("K-City 지도 데이터 미확인")


    if route_fresh and route_frame == EXPECTED_FRAME:
        route = d.get("route") or []
        if route:
            fig.add_trace(
                go.Scatter(
                    x=[p[0] for p in route],
                    y=[p[1] for p in route],
                    mode="lines",
                    line=dict(width=4),
                    name="Autoware planning trajectory",
                )
            )
    elif route_fresh:
        st.warning(
            f"경로 좌표계 `{route_frame}`가 기대 프레임 "
            f"`{EXPECTED_FRAME}`와 달라 지도에 표시하지 않았습니다."
        )

    if map_fresh:
        fig.add_trace(
            go.Scatter(
                x=[d["x"]],
                y=[d["y"]],
                mode="markers",
                marker=dict(size=16, symbol="circle"),
                name="Autoware localization",
            )
        )

    goal = d.get("goal")
    if goal and goal.get("frame_id") == EXPECTED_FRAME:
        fig.add_trace(
            go.Scatter(
                x=[goal["x"]],
                y=[goal["y"]],
                mode="markers",
                marker=dict(size=15, symbol="x"),
                name="RViz marker goal (visual only)",
            )
        )

    fig.update_layout(
        template="plotly_dark",
        height=480,
        margin=dict(l=15, r=15, t=15, b=15),
        yaxis=dict(scaleanchor="x"),
        uirevision="gogun-live-map",
        legend=dict(orientation="h", y=-0.15),
    )
    # GOGUN_DYNAMIC_DESTINATION_V1
    from live_dynamic_destination import render_dynamic_destination
    render_dynamic_destination(fig, BASE, d)
    render_route_binding()

    if not map_fresh and not (route_fresh and route_frame == EXPECTED_FRAME):
        st.info(
            "현재 지도 프레임과 일치하는 위치/경로가 없습니다. "
            "CSV 경로는 실제 지도 좌표로 검증되지 않았으므로 LIVE 지도에 "
            "겹쳐 표시하지 않습니다."
        )

    st.divider()
    st.subheader("연동 안전 상태")
    st.success("차량 제어 명령 발행: 비활성화")
    st.success("Autoware 목적지 전송 및 자동 출발: 비활성화")
    st.caption(
        "현재 LIVE 연동은 차량 상태와 계획 경로를 웹앱에 표시하는 단계입니다. "
        "목적지 전송은 K-City CSV 좌표와 Autoware map 좌표 변환, "
        "정차 후보 및 Autoware 경로 설정 인터페이스를 검증한 뒤 별도 구현합니다."
    )

    sources = d.get("sources") or {}
    with st.expander("ROS 2 구독 정보"):
        st.code(
            "\n".join(
                [
                    f"Odometry: {sources.get('odometry_topic', '—')}",
                    f"MORAI status: {sources.get('morai_status_topic', '—')}",
                    f"MORAI message available: {sources.get('morai_status_type_available', False)}",
                    f"Trajectory: {sources.get('trajectory_topic', '—')}",
                    f"Trajectory message available: {sources.get('trajectory_type_available', False)}",
                    f"Expected map frame: {d.get('expected_frame', EXPECTED_FRAME)}",
                    f"Bridge URL: {BASE}",
                ]
            ),
            language="text",
        )

    for name, label in (("RVIZ2", "RViz2"), ("MORAI", "MORAI")):
        url = os.getenv(f"GOGUN_{name}_STREAM", "")
        st.subheader(f"{label} 화면")
        if url:
            st.image(url)
        else:
            st.info("화면 스트리밍 URL 미설정 (별도 영상 송출기 필요)")
