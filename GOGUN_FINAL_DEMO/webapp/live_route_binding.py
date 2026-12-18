import json
import math
import time
from pathlib import Path

import streamlit as st
# GOGUN_ARRIVAL_SERVICE_V1
from live_charge_service import (
    load_latest_job,
    render_charge_service,
)


APP = Path(__file__).parent


def render_route_binding():

    st.divider()
    st.subheader("Autoware 배차 경로 연동")

    try:

        route = json.loads(
            (APP / "gogun_route_status.json")
            .read_text(encoding="utf-8")
        )

        if (
            time.time() - route["updated_at"] > 3
            or not route.get("connected")
        ):
            st.warning("Autoware 경로 연결 미확인")
            return

    except (OSError, ValueError, KeyError):
        st.warning("경로 상태 수신 대기")
        return

    state = route.get("route_state", "UNKNOWN")

    a, b = st.columns(2)

    a.metric("Autoware 경로 상태", state)
    b.metric(
        "경로 구간 수",
        route.get("segment_count", 0),
    )

    goal = route.get("goal")

    if not goal:
        st.warning("실제 Autoware 목적지 미수신")
        return

    st.caption(
        f'실제 목적지: X {goal["x"]:.3f} / '
        f'Y {goal["y"]:.3f} m'
    )

    job = load_latest_job()

    if not job:
        st.info("상단에서 충전 차량 호출 요청을 하세요.")
        return

    target = job["goal"]

    distance = math.hypot(
        target["x"] - goal["x"],
        target["y"] - goal["y"],
    )

    yaw_error = abs(
        math.atan2(
            math.sin(target["yaw"] - goal["yaw"]),
            math.cos(target["yaw"] - goal["yaw"]),
        )
    )

    match = (
        target["frame_id"] == goal["frame_id"] == "map"
        and distance <= 0.2
        and abs(target["z"] - goal["z"]) <= 0.5
        and yaw_error <= math.radians(5)
    )

    a, b = st.columns(2)

    a.metric(
        "목적지 위치 차이",
        f"{distance:.4f} m",
    )

    b.metric(
        "목적지 방향 차이",
        f"{math.degrees(yaw_error):.2f}°",
    )

    if state == "SET" and match:

        if job.get("phase") == "REQUEST_ACCEPTED":

            updated = dict(job)

            updated["phase"] = "ROUTE_MATCHED"
            updated["route_matched"] = True
            updated["route_matched_at"] = time.time()
            updated["route_source"] = (
                "/planning/mission_planning/route"
            )

            path = (
                APP
                / "live_requests"
                / (job["request_id"] + ".json")
            )

            temp = path.with_suffix(".tmp")

            try:

                temp.write_text(
                    json.dumps(
                        updated,
                        ensure_ascii=False,
                        indent=2,
                    ),
                    encoding="utf-8",
                )

                temp.replace(path)

                st.session_state[
                    "gogun_last_live_request"
                ] = updated

            except OSError as exc:
                st.error(f"경로 연결 저장 실패: {exc}")
                return

        st.success(
            "ROUTE_MATCHED | "
            "충전 요청과 실제 Autoware 경로 연결 완료"
        )

    elif state == "ARRIVED" and match:

        render_charge_service(job, route)

    else:

        st.warning(
            "충전 요청과 현재 유효한 경로의 "
            "일치 여부가 확인되지 않았습니다."
        )

    st.caption(
        "기존 경로 재사용 방식 · "
        "경로 변경 및 자동 출발 비활성화"
    )
