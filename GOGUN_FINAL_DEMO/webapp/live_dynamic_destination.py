import json
import math
import time
import uuid
import subprocess
from pathlib import Path

import requests
import streamlit as st
import plotly.graph_objects as go

APP = Path(__file__).parent


def _call_router_original(target_id, reverse):

    shell = """
source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/setup.bash"
source "$HOME/morai_ws/install/local_setup.bash"

export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/morai_ws/config/cyclonedds_city30.xml"

/usr/bin/python3 "$1" route "$2" "$3"
"""

    process = subprocess.run(
        [
            "bash",
            "-c",
            shell,
            "gogun",
            str(APP / "dynamic_route_cli.py"),
            str(target_id),
            "1" if reverse else "0",
        ],
        capture_output=True,
        text=True,
        timeout=75,
    )

    for line in reversed(
        process.stdout.splitlines()
    ):
        if line.startswith("GOGUN_RESULT="):
            return json.loads(
                line.split("=", 1)[1]
            )

    raise RuntimeError(
        process.stderr[-2000:]
        or "Routing response unavailable"
    )



# GOGUN_ROUTE_REQUEST_LOG_V2
def call_router(target_id, reverse):

    result = {
        "success": False,
        "message": "Request not completed",
    }

    try:

        result = _call_router_original(
            target_id,
            reverse,
        )

        return result

    except Exception as exc:

        result = {
            "success": False,
            "message": str(exc),
            "result_uncertain": True,
        }

        raise

    finally:

        record = {
            "requested_at": time.time(),
            "target_id": target_id,
            "reverse": reverse,
            "result": result,
        }

        path = APP / "gogun_last_route_attempt.json"

        temp = path.with_name(
            path.name + "." + uuid.uuid4().hex + ".tmp"
        )

        try:

            temp.write_text(
                json.dumps(
                    record,
                    ensure_ascii=False,
                    indent=2,
                ),
                encoding="utf-8",
            )

            temp.replace(path)

        except OSError as exc:
            print("ROUTE LOG ERROR:", exc)



# GOGUN_MAP_DENSITY_V3
def thin_display_points(points, spacing=20.0):

    grouped = {}
    visible = []

    for p in points:

        lane = p["lanelet_id"]
        accepted = grouped.setdefault(lane, [])

        if all(
            math.hypot(
                p["x"] - q["x"],
                p["y"] - q["y"]
            ) >= spacing
            for q in accepted
        ):
            accepted.append(p)
            visible.append(p)

    return visible


def render_dynamic_destination(
    fig, base, telemetry
):

    st.subheader("실시간 목적지 선택")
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
    # ERP42_TRIAL_CANDIDATES_V1
    trial_only = st.checkbox("첫 V4 주행 시험 후보만 표시", value=False, key="erp42_trial_only_persistent_form_v1")
    if trial_only:
        st.info("현재 위치 기준 기존 승인 차로 · 기존 검토 범위의 신호 교차로 포함 가능 · 실제 신호 및 이동 방향 수동 대조 필수 · 예상 15~160m 후보만 표시. 실제 경로 및 정차 검사는 러너에서 별도 수행합니다.")
        if st.button("현재 위치에서 주행 후보 다시 계산", key="erp42_trial_refresh_v1"):
            shell = "source /opt/ros/humble/setup.bash; source \"$HOME/autoware/install/setup.bash\"; source \"$HOME/morai_ws/install/local_setup.bash\"; export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; export CYCLONEDDS_URI=\"file://$HOME/morai_ws/config/cyclonedds_city30.xml\"; /usr/bin/python3 -u \"$HOME/Downloads/erp42_8501_trial_candidates_v2.py\" --refresh-only"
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


    try:
        data = json.loads(
            (APP / "dynamic_targets.json")
            .read_text()
        )

        points = data["points"]
        # ERP42_STOP_GOAL_FILTER_V1
        from erp42_stop_goal_rules import eligible_ids
        allowed_ids = eligible_ids(data)
        if trial_only:
            from erp42_stop_goal_rules import trial_ids
            allowed_ids &= trial_ids(data,telemetry)

        stop_points = [p for p in points if p["id"] in allowed_ids]
        if not stop_points:
            raise ValueError("No screened stopping candidates")

        if not points:
            raise ValueError("No destination candidates")

    except (OSError, ValueError, KeyError) as exc:

        st.warning(f"목적지 후보 미수신: {exc}")

        st.plotly_chart(
            fig,
            use_container_width=True,
        )
        show_request_without_goal("목적지 후보 확인 필요: 주행 후보를 다시 계산하거나 시험 후보만 표시를 해제하세요. 실제 주행 승인은 별도입니다.")
        return

    st.caption(
        f"실제 지도 목적지 후보 {len(points):,}개 · "
        "지도를 확대해서 녹색 점을 클릭하세요."
    )

    # GOGUN_8501_V4_PREVIEW_V1
    # V4 preview disabled after live map migration.
    # ERP42_LIVE_V4_CATALOGUE_FIX
    mode = "실행 환경"
    st.info("ERP42 V4 실행 지도 · Domain 0 · 경로 생성만 수행 (자동 출발 없음)")
    v4_mode = mode.startswith("V4")
    graph = None
    if v4_mode:
        st.info("V4 경로 검토 전용 · 실제 차량 출발 및 Domain 0 경로 변경 없음")
        try:
            graph = load_graph(APP / "dynamic_targets.json")
        except Exception as exc:
            st.error(f"V4 지도 연결 오류: {exc}")
        # Avoid confusing the previous live trajectory with the selected V4 route.
        fig.data = tuple(t for t in fig.data if t.name not in ("Autoware planning trajectory", "RViz marker goal (visual only)"))
        if graph:
            xx, yy = route_line(graph, list(graph["lanes"]))
            fig.add_trace(go.Scattergl(x=xx,y=yy,mode="lines",line=dict(color="#64748b",width=1),hoverinfo="skip",name="V4 차로 중심선"))
        prev_v4 = st.session_state.get("gogun_v4_result")
        current = st.session_state.get("gogun_dynamic_target")
        if graph and prev_v4 and prev_v4.get("success") and prev_v4.get("target_id")==current:
            try:
                xyz=prev_v4["origin"]["xyz"]
                same_origin = telemetry.get("localization_fresh") and telemetry.get("frame")=="map" and math.hypot(float(telemetry["x"])-xyz[0],float(telemetry["y"])-xyz[1])<=1.0
                if same_origin:
                    xx, yy = route_line(graph, prev_v4["route_ids"])
                    fig.add_trace(go.Scatter(x=xx,y=yy,mode="lines",line=dict(color="#f59e0b",width=4),hoverinfo="skip",name="V4 Mission Planner 경로 차로"))
                else:
                    st.session_state.pop("gogun_v4_result",None)
            except (KeyError,TypeError,ValueError):
                st.session_state.pop("gogun_v4_result",None)

    spacing = st.select_slider("목적지 표시 간격 (m)", options=[0, 5, 10, 20], value=0,
                               format_func=lambda x: "전체 후보" if x == 0 else str(x), key="erp42_map_spacing_recovery_v1")
    st.caption(f"일반 도로 정차 후보 {len(stop_points):,}개 · 교차로 연결차로 및 규제 접근차로 제외 · 실제 정차 공간 별도 검토 필요")
    display_points = stop_points if spacing == 0 else thin_display_points(stop_points, spacing=float(spacing))
    if st.session_state.get("gogun_dynamic_target") not in allowed_ids:
        st.session_state.pop("gogun_dynamic_target", None)
        st.session_state.pop("gogun_dynamic_result", None)
    if st.session_state.get("gogun_target_fingerprint") != data.get("fingerprint"):
        st.session_state.pop("gogun_dynamic_target", None)
        st.session_state.pop("gogun_dynamic_result", None)
        st.session_state.pop("gogun_v4_result", None)
        st.session_state["gogun_target_fingerprint"] = data.get("fingerprint")
    if telemetry.get("localization_fresh") and telemetry.get("frame") == "map":
        st.caption(f'현재 출발 위치 X {telemetry["x"]:.2f}, Y {telemetry["y"]:.2f} m · 초기화 불필요')

    st.caption(
        f"화면 표시 목적지: {len(display_points):,}개 / "
        f"전체 후보: {len(points):,}개"
    )

    candidate_trace = len(fig.data)

    fig.add_trace(
        go.Scattergl(
            x=[p["x"] for p in display_points],
            y=[p["y"] for p in display_points],
            customdata=[["gogun_target", p["id"]] for p in display_points],
            mode="markers",
            marker=dict(
                size=9 if trial_only else 4,
                color="#16a34a",
                opacity=0.95 if trial_only else 0.55,
            ),
            name="선택 가능 목적지 후보",
            hovertemplate=(
                "X %{x:.2f}<br>"
                "Y %{y:.2f}"
                "<extra>목적지 후보</extra>"
            ),
        )
    )

    selected_id = st.session_state.get(
        "gogun_dynamic_target"
    )

    if (
        isinstance(selected_id, int)
        and 0 <= selected_id < len(points)
    ):

        selected = points[selected_id]

        fig.add_trace(
            go.Scatter(
                x=[selected["x"]],
                y=[selected["y"]],
                mode="markers",
                marker=dict(
                    size=18,
                    color="#ef4444",
                    symbol="circle-open",
                ),
                name="선택된 새 목적지",
            )
        )

    # ERP42_MAP_VIEW_RECOVERY_V1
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

    event = st.plotly_chart(
        fig,
        use_container_width=True,
        key="gogun_stop_map_recovery_v1_" + str(data.get("fingerprint")) + ("_trial" if trial_only else "_general") + revision,
        on_select="rerun",
        selection_mode="points",
    )


    # GOGUN_MAP_SELECTION_V2
    selections = event.selection.points
    selection_key = repr(selections)
    new_selection = selection_key != st.session_state.get("gogun_last_map_selection")
    st.session_state["gogun_last_map_selection"] = selection_key
    for p in selections if new_selection else []:

        custom = p.get("customdata")
        index = None

        if (
            isinstance(custom, (list, tuple))
            and len(custom) == 2
            and custom[0] == "gogun_target"
        ):

            try:
                index = int(custom[1])
            except (TypeError, ValueError):
                continue

        elif p.get("curve_number") == candidate_trace:

            visible_index = p.get(
                "point_index",
                p.get("point_number"),
            )

            if (
                isinstance(visible_index, int)
                and 0 <= visible_index < len(display_points)
            ):
                index = display_points[visible_index]["id"]

        if (
            isinstance(index, int)
            and 0 <= index < len(points) and index in allowed_ids
        ):

            st.session_state[
                "gogun_dynamic_target"
            ] = index

    # ERP42_TRIAL_ROUTE_MATCH_V1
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
    with st.expander("좌표로 도로 목적지 선택"):
        st.caption("지도의 X/Y를 입력하면 5m 이내 실제 도로 후보를 표시합니다. 도로 방향을 확인하세요.")
        x = st.number_input("지도 X (m)", value=0.0, key="gogun_snap_x")
        y = st.number_input("지도 Y (m)", value=0.0, key="gogun_snap_y")
        near = sorted((p for p in stop_points if math.hypot(p["x"]-x,p["y"]-y)<=5),
                      key=lambda p: math.hypot(p["x"]-x,p["y"]-y))[:12]
        if near:
            choice = st.selectbox("도로 후보", [p["id"] for p in near],
                format_func=lambda i: f'ID {i} | Lanelet {points[i]["lanelet_id"]} | 방향 {math.degrees(points[i]["yaw"]):.1f}° | 거리 {math.hypot(points[i]["x"]-x,points[i]["y"]-y):.2f}m')
            if st.button("이 도로 후보 선택"):
                st.session_state["gogun_dynamic_target"] = choice
        else:
            st.caption("5m 이내 후보 없음 — 도로 밖 또는 지도 미지원")
    selected_id = st.session_state.get(
        "gogun_dynamic_target"
    )

    if (
        not isinstance(selected_id, int)
        or not 0 <= selected_id < len(points) or selected_id not in allowed_ids
    ):
        show_request_without_goal("지도 또는 후보 목록에서 목적지를 선택하세요.")
        return

    goal = points[selected_id]
    previous = st.session_state.get("gogun_dynamic_result")
    if previous and previous.get("ui_target_id", (previous.get("goal") or {}).get("id")) != selected_id:
        st.session_state.pop("gogun_dynamic_result", None)

    old_v4 = st.session_state.get("gogun_v4_result")
    if old_v4 and old_v4.get("target_id") != selected_id:
        st.session_state.pop("gogun_v4_result", None)

    st.success(
        f"목적지 선택 완료 | ID {selected_id} | "
        f"Lanelet {goal.get('lanelet_id', '—')}"
    )


    a, b, c = st.columns(3)

    a.metric("목적지 X", f'{goal["x"]:.2f} m')
    b.metric("목적지 Y", f'{goal["y"]:.2f} m')
    c.metric("목적지 Z", f'{goal["z"]:.2f} m')

    with st.form("gogun_dynamic_request"):

        initial_soc = st.number_input(
            "현재 고객 배터리 (%)",
            min_value=0,
            max_value=99,
            value=20,
        )

        target_soc = st.number_input(
            "목표 충전량 (%)",
            min_value=1,
            max_value=100,
            value=80,
        )

        reverse = False

        confirm = st.checkbox(
            "MORAI 시뮬레이션 시험이며 "
            "차량 정차 및 퍼즈 상태를 유지합니다.",
            key=f"dynamic_confirm_{selected_id}",
        )

        submitted = st.form_submit_button(
            "V4 새 경로 생성 (주행 없음)" if v4_mode else "충전 차량 호출 및 새 경로 생성",
            type="primary",
            use_container_width=True,
        )

    yaw = goal["yaw"] + (
        math.pi if reverse else 0
    )

    st.caption(
        f"목적지 방향: "
        f"{math.degrees(math.atan2(math.sin(yaw), math.cos(yaw))):.1f}°"
    )

    if v4_mode:
        if submitted:
            st.session_state.pop("gogun_v4_result", None)
            if not confirm:
                st.warning("퍼즈 유지 상태를 확인하세요.")
            elif target_soc <= initial_soc:
                st.warning("목표 충전량이 현재 배터리보다 커야 합니다.")
            elif graph is None:
                st.error("V4 지도 데이터 미확인")
            else:
                try:
                    with st.spinner("V4 Mission Planner 경로 생성 중"):
                        result = request_route(goal, graph)
                    st.session_state["gogun_v4_result"] = result
                except Exception as exc:
                    st.session_state["gogun_v4_result"] = {"success":False,"target_id":selected_id,"message":str(exc)}
        result = st.session_state.get("gogun_v4_result")
        if result and result.get("target_id")==selected_id:
            if result.get("success"):
                st.success("V4_ROUTE_ACCEPTED | 실제 Mission Planner 경로 검토 성공")
                st.caption(f'경유 차로 {len(result["route_ids"])}개 · 관련 신호등 {result.get("signal_groups",[])}')
                st.caption(f'요청 당시 출발 좌표: {result["origin"]["xyz"][:2]}')
                st.caption("주황색은 경로에 포함된 차로 중심선이며 실제 주행 궤적이 아닙니다.")
            else:
                st.error("V4_ROUTE_REJECTED | "+result.get("message","Unknown error"))
        st.warning("V4 경로는 분리된 검토 서버의 결과입니다. 기존 LIVE 경로·호출 기록·차량 제어에는 전달하지 않습니다.")
        return

    if submitted:

        if not confirm:

            st.warning("퍼즈 유지 상태를 확인하세요.")

        elif target_soc <= initial_soc:

            st.warning(
                "목표 충전량이 현재 배터리보다 "
                "커야 합니다."
            )

        else:

            try:

                with st.spinner(
                    "Autoware 새 경로 생성 요청 중"
                ):
                    result = call_router(
                        selected_id,
                        reverse,
                    )

                result["ui_target_id"] = selected_id
                st.session_state[
                    "gogun_dynamic_result"
                ] = result

                if result.get("success"):

                    route_goal = result["goal"]

                    job = {
                        "request_id": uuid.uuid4().hex,
                        "phase": "REQUEST_ACCEPTED",
                        "created_at": time.time(),
                        "initial_soc": int(initial_soc),
                        "target_soc": int(target_soc),
                        "goal": route_goal,
                        "route_accepted": True,
                        "dispatch_enabled": False,
                    }

                    st.session_state[
                        "gogun_last_live_request"
                    ] = job

                    folder = APP / "live_requests"
                    folder.mkdir(exist_ok=True)

                    path = folder / (
                        job["request_id"] + ".json"
                    )

                    try:
                        temp = path.with_suffix(".tmp")

                        temp.write_text(
                            json.dumps(
                                job,
                                ensure_ascii=False,
                                indent=2,
                            )
                        )

                        temp.replace(path)

                    except OSError as exc:
                        st.warning(
                            f"경로 생성은 성공했으나 "
                            f"요청 저장 실패: {exc}"
                        )

                    try:

                        response = requests.post(
                            base + "/goal",
                            json={
                                **route_goal,
                                "dispatch": False,
                            },
                            timeout=3,
                        )

                        response.raise_for_status()

                    except requests.RequestException:
                        st.warning(
                            "새 경로는 접수됐으나 "
                            "RViz 마커 업데이트 실패"
                        )

            except Exception as exc:

                st.session_state["gogun_dynamic_result"] = {
                    "success": False, "ui_target_id": selected_id,
                    "message": str(exc), "result_uncertain": True,
                }
                st.error(
                    f"경로 요청 결과 확인 필요: {exc}"
                )

    result = st.session_state.get(
        "gogun_dynamic_result"
    )

    if result:

        if result.get("success"):

            st.success(
                "ROUTE_ACCEPTED | "
                "Autoware 새 경로 생성 요청 성공"
            )

            st.caption(result.get("service", ""))
            if result.get("live_route_matched"):
                st.metric("실제 새 경로 거리", f'{result["remaining_distance_m"]:.1f} m')
                st.caption(f'실제 경로 차로 구간: {len(result["actual_route_ids"])}개')
                try:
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
                scope = result.get("drive_scope", {})
                if scope.get("short_trial_candidate"):
                    st.info("단거리 시험 검토 후보 — 새 경로 검토 및 별도 승인 필요")
                else:
                    st.warning("경로 생성 성공 · 주행 범위 미검증: " + scope.get("reason", "unknown"))

        else:

            st.error(
                "ROUTE_REJECTED | "
                + str(result.get("message", ""))
            )

            st.caption(
                f'응답 코드: {result.get("code", "—")}'
            )

    st.caption(
        "지도 중심선 기반 시험 목적지입니다. "
        "실제 충전 정차 위치의 안전성은 "
        "별도로 검증해야 합니다."
    )

    st.info(
        "자동 출발 비활성화 · 기존 제어 및 안전 기능 유지"
    )
