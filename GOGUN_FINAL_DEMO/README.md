# GoGun — 이동식 전기차 충전 자율주행 통합 결과

> Ubuntu 22.04 · ROS 2 Humble · Autoware · MORAI K-City ERP42 · Streamlit  
> **시뮬레이션 연구용 결과물**. 실제 차량 제어·전기차 충전·금전 결제용 제품이 아니다.

웹에서 고객 위치와 SOC를 지정하면 ERP42 충전 차량이 Autoware 경로로 이동하고, 목표 도착과 안전 정차를 확인한 다음 **가상 SOC 20% → 80% 및 모의 결제**를 제공하는 프로젝트다.

## 1. 전체 연결 구조

~~~mermaid
flowchart LR
    U["고객 웹앱<br/>목적지 · SOC 20→80"] -->|"목표 좌표 및 경로 요청"| R["Autoware AD API<br/>Mission Planner"]
    R -->|"실제 LaneletRoute"| P["Planning<br/>경로 · 궤적"]
    P --> C["Control<br/>추종기 · Gate"]
    C -->|"승인된 모의 시험만"| B["MORAI 차량 브리지<br/>기어 · 제어"]
    B --> E["MORAI ERP42"]
    E -->|"위치 · 속도 · 센서 · 기어"| B
    B -->|"ROS 2 피드백"| P
    B -->|"실시간 위치"| T["GoGun HTTP Bridge :8765"]
    P -->|"trajectory"| T
    T -->|"telemetry"| U
    R --> V["RViz<br/>map 경로·목표"]
    U -->|"표시 마커"| V
    E -->|"도착/정차 증거"| A["도착 검증"]
    R --> A
    A -->|"성공한 결과만"| S["가상 SOC 증가"]
    S -->|"80% 도달"| M["모의 결제"]
~~~

웹앱은 경로 설정과 표시만 담당한다. /ctrl_cmd를 직접 발행하지 않으며, RViz 마커와 실제 Autoware 경로는 서로 다른 데이터다. 주행 시험은 별도의 안전 검증·운영자 승인·정지 복구를 유지하는 V3 실행기에서만 진행한다.

## 2. 코드를 보는 순서

| 단계 | 핵심 파일 | 역할 |
| --- | --- | --- |
| 1. 웹 서비스 | [app.py](webapp/app.py), [model.py](webapp/model.py) | 원래 Streamlit 디자인, DEMO/LIVE, 고객·목표 SOC 입력, DEMO 결제 |
| 2. 실시간 표시 | [bridge.py](webapp/bridge.py), [live_panel.py](webapp/live_panel.py) | ROS 2 상태를 HTTP로 제공, 실제 차량 위치와 계획 궤적 표시 |
| 3. 목적지 선택 | [live_dynamic_destination.py](webapp/live_dynamic_destination.py) | 실제 지도 목적지 선택, 기본 20/80, 요청 기록 및 목표 마커 |
| 4. 경로 생성 | [dynamic_route_cli.py](webapp/dynamic_route_cli.py), [dynamic_navigation_scope.py](webapp/dynamic_navigation_scope.py) | 지도 fingerprint, 정차 및 Gate 조건, AD API 요청 후 실제 새 경로 확인 |
| 5. 시험 후보 | [erp42_stop_goal_rules.py](webapp/erp42_stop_goal_rules.py), [erp42_trial_route_match_helper.py](webapp/erp42_trial_route_match_helper.py) | 교차로/규제 접근차로 제외, 원래 검토 범위 및 차로 목록 비교 |
| 6. MORAI·Autoware 연동 | [차량/센서 브리지](https://github.com/kyunsu0318/GoGunUbuntu/tree/hyojun/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/), [Launch 구성](https://github.com/kyunsu0318/GoGunUbuntu/tree/hyojun/ERP42_WEBAPP_INTEGRATION/05_launch/), [안전 코드](https://github.com/kyunsu0318/GoGunUbuntu/tree/hyojun/ERP42_CITY30/06_safety/) | 위치·속도·신호·기어 변환, Gate 및 정차 감시 |
| 7. 자율주행 시험 | [erp42_v4_dynamic_drive_trial_v3.py](autoware/erp42_v4_dynamic_drive_trial_v3.py) | 기존 V3 시뮬레이터 전용 실행기 원본; 경로 범위·신호·속도·안전 정지 검증 |
| 8. 도착/충전 | [live_route_binding.py](webapp/live_route_binding.py), [live_charge_service.py](webapp/live_charge_service.py), [charge_model.py](webapp/charge_model.py) | 요청과 실제 경로 일치·도착 증거 확인, 가상 SOC 증가, 목표 도달 후 모의 결제 |
| 9. 충전 원본 참고 | [city30_virtual_charge_at_goal.py](charging/city30_virtual_charge_at_goal.py), [erp42_virtual_charging.py](charging/erp42_virtual_charging.py) | 과거 독립 충전 시험 원본과 서비스 원본 |
| 10. 회복 및 검사 | [recovery/](recovery/), [test_workflow.py](tests/test_workflow.py) | 지도·후보 복구 소스, ROS 없이 실행 가능한 상태 전이/거부 조건 검사 |

**원본 출처 및 한계:** [SOURCE_AND_RESULTS.md](SOURCE_AND_RESULTS.md). **실행 및 점검:** [RUNBOOK.md](RUNBOOK.md).

## 3. 핵심 ROS 2 / HTTP 인터페이스

| 데이터 | 인터페이스 |
| --- | --- |
| 웹앱 서버 | Streamlit 127.0.0.1:8501 |
| 상태 Bridge | GET /health, GET /telemetry at 127.0.0.1:8765 |
| 목표 마커 (시각화 전용) | POST /goal → /gogun/goal_markers |
| 경로 서비스 | /api/routing/set_route_points, 기존 SET 경로 변경 시 /api/routing/change_route_points |
| 실제 경로 / 상태 | /planning/mission_planning/route, /api/routing/state |
| 실시간 차량 위치 | /localization/kinematic_state, /ego_vehicle_status |
| 경로 추종 값 | /planning/trajectory, /control/trajectory_follower/control_cmd |
| Gate 출력 | /control/command/control_cmd, /control/command/emergency_cmd |
| 기어 보고 | /vehicle/status/gear_status |
| 차량 명령 (승인된 모의 시험 경로) | /ctrl_cmd |
| 이전 미션 API 후보 | 127.0.0.1:8766 — 참고 소스이며 이 결과물의 기본 자동 실행 경로는 아님 |

## 4. 기록된 결과와 현재 검증 범위

| 항목 | 결과 |
| --- | --- |
| 웹 목적지 ↔ 실제 Autoware 경로 | 실제 요청 및 일치 기록 확보 |
| MORAI ERP42 도착 | 기록상 목표 ID 8464, 이동 34.628m, 최종 오차 0.494m, 최고 속도 16.642km/h |
| 위치/조향/가속도/속도/기어·신호 브리지 | 이전 세션의 복구 및 수신 PASS 기록 |
| Autoware 초기화 | 공식 초기화 성공 및 자율모드 가용성 확인 기록 |
| V3 실행기 | 기존 소스 SHA256 확인 및 이 브랜치에서 ROS 없는 self-test PASS |
| 가상 충전 20→80, 목표 전 결제 거부, 모의 영수증 | 이 브랜치의 오프라인 fixture 테스트 PASS |
| 끝까지 한 번에 LIVE 주행 + 충전 + 결제 | 이번 업로드 환경에서는 MORAI/ROS 2와 실제 PC에 접근할 수 없어 재실행하지 못함 |
| 임의의 지도 목적지 주행, 자동 출발/복귀, 실물 충전/결제 | 미검증/사용 금지. 제한된 시험 구간을 벗어나면 기존 V3가 차단한다. |

모의 계산 예시: 60 kWh 고객 배터리, 20%에서 80% = 36 kWh, 단가 320원/kWh = 11,520원. 실제 전력이나 과금이 아니다.

## 5. 발표용 실행 (ROS 없이)

~~~bash
cd GOGUN_FINAL_DEMO
python3 -m unittest discover -s tests -v
python3 autoware/erp42_v4_dynamic_drive_trial_v3.py --self-test
python3 charging/city30_virtual_charge_at_goal.py --self-test
~~~

기존 웹 화면을 독립 DEMO로 실행:

~~~bash
cd webapp
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
GOGUN_DEMO_FIXED_SOC=20 .venv/bin/python -m streamlit run app.py --server.address 127.0.0.1 --server.port 8501
~~~

브라우저에서 http://127.0.0.1:8501 접속 후 DEMO 모드를 선택한다. 발표용 환경변수 GOGUN_DEMO_FIXED_SOC=20을 설정하면 고객 시작 SOC를 20%로 고정한다(미설정 시 기존 랜덤 기능 유지). DEMO 이동은 시간 기반 CSV 시각화이며 목표 SOC 기본값은 80%. 20→80 고정 시나리오는 위 오프라인 테스트에서도 재현한다. LIVE에서는 기본 20/80 값 입력이 가능하나 실제 검증된 지도 카탈로그와 ROS 환경, 기존 승인 절차가 필요하다.

## 6. 다음 개선 순서

1. 기존 로컬 최종 파일과 본 스냅샷의 해시·diff 비교, 로컬 최신 live_charge_service.py 및 도착 상태 수집 원본 반영.
2. 동일 웹 요청 ID/경로 UUID/도착 리포트와 결제 상태를 단일 영속 기록으로 묶고, 요청 변경 시 오래된 인증 결과를 폐기.
3. MORAI 재시작 후 위치·기어·조향·신호·점군·궤적·Gate 입력을 실제 수신 여부로 일괄 검사. 안전 latch 및 단일 명령 발행자 유지.
4. 실제 요청 번호 하나로 경로 생성→승인→주행→정차→20→80→모의 결제의 로그와 영상 동시 저장. 해당 경로 검증 후 복귀 기능을 별도 시험.
