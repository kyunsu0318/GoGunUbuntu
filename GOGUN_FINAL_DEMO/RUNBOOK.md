# 발표 및 재현 체크리스트

## A. GitHub에서 직접 검토

이 폴더의 README 순서대로 코드를 열고, Pull Request의 **Files changed**에서 변경 파일을 검토한다. 기존 차량 브리지는 ERP42_WEBAPP_INTEGRATION 및 ERP42_CITY30 원문을 링크했으며 다른 팀원 파일을 덮어쓰지 않았다.

## B. 코드만 검사 (실차/시뮬레이터 불필요)

저장소 루트에서:

~~~bash
cd GOGUN_FINAL_DEMO
python3 -m unittest discover -s tests -v
python3 autoware/erp42_v4_dynamic_drive_trial_v3.py --self-test
python3 charging/city30_virtual_charge_at_goal.py --self-test
~~~

기존 DEMO 웹 실행 방법은 README 참고. DEMO에서 자동주행처럼 보이는 이동은 CSV 시각화이며 실제 Autoware 제어가 아니다.

## C. 기존 로컬 LIVE 환경에서 확인할 사항 (실제 명령 발행 없음)

MORAI가 종료된 경우 사용자/운영자가 직접 복구하고, **시뮬레이터 전용 연결이며 물리 차량 연결 없음, 화면상 Pause**를 확인한다. 이전 경로가 남아 있어도 자동 출발하지 않는다. 이미 켜진 RViz나 웹앱을 중복 실행하지 않는다. 아래는 기존 설치 경로 기준 읽기 전용 검사다.

~~~bash
(
source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/setup.bash"
source "$HOME/morai_ws/install/local_setup.bash"
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/morai_ws/config/cyclonedds_city30.xml"

curl --max-time 3 -fsS http://127.0.0.1:8765/health
curl --max-time 3 -fsS http://127.0.0.1:8765/telemetry
for t in /ego_vehicle_status /vehicle/status/gear_status /localization/kinematic_state /localization/acceleration /vehicle/status/steering_status /vehicle/status/velocity_status /perception/occupancy_grid_map/map /planning/mission_planning/route /planning/trajectory /control/command/control_cmd /control/command/emergency_cmd; do
  printf '\n===== %s =====\n' "$t"
  timeout 10s ros2 topic info "$t"
done
printf '\n===== 실제 ROS 수신 예시 =====\n'
timeout 8s ros2 topic echo /vehicle/status/gear_status --once
timeout 8s ros2 topic echo /planning/mission_planning/route --once --qos-durability transient_local --field goal_pose
timeout 8s ros2 topic echo /api/operation_mode/state --once --qos-durability transient_local
printf '\n===== TERMINAL REMAINS OPEN =====\n'
)
~~~

Publisher count만으로 실제 새 데이터 수신을 보증하지 않는다. 특히 시뮬레이터 크래시 후 기존 프로세스가 살아 있어도 데이터가 멈출 수 있다. 기어 브리지는 원래 로컬 복구 스크립트의 paused-only/프로세스 확인 절차에 따라 복구해야 하며 새 명령 발행자를 무조건 만들지 않는다.

## D. 기존 환경의 LIVE 시나리오

1. 웹에서 LIVE 선택 → 차량 위치가 fresh인지 확인. RViz Fixed Frame은 map; MarkerArray의 /gogun/goal_markers 및 실제 /planning/mission_planning/route_marker를 각각 표시한다.
2. 동일 실행 지도의 검증된 목적지 카탈로그 + 정차 후보 필터 + 시험 후보 목록 사용. dynamic_route_cli.py는 로컬 Lanelet exporter 바이너리(~/gogun_live_test/lanelet_goal_exporter/build/gogun_lanelet_exporter)가 필요하다. 지도 해시가 바뀌면 카탈로그를 재생성해야 한다.
3. 고객 SOC 20, 목표 80, 정차·Pause 확인 후 충전 차량 호출 → Autoware 실제 경로 생성. ROUTE_ACCEPTED는 경로 생성 성공이지 주행 승인이 아니다. 웹 목표/실제 route goal 및 차로 목록이 일치해야 한다.
4. **기존 로컬 환경의 원래 V3 러너**를 사용한다. 이 폴더의 러너를 독립적으로 복사·실행하지 않는다: 원래 로컬 V4 handoff 파일, 검증된 converter, 지도/릴리즈·기존 승인 보고서, Safety latch, parked monitor, 적절한 신호 및 Gate가 필요하며 경로와 해시가 하드코딩되어 있다. 기존 수동 확인 및 제한을 그대로 유지한다. 승인 범위 밖이나 실패 시 정차 유지 및 재시험 별도.
5. 실제 도착 리포트가 ARRIVED, 정차·브레이크 및 원래 정차 복원 PASS여야 함. 웹용 재구성 route_status_observer.py는 구독만 하고 상태 JSON을 생성하며 원래 상태 발행기가 이미 있다면 중복 실행하지 않는다. 이 파일 및 live_charge_service.py는 로컬 최종 원본과 검토 후에만 사용한다. LIVE 자동 갱신을 켜고 원래 충전 서비스의 안전 조건이 충족될 때 가상 충전 시작.
6. SOC 80% 이후 모의 결제: 실제 금전 거래/실물 충전 없음. 결제 영수증은 요청 ID로 식별. 주행부터 가상 결제까지 동일한 요청 ID로 검증 결과와 영상 하나를 저장한다. 복귀는 별도 검증 전 자동화하지 않는다.

## E. 로컬 최신 코드 반영 방법

새로 클론한 작업 폴더에서 변경하면 기존 실행 중인 ~/gogun_live_test/GoGunUbuntu를 건드리지 않는다. 실제 최신 파일을 반영하기 전에 아래 목록과 비교한다.

- app.py, bridge.py, live_panel.py, live_dynamic_destination.py, dynamic_route_cli.py, live_route_binding.py, live_charge_service.py
- gogun_auto_mission_manager.py, erp42_v4_dynamic_drive_trial_v3.py
- 로컬 지도·카탈로그 생성기/상태 수집기 원본은 라이선스·개인 정보·의존성 확인 후 추가.
- git diff --no-index로 파일 간 비교. 차이가 있다는 종료 코드 1은 터미널을 닫지 않는다.
- git status --short → 변경된 소스만 git add <정확한 파일경로> → git diff --cached → git commit → git push. git add .로 안전 latch, 비밀키, 런타임 상태나 지도 데이터까지 올리지 않도록 주의.

이 문서는 기존의 통합 구성과 검증 범위를 정리한 것이며, 새 브랜치를 그대로 설치하여 차량을 운행하라는 지시가 아니다.
