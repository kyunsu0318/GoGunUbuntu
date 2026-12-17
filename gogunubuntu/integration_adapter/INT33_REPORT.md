# INT-33 · ERP42 Autoware 경로 계획 검증 준비

**CONTROL_BLOCKED · DRIVING_PERMITTED=false**

팀 번들 `0d43e060c37283dba4b832fd4a2325c0402e969e`의 전체 도시 OSM에서, 현재 ERP42 좌표부터 CITY30 고정 목적지까지 **차량 허용 lanelet 80개가 진행 방향으로 연결**된다. 중심선 투영점 사이 길이는 **3,983.60 m**다. 현재 지도에서 Hjb 호출점 **41개 중 차로에 포함된 점은 0개**다. 이번 결과는 파일 기반 연결성 검증이다. 설치된 Mission Planner의 경로 수락과 주행 궤적 생성은 미검증이다.

## 현재 위치와 CITY30 목적지

`projector_type: Local`인 [전체 도시 OSM](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map.osm)을 사용했다. OSM map version은 `0.1`, SHA-256은 `1f5a782f54297aafae5c06b6a6e3efde894bfba8eca85af89df91e64cb40a3ba`다. 실시간 `/int25/map/vector_map`의 수신 성공은 사용자 확인 사항이다. 컨테이너에 로드된 OSM 파일 해시는 아래 읽기 절차에서 확인할 수 있다.

| 점 | XY (m) | 차량 허용 lanelet | 중심선까지 XY 거리 | 지도 중심선 접선 |
|---|---|---|---:|---:|
| 현재 ERP42 | `(-14.0868883, -224.0942841)` | [`5043853`](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map.osm#L675545) · `A2256W000172` | **0.01282 m** | **60.98°** |
| [기존 CITY30 목적지](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L23) | `(-33.519830207891076, -252.32047135890633)` | [`3006472`](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map.osm#L679297) · `A2256W000343` | **0.00577 m** | **61.54°** |

두 lanelet에 `participant:vehicle=yes`, `one_way=yes`, `review_only=yes`가 있다. 현재 스냅샷에는 차량 yaw와 Z가 없고 CITY30의 목적지 상수도 XY만 제공한다. 표의 각도는 **지도 중심선 접선**이다. 실시간 차량 자세나 승인된 목적지 pose로 사용하지 않았다.

[오프라인 검사](int33_route_audit.py)는 각 차로의 왼쪽·오른쪽 **끝점 노드 ID 쌍**이 다음 차로의 순서가 같은 시작점 쌍과 일치할 때만 진행 방향 연결로 인정한다. `participant:vehicle=yes` 차로 80개 모두 후속 차로가 1개이며, 현재 차로에서 80개에 도달한다. 확인한 순서는 `5043853 → 5104821 → … → 3006468 → 3006472`다. 반대 방향에서는 `3006472 → 5043853`가 바로 연결된다. 출발점과 목적지 직선거리는 **34.27 m**지만, 차량 허용 차로의 방향을 따르면 도시 순환 경로를 지나간다. 전체 lanelet ID와 원본 링크 ID는 [검사 결과 JSON](int33_evidence.json)에 있다.

이 검사에는 차로 변경, Autoware의 TrafficRules 및 경로 비용, 출발 자세 기반 차로 선택, 목적지 footprint 및 yaw 검사가 포함되지 않는다. [CITY30 실행 코드](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L809)가 실행 시 읽는 `main_route_ids` 릴리스 파일 `~/morai_ws/tools/kcity_city/city30_final_review_1797142625121323453/city30_release_1797146685363937348.json`은 제공 번들과 조사한 호스트 경로에서 확인되지 않았다. 따라서 80개 연결이 과거 승인 경로와 같은지는 미확정이다.

## 위치 입력, Mission Planner 및 PCD

| 구성 | 확인한 입력과 실행 조건 |
|---|---|
| [팀 위치 브리지](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/morai_localization_bridge_city30_v2.py#L15) | `/ego_vehicle_status` (`morai_ros2_msgs/msg/EgoVehicleStatus`, sensor-data QoS) → `/localization/kinematic_state` (`nav_msgs/msg/Odometry`, 기본 Reliable/Volatile). XYZ는 직접 복사하고 heading은 degree에서 yaw로 변환한다. `map` / `base_link`, 노드 시각을 사용한다. 같은 디렉터리의 [속도 추정기](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/city30_velocity_estimator.py)와 MORAI 메시지 overlay가 필요하다. 추정 결과가 없으면 해당 Odometry를 발행하지 않는다. |
| [INT-30 Ego 마커](int30/ego_marker.py#L21) | `/int30/ego/markers`와 화면 추적 TF를 발행한다. 현재 확인된 마커 10 Hz는 Ego 수신 근거다. Mission Planner의 Odometry 구독은 따로 조회해야 한다. |
| Mission Planner | 벡터 지도(`autoware_map_msgs/msg/LaneletMapBin`, Reliable/Transient Local)와 Odometry를 받는다. 로컬 Core 1.10.0 launch에서 지도 기본 입력은 `/map/vector_map`으로, 현재 그래프에서는 `/int25/map/vector_map` 연결이 필요하다. Odometry 기본 입력은 `/localization/kinematic_state`다. 소스의 초기화 조건은 지도 그래프와 Odometry이고, 재경로 조건에는 operation mode가 사용된다. 차량 치수 파라미터, RouteHandler·Lanelet2·TF 및 설치 메시지 타입이 필요하다. [로컬 launch](/home/a/kcity_resume_backup_20261214_184429/kcity-core-1.10.0.9SNpbH/core/planning/autoware_mission_planner/launch/mission_planner.launch.xml:2), [로컬 초기화·Odometry 처리](/home/a/kcity_resume_backup_20261214_184429/kcity-core-1.10.0.9SNpbH/core/planning/autoware_mission_planner/src/mission_planner/mission_planner.cpp:87), [Mission Planner 문서](https://autowarefoundation.github.io/autoware_core/main/planning/autoware_mission_planner/) |
| 목적지 처리 | waypoint 경로는 Odometry pose를 출발점으로 사용한다. 목적지가 다른 프레임이면 TF가 필요하다. 기본 planner는 목적지의 차로 포함, yaw 및 차량 footprint 등을 검사한다. 이번 자료의 XY에 실제 goal pose와 ERP42 차량 치수 설정을 대응시켜 검증해야 한다. [출발·목표 pose 처리](/home/a/kcity_resume_backup_20261214_184429/kcity-core-1.10.0.9SNpbH/core/planning/autoware_mission_planner/src/mission_planner/mission_planner.cpp:353), [목적지 검사](/home/a/kcity_resume_backup_20261214_184429/kcity-core-1.10.0.9SNpbH/core/planning/autoware_mission_planner/src/lanelet2_plugins/default_planner.cpp:263) |
| 경로 후단 | Lanelet Route 이후의 behavior path/velocity, motion/trajectory는 설치된 preset과 모듈에 따라 route·map·odometry 및 신호, 객체, 점군 등 추가 입력을 받는다. 팀 [planning launch](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/05_launch/erp42_planning_group.launch.xml#L82)는 map, localization, perception, planning을 각각 포함할 수 있고 [control·API·RViz 진입점](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/05_launch/erp42_planning_group.launch.xml#L119)도 있다. 이번 절차는 이 전체 launch를 기동하지 않는다. |

**PCD 범위 밖에서도 벡터 경로 계획 입력을 구성할 수 있다.** 번들 PCD의 최저 Y는 약 `-99.343 m`이며, 현재 Ego와 목적지는 각각 그보다 **124.75 m**, **152.98 m** 작은 Y에 있다. 팀의 직접 Odometry를 Mission Planner가 받는다면 벡터 지도 기반 route 계산에 이 PCD는 필요하지 않다. 이 판정은 NDT 위치추정 품질이나 장애물·정지 궤적을 검증한 결과로 이어지지 않는다. [INT-25 PCD 검사](INT25_REPORT.md), [Autoware 지도 구성 문서](https://docs.autoware.org/main/design/autoware-architecture-v1/components/map/)

## 웹앱 호출 좌표 41개

Hjb 소스의 `STOPS = PATH[100:-100:100]`과 원본 `path.csv`를 서비스 실행 없이 읽었다. 좌표를 변환하거나 가장 가까운 차로로 스냅하지 않았다. [Hjb 호출점 구성](../latest/Hjb/06_GoGun_Live/kcity.py#L4)

| 지도 | 차로 포함 | 현재 ERP42에서의 결과 |
|---|---:|---|
| 전체 도시 OSM | **0/41** | **0/41**가 지도의 차량 허용 차로와 진행 방향 연결을 모두 만족한다. 호출점과 가장 가까운 차로 경계 간 XY 거리는 **431.667~1323.685 m**다. |
| 보정 test 및 v2 OSM | 각각 **20/41** | 각 지도에서 20개가 차량 허용 차로 안이다. 현재 ERP42는 두 보정 지도에서 **1,313.227 m** 이상 떨어져 있어 동일 지도상의 출발 차로를 찾을 수 없다. |

현재 승인 가능한 고객 정차점은 **0개**다. 기존 adapter의 차단을 유지한다. 41개 각각의 원본 CSV 인덱스, 좌표 및 지도별 포함 결과는 [검사 결과 JSON](int33_evidence.json)에 있다. [INT-8 어댑터 시험](INT8_REPORT.md)

## RViz2 없이 수행하는 절차

1. 호스트에서 파일 기반 경로 검사와 41개 호출점 검사를 재현한다. 현재 좌표가 바뀌면 읽기 점검으로 취득한 최신 XY를 `--start`에 전달한다. 이 스크립트는 ROS 그래프에 연결하지 않는다.

   ```bash
   cd /home/a/kcity-team-integration
   /usr/bin/python3 -B integration_adapter/int33_route_audit.py --start -14.0868883 -224.0942841
   ```

2. 일반 터미널에서 기존 컨테이너의 읽기 점검 셸만 연다. Docker 소켓 권한이 있는 사용자 세션에서 실행한다. INT-29C와 같은 DDS 환경을 두 setup 이후 적용한다.

   ```bash
   docker exec -it autoware-morai bash --noprofile --norc
   ```

   ```bash
   source /opt/ros/humble/setup.bash
   source /opt/autoware/setup.bash
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 ENABLE_AGNOCAST=0
   unset CYCLONEDDS_URI
   sha256sum /tmp/erp42-map-int26.lbedcKfO/lanelet2_map.osm
   ros2 topic info /ctrl_cmd --no-daemon --verbose
   ros2 topic info /int25/map/vector_map --no-daemon --verbose
   timeout 10s ros2 topic echo /int25/map/vector_map autoware_map_msgs/msg/LaneletMapBin \
     --no-daemon --once --qos-durability transient_local --field header
   ros2 topic info /localization/kinematic_state --no-daemon --verbose
   timeout 10s ros2 topic echo /localization/kinematic_state nav_msgs/msg/Odometry --no-daemon --once
   ```

   조회 결과에서 지도 해시와 `frame_id: map`, Odometry 발행자 및 최신 `map` / `base_link`의 XY·Z·쿼터니언을 확인한다. `/ctrl_cmd` 관찰 기준은 사용자 보고의 **PUB 0 / SUB 1**이다. Odometry 발행자가 없으면 계획 입력 검증은 보류한다. 여러 발행자가 보이면 출처별 확인이 필요하다.

3. 설치된 패키지와 파라미터를 확인한다. `--show-args`는 launch 인자만 표시한다. 설치 버전에 따라 패키지 또는 launch 이름이 다르면 표시된 설치 경로의 파일을 먼저 확인한다.

   ```bash
   ros2 pkg executables autoware_mission_planner
   ros2 pkg prefix --share autoware_route_handler
   ros2 pkg prefix --share autoware_vehicle_info_utils
   ros2 launch autoware_mission_planner mission_planner.launch.xml --show-args
   ros2 node list --no-daemon
   ros2 service list --no-daemon -t
   ```

   Mission Planner가 이미 떠 있으면 `ros2 node info <조회된_실제_노드명> --no-daemon`으로 벡터 지도와 Odometry 구독을 확인한다. 기존 route/state 토픽을 읽는 경우 실제 이름은 노드 정보에서 가져온다. 로컬 백업 Core의 endpoint 이름과 팀 코드가 참조하는 endpoint 이름이 다르므로 설치 그래프를 사용한다. 지도·Odometry 연결 확인이 준비 단계의 마지막이며, 실제 RouteHandler 결과, 목표 footprint 및 trajectory 검증은 미검증으로 기록한다.

**실행 결과.** 오프라인 OSM 경로 및 Hjb 41점 검사를 실행했다. 이 분석 셸에서는 Docker 소켓 접근이 거부되어 라이브 pose, 설치 버전/파라미터, 실제 RouteHandler 결과를 조회하지 못했다. 작업은 RViz2, route 서비스 호출 및 제어 발행 없이 진행했다.
