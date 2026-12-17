# GoGunUbuntu 최신 브랜치 통합 사전 분석

2026-12-15 KST · **CONTROL_BLOCKED · DRIVING_PERMITTED=false**

**판정.** 최신 `06_GoGun_Live`에는 웹에서 ROS 2까지 연결하는 HTTP 브리지가 있다. 현재 브리지가 보내는 것은 지도 검증을 거치지 않은 CSV 좌표의 목표 자세이며, 충전 작업 접수와 경로 승인까지 연결되지는 않는다. `ERP42_CITY30`은 이미 설정된 고정 목적지와 승인 lanelet 경로를 전제로 하는 시뮬레이터 검증 코드다. 두 구성은 그대로 연결할 수 없다. 가장 작은 통합은 기존 LIVE 브리지를 관제·미리보기에 재사용하고, 검증된 지도 정차 지점과 Autoware 경로 응답을 관리하는 작은 어댑터를 추가하는 것이다. `main`의 LiDAR 결과는 첫 단계에서 관제에만 연결한다.

## 1. 분석 기준과 작업 범위

사용자가 내려받은 `/home/a/kcity-team-integration/latest`만 팀 코드 분석에 사용했다. 세 저장소의 origin은 [GoGunUbuntu GitHub 저장소](https://github.com/kyunsu0318/GoGunUbuntu)이며 HEAD는 사용자가 지정한 SHA와 일치했다. 각 브랜치는 shallow depth 1, 작업 트리는 깨끗했다. 이전 체크아웃과 노트북의 기존 ROS 환경은 수정하지 않았다.

| 브랜치 | 최신 분석 경로 | 확인한 전체 커밋 · 커밋 날짜(KST) | Git 트리 |
|---|---|---|---|
| `main` | `/home/a/kcity-team-integration/latest/main` | `9b83ccddc7c7a50e07dabe7f023de7fb7c291ecd` · 2026-12-15 05:07:19 | 31파일. Porter2 LiDAR 패키지 추가 |
| `Hjb` | `/home/a/kcity-team-integration/latest/Hjb` | `731d446d6dff8676bed9a2d1f332db399dc03c05` · 2026-12-15 15:30:31 | 58파일. 웹앱 폴더 번호 정리, 현재 `05_GoGun_KCity`와 `06_GoGun_Live` 모두 존재 |
| `hyojun` | `/home/a/kcity-team-integration/latest/hyojun` | `f5adf68b09553f40127b86bc5d8d109e1c33d03c` · 2026-12-15 15:38:20 | 221파일. `ERP42_CITY30` 소스와 설정 추가 |

분석 시작 시 SSD 가용량은 `df -B1`로 62,082,560,000 B(약 62.08 GB, 57.82 GiB)였다. 세 최신 체크아웃의 디스크 할당은 약 6.03 MB였다. 보고서 작성 후 SSD 가용량은 약 62.08 GB, 이전 복제본까지 포함한 전체 작업 경로는 약 7.42 MB였다. 추가 다운로드나 자료 복제는 없었다. 작업 공간 5 GB와 SSD 가용량 40 GB 조건을 충족한다.

## 2. 웹앱 호출 좌표의 생성과 실제 전달 범위

### 05_GoGun_KCity와 06의 DEMO·외부 REST 경로

두 앱이 사용하는 `path.csv`와 `traffic_light.csv`는 각각 바이트 단위로 동일하다. 정적 CSV 검사에서 경로 4,231행, 신호등 22행, 고유 정차 후보 41개가 확인됐다. `kcity.py`는 CSV의 x/y만 읽고 첫 점 `(-3.191398, 1069.876099)`을 차고지로 사용한다. 후보는 `PATH[100:-100:100]`으로 뽑는다. 사용자는 지도 후보점 또는 목록을 고르거나, 후보 중 임의 좌표와 초기 SOC 0–40%가 들어 있는 요청을 생성할 수 있다. 입력 텍스트는 난수 시드나 주소가 아니다. DEMO 이동은 CSV 누적 거리의 선분 보간과 역순 재생이며 신호·장애물·충전·결제는 시간 기반 모의 상태다. [K-City 앱](latest/Hjb/05_GoGun_KCity/app.py#L35), [CSV 파서](latest/Hjb/05_GoGun_KCity/kcity.py#L4), [고객 생성과 모의 상태](latest/Hjb/05_GoGun_KCity/model.py#L6)

`GOGUN_API`가 설정되면 Streamlit 서버가 지정된 HTTP 주소의 `GET /map`에서 좌표를 받아 선택 후보로 쓴다. 호출 시 `POST /jobs`에 `x,y,limit,frame_id="map",request_id,initial_soc`를 보낸 뒤 반환된 `id`로 `GET /jobs/{id}`를 조회한다. 모의 결제는 `POST /jobs/{id}/payment`다. REST 요청 UUID는 호출 시 다시 생성되어 고객 생성 UUID와 다르므로 네트워크 재시도 멱등성은 별도로 보완해야 한다. 외부 REST 서비스의 접수·상태·결제 서버는 Hjb 트리에 없다. `generate_request.py`는 CLI에서 JSON을 출력하며 서버 전송과 ROS 의존성이 없다. [REST 호출 코드](latest/Hjb/05_GoGun_KCity/app.py#L78), [REST 계약](latest/Hjb/05_GoGun_KCity/integration_contract.md), [CLI 요청 생성](latest/Hjb/05_GoGun_KCity/generate_request.py)

### 06_GoGun_Live의 LIVE 경로

`app.py`의 LIVE 분기는 공용 DEMO 화면 실행 전에 `live_panel()`을 1초 주기로 호출하고 중단한다. 이 분기는 `GOGUN_API`가 아니라 고정된 `http://127.0.0.1:8765`를 쓴다. 표준 라이브러리 `ThreadingHTTPServer`를 쓰는 `bridge.py`가 이 주소에서 듣는다. 서비스와 브리지가 다른 컨테이너 또는 네트워크 네임스페이스에 있으면 각자의 loopback은 별개다. [앱 분기](latest/Hjb/06_GoGun_Live/app.py#L9), [LIVE 패널](latest/Hjb/06_GoGun_Live/live_panel.py#L7), [HTTP 브리지](latest/Hjb/06_GoGun_Live/bridge.py#L48)

1. `GET /telemetry`로 Odometry의 x/y·frame 및 속도 크기 ×3.6, 별도 인지·경로 데이터를 읽는다. 수신 후 3초가 지나면 freshness 표시가 꺼진다. Odometry 시각 기준의 TF 변환은 없다.
2. LIVE 후보는 여전히 `STOPS`다. 지도에서 후보를 직접 목록 선택하거나 무작위 선택하고, 다음 CSV 점 방향으로 `yaw=atan2(dy,dx)`를 계산한다. 프레임 문자열은 `map`으로 고정된다. z, CRS, 지도 버전, lanelet ID 또는 정차면 방향 검증은 구현되지 않았다.
3. `POST /goal` 본문은 `x,y,yaw,frame_id,dispatch`다. SOC, 충전 목표, 고객·작업 ID는 이 요청으로 전달되지 않는다. 기본 모드는 `dispatch=false` 미리보기다. 브리지는 값의 유한성과 프레임을 검사하고, dispatch의 경우 `GOGUN_ENABLE_GOAL` 및 신선한 동일 프레임 Odometry도 검사한다. UI 체크박스는 서버에서 검증되지 않는다.
4. HTTP 응답 `queued=true`는 단일 pending 슬롯에 적재됐다는 뜻이다. 0.2초 ROS 타이머가 `PoseStamped`와 RViz 화살표를 구성한다. dispatch가 켜져 있으면 기본 `/planning/mission_planning/goal`에 목표를 발행하는 코드가 있다. 기본 비활성 상태에서도 목표 발행자 엔드포인트는 생성되므로 시험에서 이 토픽을 모의 이름으로 바꾼다. 동시에 들어온 요청은 pending을 덮어쓸 수 있다.
5. 이 코드에는 경로 서비스 응답, route 상태와 작업 ID의 상관관계, 서버 정차점 allowlist, 인증, 충전·결제·복귀 상태 머신 연결이 없다. 이미지 URL 환경변수는 제공하지만 영상 송출기도 없다. `GOGUN_FRAME` 변경만으로 LIVE UI의 고정 `map` 블록을 바꿀 수 없다. 브라우저 실행과 ROS 배선은 이번에 검증하지 않았다. [브리지 발행 및 검증](latest/Hjb/06_GoGun_Live/bridge.py#L37), [LIVE 설명](latest/Hjb/06_GoGun_Live/LIVE_README.md)

**좌표 검증의 차단 근거.** 웹 원본 경로의 y 범위는 959.086243–1855.150635이고, CITY30 연속 주행의 고정 목표는 `(-33.519830207891076, -252.32047135890633)`이다. 같은 숫자 좌표계로 놓고 계산한 가장 가까운 웹 후보도 약 1,216.65 좌표 단위 떨어져 있다. 이 계산은 서로 다른 원점·구간 가능성을 가려내는 검사이며 물리 거리 또는 변환식이 아니다. CITY30 지도 생성 코드는 자체 원시 지도점에 `DX=135.058, DY=1509.463, z-DZ` 보정을 하고 UTM 변환도 사용한다. 이 값의 대상은 해당 소스 지도이며 웹 CSV에 적용할 근거가 없다. 포터 로컬 지도 `map_projector_info.yaml`은 LocalCartesianUTM, WGS84 수직 datum, 위도 37.229324117771°, 경도 126.773297906718° 원점을 사용한다. 두 시스템에서 동일 기준점과 방향을 대조해야 하나의 `map` 좌표를 확정할 수 있다. [CITY30 지도 변환](latest/hyojun/ERP42_CITY30/04_map_planning/build_city_map.py#L12), [연속 주행 목적지](latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L15)

## 3. ERP42_CITY30 실행 구조와 복원 조건

[ERP42_CITY30 README](latest/hyojun/ERP42_CITY30/README.md#L14)는 원래 위치가 바뀐 개발 소스 모음이라고 명시하고, [연속 목적지 스크립트](latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py)를 최종 주행 핵심 후보로 지정한다. 10·20·30 km/h 단계, 여러 handoff·parked·복구 후보가 공존한다. 버전 이름이 최신이라는 이유로 후보를 합쳐 실행하거나 launch 두 개를 동시에 올릴 수 없다.

| 구간 | 코드의 역할과 순서 |
|---|---|
| 환경·지도 | Humble, CycloneDDS, MORAI ERP42, K-City lanelet 지도·투영·PCD와 별도 Autoware install 전제. `city30_system_control.launch.xml`은 vehicle/system/map/sensing/localization/perception/planning/control/API를 포함하는 구성 후보. `erp42_adapi.launch.xml`은 기본 AD API를 포함하며, planning group도 여러 컴포넌트를 포함한다. 기본 `sample_vehicle`, `sample_sensor_kit`은 실제 배포 ERP42의 제원 증거가 아니다. |
| 정차 상태 복원 | `city30_restart.py`의 코드 순서는 기존 MORAI 정차·제어 토픽 소유권 확인 → 정차 브레이크 writer → 차량/위치/센서 브리지와 기록된 launch → 핵심 ROS 엔드포인트 확인 → 안전 감시 및 parked V5/모니터 복구. 기록된 argv·SHA·체크포인트를 사용한다. 일반적인 배포 진입점으로 쓸 수 없고 본 작업에서 실행 금지다. |
| 센서·위치 | `EgoVehicleStatus`의 위치와 heading(deg→rad), 속도를 사용해 `nav_msgs/Odometry`를 생성한다. 자세는 `map`, child는 `base_link`, twist는 추정기로 산출하고 ROS node 시각을 붙인다. 이 브리지는 Odometry를 발행하며 TF는 별도 어댑터에 의존한다. VelocityReport는 별도 브리지, 기어 상태는 MORAI gRPC 조회 결과의 GearReport다. |
| 인지·계획 | 감지·지면분할 경로 등은 Autoware 컴포넌트를 사용한다. 별도 신호 브리지는 `TrafficLightGroupArray`를 설정 토픽에 내보내며 LaneletRoute/RouteState와 외부 신호 매핑 자료에 의존한다. 경로 계획의 lanelet 경로와 `/planning/trajectory`, 속도 제한과 정지 요인을 Autoware control이 소비한다. |
| 진입 조건과 주행 후보 | 연속 스크립트는 이전 구간·신호 정지/재시작 보고서, 고정 목표, 승인 lanelet ID 목록, route `SET`, 남은 거리, 유효한 ego·gear·MRM·pause·trajectory를 검증한다. 소스상의 순서는 정차 상태 확인 → 시험 writer로 이관 → Autoware operation/motion 상태 승인 → 게이트 제어 → 신호 정지·도착 확인 → 정차 구성 복원이다. endpoint 하나와 GID/수신 freshness를 검사한다. 실제 경로 생성이나 웹 동적 목표 접수 기능은 이 순서에 없다. |
| 충전 | `city30_virtual_charge_at_goal.py`는 이전 도착 증거, `ARRIVED`, 정차 피드백을 확인해 가상 SOC를 진행시키는 별도 후보. LIVE jobs/결제/실제 충전기/복귀와 연결되지 않았다. |

[시스템 launch](latest/hyojun/ERP42_CITY30/01_environment/city30_system_control.launch.xml), [복원 순서](latest/hyojun/ERP42_CITY30/12_recovery/city30_restart.py#L122), [위치 브리지](latest/hyojun/ERP42_CITY30/03_localization_sensor/morai_localization_bridge_city30_v2.py#L11), [연속 주행의 전제 검사](latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L801), [가상 충전](latest/hyojun/ERP42_CITY30/11_charging/city30_virtual_charge_at_goal.py#L65)

### 구체적인 재현 차단 항목

- 체크아웃에는 CITY30용 OSM·PCD·지도 투영 설정 세트, 원본 지도 JSON, 신호 규제 매핑, 승인 lanelet ID가 든 릴리스 JSON과 주행 체크포인트 증거가 없다. 가용한 로컬 K-City OSM이 CITY30의 경로 ID와 대응하는지도 미검증이다.
- `city30_restart.py`가 요구하는 `morai_acceleration_bridge.py`, `morai_steering_status_bridge.py`, `morai_odom_tf_pose_adapter.py`, `morai_lidar_frame_bridge.py`, `morai_pointcloud_autoware_adapter.py`는 이 브랜치 트리에서 발견되지 않았다. 해당 파일들의 이름을 기존 Porter2 패키지로 바꾸기 전에 토픽·메시지·frame·시각을 비교해야 한다.
- 연속 주행은 원래 위치의 `~/Downloads/city30_commissioning_handoff_v4.py`, `~/morai_ws/tools/{morai_command_converter.py,morai_vehicle_interface_v5_city30_parked_producer.py}`, `~/morai_ws/tools/kcity_city/…/city30_release_….json`과 이전 시험 보고서, blocked latch, parked writer와 모니터 상태를 전제로 한다. 해당 노트북의 지정 경로에서 핵심 파일들이 확인되지 않았다. 체크아웃의 V4 handoff는 요구 SHA와 일치한다. 이름이 같은 `13_development/morai_command_converter.py`는 해시가 다르고 `build_morai_command`도 없다. 함께 들어 있는 `morai_command_converter_copy2.py`의 마지막 개행을 제거한 텍스트 해시는 연속 스크립트의 요구값 `856a3c61…`과 일치한다. 이 확인은 버전 식별에 사용했다. 파일 배치나 import 변경은 하지 않았다.
- `grpcio`, MORAI 생성 protobuf/RPC 모듈, 원래 `gear_bridge_venv`, `rosidl_runtime_py` 및 Autoware/Tier IV 패키지 계열이 별도 필요하다. 지도를 재생성하는 분기는 PyProj와 Shapely 및 원본 자료에 의존한다. `apply_*_dds`, 지도 교체, 복구, handoff, safety trial은 노드·프로세스·시뮬레이션 상태를 변경할 수 있다. 이번의 시험 명령에는 포함하지 않았다.

## 4. ROS 2·HTTP·DDS 인터페이스 비교

| 방향 | 경로와 타입 | 코드상 계약과 확인 사항 |
|---|---|---|
| 일반 웹 작업 | `GOGUN_API`의 `/map`, `/jobs`, `/jobs/{id}`, `/payment` 하위 경로 | HTTP JSON, 포트는 외부 URL로 결정. backend 미포함. |
| LIVE 브리지 | `127.0.0.1:8765/telemetry`, `/goal` | 로컬 HTTP JSON. Streamlit은 이 포트와 독립이며 시험 명령에서 8501을 지정한다. 이미지 URL 포트는 외부 송출 서비스가 정한다. |
| 위치와 속도 | `/ego_vehicle_status` · `morai_ros2_msgs/msg/EgoVehicleStatus` → `/localization/kinematic_state` · `nav_msgs/msg/Odometry` | CITY30 위치 브리지는 Ego SensorDataQoS, Odometry depth 10. LIVE는 depth 5 Best Effort로 Odometry를 받는다. 타입·발행자·frame이 일치하는 경우 코드상 접점이 된다. 실제 그래프 미검증. |
| RViz·목표 | `/gogun/goal_markers` · `visualization_msgs/msg/MarkerArray`; `/planning/mission_planning/goal` · `geometry_msgs/msg/PoseStamped` | 마커 depth 1 Transient Local, 목표 기본 Reliable depth 10. 목표를 어떤 어댑터가 구독하는지는 설치 버전에서 확인한다. |
| 관제 요약 | `/gogun/perception_status`, `/gogun/route_xy` · `std_msgs/msg/String` | 각각 `lane,signal,obstacle`, `frame_id,points` JSON. 브리지의 구독은 Reliable depth 10. 이 형식으로 변환하는 발행 코드는 최신 세 브랜치에서 확인되지 않았다. |
| 경로 서비스 후보 | `/api/routing/set_route_points` · `autoware_adapi_v1_msgs/srv/SetRoutePoints`; `/api/routing/state` | 설치 버전이 제공할 때 목표 자세를 요청하고 route 응답·상태를 기록한다. 공개 계약의 SetRoutePoints는 `UNSET` 상태에서 수락한다. 현재 설치 및 자동 clear 정책은 미확인이다. |
| CITY30 계획·제어 관측 | `/planning/mission_planning/route` · `autoware_planning_msgs/msg/LaneletRoute`, `/planning/trajectory` · `autoware_planning_msgs/msg/Trajectory`; `/control/command/control_cmd` · `autoware_control_msgs/msg/Control` | trajectory는 lanelet route와 다른 단계다. CITY30 일부 구독은 유일 발행자 QoS를 따라가고 GID를 고정한다. 현재 노트북의 실제 launch에서 namespace와 메시지 버전을 대조해야 한다. |
| CITY30 차체 인터페이스 | `/vehicle/status/{velocity_status,gear_status,control_mode}` · `autoware_vehicle_msgs/msg/{VelocityReport,GearReport,ControlModeReport}`; `/control/control_mode_request` · `autoware_vehicle_msgs/srv/ControlModeCommand` | 기어 상태 조회와 Pause에 MORAI gRPC TCP `127.0.0.1:7789`가 보인다. 구동에 관여하는 서비스와 `/ctrl_cmd` 및 시험 전용 actuator 토픽은 본 시험에서 차단한다. |
| DDS | CITY30 복구 전제 `ROS_DOMAIN_ID=0`, `ROS_LOCALHOST_ONLY=0`, `rmw_cyclonedds_cpp` | `cyclonedds_city30.xml`은 수신 버퍼 최솟값 10 MB를 지정한다. 실행 중인 컨테이너의 UDP discovery, 인터페이스, 네트워크·IPC, QoS는 미검증. LIVE 브리지는 실행 셸의 ROS 설정을 상속한다. TCP 8765/7789/9090과 DDS discovery는 별개다. |

공개 Autoware 예시의 목표 어댑터는 fixed-goal 토픽을 받아 경로 서비스에 전달하고 route clear 로직도 갖는다. 이 때문에 기존 Autoware에 LIVE 토픽을 그대로 붙이기 전에 설치된 어댑터와 부수 효과를 확인해야 한다. service response와 route state를 직접 다루는 단일 어댑터가 작업 ID별 결과를 판정하기 쉽다. [Autoware SetRoutePoints](https://docs.autoware.org/main/design/autoware-architecture-v1/interfaces/ad-api/list/api/routing/set_route_points/), [Autoware 목표 어댑터](https://autowarefoundation.github.io/autoware.universe_planning/main/system/default_ad_api_helpers/ad_api_adaptors/), [ROS 2 Humble QoS](https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)

## 5. ERP42·Porter2 차량과 LiDAR 호환성

아래 MORAI 설정은 노트북의 Launcher `SaveFile`에서 읽은 저장값이다. 최신 CITY30 팀 실행 중 선택된 저장 프로필이라는 증거는 없다.

| 비교 | Porter2 | ERP42 |
|---|---|---|
| 모델과 저장 프로필 | `2013_Hyundai_Porter2`, `Sensor/26.R1.H2/SensorInfo_2013_Hyundai_Porter2.json` 및 H2 Ego Network 저장 설정 | `WeGo_ERP42`, `Sensor/26.R1.H3/SensorInfo_WeGo_ERP42.json` 및 H3 Ego Network 저장 설정 |
| LiDAR | VLP16 계열 코드 0, 센서 ID 2, 0.1 s. Native 코드 9, `/lidar/points`, 헤더 `/map` | 동일 모델 코드·센서 ID·주기. 선택된 저장 방식은 Bridge 코드 3, `/lidar3D`, 헤더 `Lidar3D-2`, TCP 9090. JSON의 Native 칸도 `/lidar/points`와 `/map`을 담고 있으나 선택된 방식은 Bridge다. |
| 장착 위치·방향 | (2.580, 0, 1.590) m, RPY 0° | (0.420, −0.009, 0.619) m, RPY 0°. 축이 동일하다고 가정하면 Porter2 장착값 재사용 시 (+2.160,+0.009,+0.971) m 오차. |
| 카메라·상태 | Native `/camera/image/compressed`, `/ego_vehicle_status`, `/object_status` | 저장 Bridge `/image_jpeg/compressed`, `/Ego_topic`, `/Object_topic`. CITY30 코드는 Native 형태의 `/ego_vehicle_status`와 `morai_ros2_msgs`를 요구하므로 팀 운영 프로필 또는 정규화 계층이 필요하다. 두 로컬 센서 저장 파일에 GPS/IMU 항목은 없고 실제 CITY30 센서 목록은 미검증이다. |
| 명령과 피드백 | 노트북의 기존 특정 30 m 경로용 스크립트는 Autoware `/vehicle/command/manual_control_cmd`를 받아 페달 모드 `CtrlCmd`를 구성한다. | CITY30 차량 후보는 게이트 `/control/command/control_cmd`와 기어·작동 모드·pause·emergency를 사용한다. 검토된 converter는 주행 시 속도 모드(km/h), 정차 시 브레이크를 포함한 페달 모드, 조향은 라디안 입력의 부호·정규화 규칙을 사용한다. 시험 스크립트의 35° 환산 기준이나 15° 준비 제한은 차량 실측 제원이 아니다. |

`CtrlCmd`라는 타입 이름이 같아도 선택된 MORAI 통신, 제동 의미, 속도 단위, 최대 전륜 조향각과 부호, 기어·차체 참조점이 일치해야 한다. ERP42 휠베이스·윤거·오버행·센서 TF·조향/제동 실제 특성은 확보한 모델 설정으로 확인되지 않았다. `morai_vehicle_interface_v5_city30_deploy.py`는 `maintenance_hold` 기본값이 있어도 출력 경로가 구성될 수 있다. 조건 이름만으로 무발행을 보증할 수 없으므로 실행 대상으로 넣지 않았다. [ERP42 차량 인터페이스](latest/hyojun/ERP42_CITY30/02_vehicle_bridge/morai_vehicle_interface_v5_city30_deploy.py#L79), [CITY30 변환 모듈](latest/hyojun/ERP42_CITY30/13_development/morai_command_converter_copy2.py), [MORAI 메시지 계약](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/ros-2)

### main 인지와 Hjb 장애물 데모

- [main LiDAR 패키지](latest/main/lidar_perception/README.md)는 ROS 2 Humble C++17/ament 패키지다. `/lidar/points`의 little-endian XYZI 16 B(FLOAT32 x/y/z/intensity)를 받아, 센서 로컬 XYZ에 Porter2 외부 장착 변환을 한 번 적용하고 `base_link`의 XYZIRC → ROI → 지면 분리 → 군집·AABB 순으로 처리한다. 여기서 입력 헤더 `/map`은 센서 저장값이며 점 자체는 글로벌 지도 좌표로 해석하지 않는다. ROI 기본값은 X 3.8–45 m, Y ±8 m, Z −0.8–3.5 m다.
- `/kcity/lidar_perception/{points_xyzirc,roi,ground,non_ground}`는 `PointCloud2` Best Effort/Volatile depth 5, `/obstacles`와 `/markers`의 전체 경로는 같은 prefix 아래 있으며 각각 `kcity_lidar_perception/msg/ObstacleArray`와 `MarkerArray` Reliable/Volatile depth 5다. `ObstacleArray`는 프레임별 ID·AABB·최근접점·XY 거리·점 개수를 제공한다. 분류·속도·시간 추적은 없다. 미수신/오래됨/프레임 거부/빈 후보 배열은 서로 다른 상태이며 빈 배열은 경로 안전 승인 근거가 될 수 없다.
- Porter2 로컬 저장 프로필을 최신 YAML과 대조해 선택된 통신, 센서 ID·주기·토픽·프레임·장착 일치를 확인했다. ERP42 저장 프로필은 기본 `preflight.py`의 Native 코드·파일명·장착 계약과 다르다. ERP42는 실제 입력 표본의 필드/바이트 레이아웃/XYZ 의미 확인 후 별도 프로필, TF·원점, 차체 배제·ROI가 필요하다. main의 소스에 차량 제어 경로는 없다.
- [Hjb detector](latest/Hjb/gogun_obstacle_demo/detector.py#L14)는 기본 `/morai/lidar/points`의 전방 최소 X를 `/gogun/obstacle/distance`의 `Float32`로 보내고, [planner](latest/Hjb/gogun_obstacle_demo/planner.py#L34)는 `/gogun/avoidance/path`에 `nav_msgs/Path`를 구성한다. [controller](latest/Hjb/gogun_obstacle_demo/controller.py#L23)는 `/gogun/vehicle/command`에 `AckermannDriveStamped`를 발행한다. [독립 monitor](latest/Hjb/obstacle_monitor.py#L14)는 `/points_raw` → `/gogun/obstacle_state`의 `String`이다. 둘 다 입력 깊이 10 기본 Reliable로 Best Effort 점군과 바로 맞지 않을 수 있다. detector의 `inf`는 직선 후보, monitor의 유효점 부재는 `CLEAR`가 될 수 있어 safety 입력으로 채택할 수 없다.
- [데모 패키징](latest/Hjb/gogun_obstacle_demo/setup.py#L7)은 내부 Python 패키지와 `resource/gogun_obstacle_demo`, `launch/*.launch.py`를 기대한다. 이 파일 구조에는 내부 패키지와 리소스가 없고 `demo.launch.py`가 루트에 있다. launch는 controller까지 포함하므로 시각화 시험에도 사용하지 않는다.
- 기존 Porter2 `kcity_lidar_point_type_bridge`와 main의 XYZIRC 변환은 중복이다. CITY30 ground-filter 교체 코드와 기존 Autoware 인지는 별도 입력/출력 체인을 갖는다. `non_ground`를 기존 `/perception/obstacle_segmentation/pointcloud`에 병행 투입하면 중복이나 필드·frame 불일치가 생길 수 있다. 관제용으로는 후보 요약만 변환하고, Autoware 인지 입력 연계가 필요해지면 검증된 XYZIRC 경로 하나를 선택하고 비지면 필터·TF·센서 시각·소비 타입을 따로 대조한다. Hjb의 최소 X와 main 수평거리 사이의 차이를 단순 리맵으로 없앨 수 없다. [main 사전 점검](latest/main/lidar_perception/scripts/preflight.py#L43), [CITY30 ground filter 경로](latest/hyojun/ERP42_CITY30/04_map_planning/erp42_apply_ground_filter.py#L16)

## 6. 현재 노트북의 재사용 범위

| 환경 | 확인과 판단 |
|---|---|
| 호스트 OS·Python·ROS 2 | Ubuntu 22.04.5, Humble, 시스템 Python 3.10.12, colcon·CMake·GCC, Fast DDS/CycloneDDS, RViz와 기본 ROS 메시지 존재. `bridge.py`의 ROS import는 이 시스템 환경을 사용하도록 의도되어 있고 웹 앱은 Streamlit 환경과 분리할 수 있다. |
| 웹 앱 의존성 | 기본 Python에서 Streamlit·Plotly가 발견되지 않았고 Requests 2.25.1은 requirements의 2.32 이상 조건에 미달한다. FastAPI·grpcio·Shapely도 기본 Python에서 발견되지 않았다. 설치 보류. Python 3.14의 체크인된 `.pyc` 파일은 설치 환경의 증거로 취급하지 않는다. |
| `/home/a/morai_ws` | `morai_ros2_msgs` 설치본과 setup 존재. CITY30이 가정하는 tools/config/state/gear_bridge_venv·공식 gRPC proto 경로는 미발견. ROS 메시지 재사용 가능성과 전체 CITY30 복원 가능성은 별개다. |
| `/home/a/morai_autoware_ws` | HEAD `7f5af05`, TF Relay, Point Type Bridge, Ground Segmentation, Planning-to-Control Relay 소스 재사용 후보. 기본 `install/` 및 main 독립 설치 기본 경로 `~/.local/share/kcity_lidar_ws/current/install`은 미발견. |
| 기존 Autoware·Docker | 기존 스크립트와 로컬 repos는 CycloneDDS/Domain 0, Core 1.10.0, Universe 0.53.1을 참조한다. Docker 클라이언트는 있으나 소켓 읽기 권한 거부로 `autoware-morai` 실행 상태·이미지·마운트·설치 AD API 확인 불가. `~/autoware/install/setup.bash`도 해당 위치에서 미발견. |
| 기존 MORAI·지도 | 로컬 H2 시뮬레이터 파일과 K-City 저장 시나리오, `~/autoware_data/maps/kcity_full/lanelet2_map.osm`·projector 재사용 후보. 확인한 지도 트리에서 PCD 미발견. CITY30 전용 map ID·원점·PCD와 H3 운영 프로필은 추가 확인. 대용량 재다운로드 대신 팀의 기존 파일 경로 또는 컨테이너 마운트를 확인한다. |

main [과거 검증서](latest/main/lidar_perception/docs/VERIFICATION.md)는 단위·합성 ROS 시험과 특정 Porter2 보관 장면에서의 후보 검출을 기록한다. 이 작업에서 실행한 검증은 전체 최신 트리의 Python AST 230개, XML 7개, YAML 15개 및 RViz 설정 1개 파싱, Bash 구문 3개, 두 앱의 CSV 구조·좌표·동일성, CITY30 의존 파일 해시 및 경로 확인이다. 빌드, 브라우저·ROS graph 연결, 실제 LiDAR 샘플 처리, ERP42 동작은 미실행이다.

## 7. 변경 최소화 통합안

1. **첫 차량 프로필은 기존 Porter2를 사용한다.** 현재 센서 설정과 main 사전 조건이 정적으로 일치하고 기존 TF·점군 어댑터를 확인할 수 있다. ERP42는 Native/Bridge와 실제 입력 계약을 문서화한 뒤 동일한 상위 미션 인터페이스에 별도 프로필로 붙인다. 기존 차량 제어 코드와 CITY30 handoff를 웹 요청에서 호출하지 않는다.
2. **경로 어댑터를 한 곳에 둔다.** `06_GoGun_Live` 브리지의 HTTP·Odometry·마커 구조를 유지한다. `/goal`의 미리보기와 작업 접수를 분리하고, 서버가 승인한 `stop_id`/지도 버전·x/y/z/yaw만 통과시키는 검증을 둔다. 브리지에서 SDK 없이 써도 되는 기존 HTTP 구조를 재사용할 수 있다. `05`와 `06`에서 동일한 작업 생성·조회가 필요해지면 이 서비스에 기존 `/map`, `/jobs` 호환 라우트를 추가해 백엔드를 하나로 유지한다. `GOGUN_API`를 현행 LIVE 8765에 그대로 지정하면 `/map`·`/jobs`가 없어 작동하지 않는다.
3. **요청과 승인 상태를 연결한다.** 고객 요청 ID를 재사용해 중복을 제거하고, `queued → route accepted/rejected → route set`을 분리한다. 시작 위치 freshness, 유효 정차점, 경로 작업 충돌과 서비스 timeout을 처리한다. Autoware의 실제 set-route 서비스 또는 검증된 설치 어댑터 중 하나만 사용한다. 최초 통합은 mock과 격리된 경로 계획만 대상이며 모드 전환·engage·motion-start·복귀·주행은 권한 범위에 넣지 않는다.
4. **읽기 전용 관제 어댑터를 추가한다.** main `ObstacleArray`의 입력 freshness와 후보 수·최근접 거리를 LIVE의 `/gogun/perception_status`에 요약하고, 실제 경로/궤적에서 선택한 단일 소스를 `/gogun/route_xy`로 바꾼다. 좌표계와 타임스탬프를 확인한 후 출력한다. 차선·신호 데이터가 없으면 `미수신`으로 표시한다. 시스템 정지·감속·회피 입력은 별도의 안전 검증 범위다.
5. **원본을 유지한다.** 소스 분기나 기존 워크스페이스를 합치지 않고 독립 팀 파일에서 어댑터·지도 프로필·fixture·read-only launch를 관리한다. 필요한 산출물은 검증된 stop catalogue, 소형 점군 표본, 설치된 ROS 인터페이스 스냅샷, CITY30 복원 manifest와 메시지/지도 버전이다. 실시간 운영 경로를 열기 전에 합성 요청·좌표·경로 결과와 제어 미발행을 독립 증거로 남긴다.

## 8. 단계별 통합 시험 명령

이 절의 런타임 명령은 **후속 오프라인 검증용**으로 작성했다. 이번에는 분석 대상 코드를 실행하지 않았다. 차량 제어 발행, MORAI 시작, Docker 변경, 패키지 설치, 빌드 명령은 포함하지 않았다.

### 1단계 — 소스·환경·자료 확인

```bash
set -eu
ROOT=/home/a/kcity-team-integration
cd "$ROOT"
df -B1 .
du -sB1 .
for branch in main Hjb hyojun; do
  git -C "latest/$branch" log -1 --format='%H %aI %s'
  git -C "latest/$branch" rev-parse --is-shallow-repository
  git -C "latest/$branch" --no-optional-locks status --porcelain
done
for script in latest/main/lidar_perception/scripts/*.sh; do
  bash -n "$script"
done
/usr/bin/python3 -B - <<'PY'
import ast
from pathlib import Path
for root in map(Path, ('latest/main', 'latest/Hjb', 'latest/hyojun')):
    files = sorted(p for p in root.rglob('*.py') if '.git' not in p.parts)
    for path in files:
        ast.parse(path.read_bytes(), filename=str(path))
    print(root, len(files), 'Python sources parsed')
PY
```

### 2단계 — ROS 없는 요청·도착 계약 시험

`generate_request.py`는 stdlib만 사용해 JSON을 출력한다. 연속 스크립트의 `--self-test`는 위조된 입력 구조와 내부 대역 converter를 사용하고 ROS 초기화 전에 종료한다. 두 명령 모두 실제 요청을 전송하거나 컨트롤러를 시작하지 않는다. 첫 명령의 좌표는 CSV 후보이며 유효한 지도 목표의 증거가 아니다.

```bash
set -eu
cd /home/a/kcity-team-integration/latest
/usr/bin/python3 -B Hjb/05_GoGun_KCity/generate_request.py OFFLINE-01
/usr/bin/python3 -B Hjb/06_GoGun_Live/generate_request.py OFFLINE-02
/usr/bin/python3 -B hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py --self-test
```

### 3단계 — 격리 ROS/HTTP에서 마커·거절 확인

기존 그래프와 격리한 한 개의 셸에서 진행한다. user/network/IPC namespace 생성 또는 loopback 설정에 실패하면 여기서 중지한다. 기존 Domain 0에 이 명령을 실행하지 않는다. 이 단계는 웹 의존성이 없어도 실행할 수 있으며, HTTP 입력에는 합성 좌표와 `dispatch=false`만 사용한다. 마지막 요청은 잘못된 frame의 거절을 검사한다.

```bash
unshare --user --map-root-user --net --ipc --fork bash
```

```bash
set -eo pipefail
ip link set lo up
source /opt/ros/humble/setup.bash
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=151 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOG_DIR="$(mktemp -d /tmp/gogun-offline-ros.XXXXXX)"
export GOGUN_ENABLE_GOAL=0 GOGUN_FRAME=map GOGUN_GOAL=/gogun_offline/unused_goal
cd /home/a/kcity-team-integration/latest/Hjb/06_GoGun_Live

/usr/bin/python3 -B bridge.py >"$ROS_LOG_DIR/bridge.log" 2>&1 &
gogun_bridge_pid=$!
trap 'kill "$gogun_bridge_pid" 2>/dev/null || true' EXIT

for attempt in $(seq 1 30); do
  if curl -fsS http://127.0.0.1:8765/telemetry >/dev/null 2>&1; then break; fi
  kill -0 "$gogun_bridge_pid"
  sleep 0.2
done
curl -fsS http://127.0.0.1:8765/telemetry

timeout 12s ros2 topic pub --times 3 --rate 5 /gogun/perception_status std_msgs/msg/String \
  "{data: '{\"obstacle\":\"synthetic_fixture\"}'}"
curl -fsS http://127.0.0.1:8765/telemetry | /usr/bin/python3 -B -c \
  'import json,sys; d=json.load(sys.stdin); assert d["perception_fresh"] and d["perception"]["obstacle"] == "synthetic_fixture"'

curl -fsS -H 'Content-Type: application/json' \
  -d '{"x":1,"y":2,"yaw":0,"frame_id":"map","dispatch":false}' \
  http://127.0.0.1:8765/goal
timeout 12s ros2 topic echo /gogun/goal_markers visualization_msgs/msg/MarkerArray \
  --once --qos-durability transient_local

test "$(curl -sS -o /dev/null -w '%{http_code}' -H 'Content-Type: application/json' \
  -d '{"x":1,"y":2,"yaw":0,"frame_id":"bad_fixture_frame","dispatch":false}' \
  http://127.0.0.1:8765/goal)" = 400
ros2 topic info /gogun_offline/unused_goal --no-daemon --verbose
if ros2 topic list --no-daemon | rg -x '/(ctrl_cmd|city30_commissioning/ctrl_cmd|gogun/vehicle/command|planning/mission_planning/goal)'; then
  exit 1
fi
```

기대 결과는 `enabled:false`, 합성 인지 상태의 HTTP 반영, `queued:true, dispatch:false`, 프레임 `map`의 마커 하나, 잘못된 frame의 HTTP 400, 차단 대상 토픽 미발견이다. `/gogun_offline/unused_goal`의 발행자 존재만으로 목표 메시지 발행 여부를 판정할 수 없다.

### 4단계 — 웹 화면 및 경로 계약 시험

의존성을 충족하는 **이미 설치된** Python을 지정한 경우에만, 일반 사용자 셸에서 DEMO 화면을 시험한다. 이 명령은 외부 `GOGUN_API`를 해제하고 listen 주소를 로컬로 고정한다. 두 폴더는 같은 포트에서 하나씩 실행한다.

```bash
ROOT=/home/a/kcity-team-integration/latest/Hjb
: "${GOGUN_WEB_PY:?이미 설치된 웹 환경의 Python 절대 경로를 지정}"
cd "$ROOT/05_GoGun_KCity"
env -u GOGUN_API PYTHONDONTWRITEBYTECODE=1 STREAMLIT_BROWSER_GATHER_USAGE_STATS=false \
  "$GOGUN_WEB_PY" -m streamlit run app.py --server.address 127.0.0.1 --server.port 8501
```

`06_GoGun_Live`의 DEMO에는 폴더 경로만 바꿔 적용한다. LIVE 화면 통신은 3단계와 **같은 격리 네임스페이스**에서 웹 서버를 띄울 때만 8765에 도달한다. 격리된 loopback의 웹 페이지는 호스트 브라우저에서 바로 열리지 않으므로, 이 경우 같은 네임스페이스의 테스트 클라이언트를 사용한다. 현 노트북의 기본 Python에는 웹 필수 의존성이 없어 이 시험은 보류 상태다.

설치된 Autoware overlay를 승인된 로컬 경로에서 읽을 수 있을 때는 3단계처럼 격리한 셸에서 설치 인터페이스를 먼저 표시한다. 아래는 서비스 요청을 보내지 않는 명령이다. 향후 mock 어댑터가 구현되면 승인된 정차 지점, 좌표 오류, 중복 ID, 이미 설정된 route, mock timeout을 시험하고 응답과 route state를 대조한다.

```bash
: "${GOGUN_AW_SETUP:?기존 Autoware install/setup.bash 경로를 지정}"
test -r "$GOGUN_AW_SETUP"
source "$GOGUN_AW_SETUP"
ros2 interface show autoware_adapi_v1_msgs/srv/SetRoutePoints
ros2 interface show autoware_planning_msgs/msg/LaneletRoute
ros2 interface show nav_msgs/msg/Odometry
ros2 service list --no-daemon -t
```

### 5단계 — 설치본이 있을 때만 합성 LiDAR 통합 시험

설치나 빌드를 하지 않고 **이미 설치·검증된 main 패키지**만 사용한다. 관계없는 테스트 의존성 실행을 피하기 위해 최신 main의 인지 통합 테스트 파일만 지정한다. 이 테스트는 합성 점군, 독립 Fast DDS SHM 설정, 6개 인지 출력, 잘못된 frame, 빈 배열·마커 삭제와 중복 출력을 검사한다. 3단계 브리지 시험과 겹치지 않는 별도 network/IPC 네임스페이스에서 수행한다. 현재 확인한 기본 경로에 설치본이 없어 이 단계는 보류다. `replay_step47.py`는 내부에서 C++ 컴파일을 수행하므로 이 단계의 대체 명령으로 사용하지 않는다.

```bash
set -eo pipefail
: "${GOGUN_LIDAR_SETUP:?기존 kcity_lidar_perception 설치 setup.bash 경로를 지정}"
test -r "$GOGUN_LIDAR_SETUP"
source /opt/ros/humble/setup.bash
source "$GOGUN_LIDAR_SETUP"
cd /home/a/kcity-team-integration/latest/main
export ROS_LOG_DIR="$(mktemp -d /tmp/gogun-lidar-offline.XXXXXX)"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1
/opt/ros/humble/bin/ros2 pkg prefix kcity_lidar_perception
/usr/bin/python3 -B -m pytest -p no:cacheprovider -q lidar_perception/test/test_integration.py
```

**완료 기준.** 동일 지도에서 해석된 정차 목표, 해당 요청에 대응하는 경로 수락 또는 거부, 최신 위치와 인지 상태, 제어 미발행의 증거가 모두 있어야 한다. 현재 확보한 증거로는 코드 계약과 입력 차이를 확인했고 경로 계획·MORAI·차량 제어 통합은 미검증이다. **CONTROL_BLOCKED · DRIVING_PERMITTED=false**
