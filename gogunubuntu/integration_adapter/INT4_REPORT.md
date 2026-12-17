# STEP INT-4 · ERP42 CITY30 재현 준비 및 장애물 인지·회피 분석

2026-12-15 KST · **CONTROL_BLOCKED · DRIVING_PERMITTED=false**

**결론.** ERP42 CITY30은 기존 Autoware 궤적과 Gate 출력을 받아 주행·제동하는 코드를 갖고 있다. 현재 노트북에서는 팀의 ERP42 지도·승인 lanelet 목록·실행 체크포인트·센서 브리지 일부가 확인되지 않아 원래 구성을 재현할 수 없다. 장애물 인지 출력이 Autoware의 감속·회피·복귀 모듈을 거쳐 차량으로 이어졌다는 운영 증거도 없다. Hjb 데모는 좌측 회피 모양을 만들지만, 데모 제어기와 연결하면 첫 조향 대상의 횡방향 오프셋이 0이 되는 문제를 합성 시험으로 재현했다.

대상은 Hjb `731d446`, ERP42 CITY30 `f5adf68`, `integration_adapter/`다. Porter2와 `main/lidar_perception`은 제외했다. 아래에서 **코드 확인**은 구현이나 설정이 소스에 있다는 뜻이고, **합성 통과**는 ROS 메시지·차량 연결 없이 수행한 시험이다. **실행 미검증**은 활성 노드·실제 센서·시뮬레이터 결과가 확보되지 않았다는 뜻이다. 기존 프로젝트는 수정하지 않았다.

## 1. 기존 ERP42 실행 순서

| 순서 | 런타임 코드가 기대하는 상태와 동작 | 근거 |
|---|---|---|
| 1. 환경·저장자료 확인 | Ubuntu 22.04/Humble, Domain 0, `ROS_LOCALHOST_ONLY=0`, CycloneDDS와 원래 XML, 정확한 checkpoint의 `manifest.json`·`evidence/processes.json`, blocked latch, 복구 스크립트·writer 해시, 기존 설치·지도·실행 디렉터리가 필요하다. `prepare`는 기록된 프로세스의 argv를 모아 plan 파일을 쓴다. `prepare_v2`의 기대값은 상위 Autoware 및 센싱 launch의 LiDAR 관련 자식 컨테이너 5개다. 현재 파일로는 예전 argv를 복구할 수 없다. | [README 분류 및 한계](../latest/hyojun/ERP42_CITY30/README.md#L14), [복원 환경과 사전 조건](../latest/hyojun/ERP42_CITY30/12_recovery/city30_restart.py#L42), [v2 컨테이너 검토](../latest/hyojun/ERP42_CITY30/12_recovery/city30_restart_prepare_v2.py#L42) |
| 2. 정차 상태 부팅 | 이미 로드한 MORAI 장면, 시뮬레이터 정차·Pause, 유일한 Ego 원본과 빈 제어 writer를 확인하고, 정차 브레이크 writer → 차량·기어·위치·센서 브리지 → 체크포인트의 Autoware launch → 핵심 엔드포인트 확인 → Stop Guard/Supervisor → parked V5/모니터 및 RViz 순으로 복원한다. 저장한 launch 조합으로 동작하도록 작성되어 있으며 이름만 보고 XML을 모두 수동 실행하면 중복 노드를 만들 수 있다. | [브리지와 launch 목록](../latest/hyojun/ERP42_CITY30/12_recovery/city30_restart.py#L9), [boot 순서](../latest/hyojun/ERP42_CITY30/12_recovery/city30_restart.py#L122) |
| 3. 경로와 주행 준비 | README가 최종 핵심으로 지목한 연속 목적지 스크립트는 이미 설정된 route, 고정 목적지, 승인 lanelet ID **순서**, 남은 거리, 이전 구간 및 신호 정차/재시작 보고서를 확인한다. 10→20→30 km/h 파일은 개발·승인 단계별 후보여서 부팅 때 일괄 실행하는 노드가 아니다. | [단계 구성](../latest/hyojun/ERP42_CITY30/README.md#L267), [최종 후보 지정](../latest/hyojun/ERP42_CITY30/README.md#L498), [연속 목적지 진입 조건](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L801) |
| 4. 제한 주행과 복원 | 코드상 Autoware 작동·모션 상태에 맞춰 시험 writer를 인계하고 Gate 출력을 변환한다. 중단 또는 도착 후 브레이크·정차를 확인하고 원래 producer, 모드 및 latch를 복원한다. 이 상태 복원은 장애물 회피 후 주행 차선 복귀와 별개다. | [인계 조건](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L846), [Gate 출력 변환](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L638), [정차 구성 복원](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L951) |

## 2. CITY30 지도·lanelet·저장 프로필

| 항목 | 확인 결과와 재사용 판정 |
|---|---|
| ERP42 지도 후보 | 첫 교체 후보는 `~/autoware_data/maps/KCity_START_EXTEND_TEST_DIVIDED_20M/lanelet2_map.osm` → `lanelet2_map_erp42_centerline_test.osm`, 다음 후보는 `lanelet2_map_erp42_centerline_v2_1797087111765655325.osm`이다. 세 정확한 파일이 로컬 지정 경로에서 모두 미발견이다. 교체 스크립트는 경로를 지우고 live map loader를 다시 로드하므로 검사 목적으로도 실행하지 않았다. [첫 교체 후보](../latest/hyojun/ERP42_CITY30/04_map_planning/erp42_apply_corrected_map.py#L18), [v2 파일 경로](../latest/hyojun/ERP42_CITY30/04_map_planning/erp42_apply_centerline_v2.py#L18), [v2 변경 동작](../latest/hyojun/ERP42_CITY30/04_map_planning/erp42_apply_centerline_v2.py#L322) |
| 전체 도시 후보 | 빌더는 팀의 `kcity_loop_candidate.json`·`kcity_loop_geometry.json`로 원본 지도와 보정값을 얻고, UTM52N→WGS84 변환 뒤 `kcity_full_REVIEW_ONLY_*.osm`과 `city_graph_*.json`을 생성한다. 그래프 파일은 `candidate_only:true, drive_authorized:false`로 기록된다. 해당 입력 JSON, ERP42 전용 OSM·PCD·projector의 일치 세트는 확인되지 않았다. 다른 로컬 K-City OSM과 Autoware 단위시험용 PCD는 파일명·출처가 다르다. ERP42 승인 지도 증거로 채택하지 않았다. [빌더 입력](../latest/hyojun/ERP42_CITY30/04_map_planning/build_city_map.py#L14), [투영](../latest/hyojun/ERP42_CITY30/04_map_planning/build_city_map.py#L482), [출력 및 검토 전용 그래프](../latest/hyojun/ERP42_CITY30/04_map_planning/build_city_map.py#L675) |
| 승인 lanelet 경로 | 연속 스크립트는 `~/morai_ws/tools/kcity_city/city30_final_review_1797142625121323453/city30_release_1797146685363937348.json`의 `main_route_ids`를 읽고 `LaneletRoute.segments[].preferred_primitive.id`와 **순서까지 동일**해야 통과시킨다. 목적지 `(-33.519830207891076, -252.32047135890633)`의 `map` 좌표를 검사한다. 릴리스 파일이 없어 ID·연결성·경로 길이의 재현은 미검증이다. [릴리스 경로와 목적지](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L12), [lanelet 대조](../latest/hyojun/ERP42_CITY30/04_map_planning/city30_route_speed_snapshot.py#L71), [pre-handoff 경로 검사](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L827) |
| Hjb CSV 41개 | Hjb의 `PATH[100:-100:100]`을 재현했다. x/y 원본에 아무 변환도 적용하지 않았다. ERP42 원본 `goal_matches`에 그대로 대입한 고정 목표 일치 수는 **0/41**, 가장 가까운 수치 차이는 **1,216.645 원시 좌표 단위**다. 고정 목표 하나와 다른 사실만으로 좌표계 불일치를 확정할 수는 없다. 같은 지도 버전의 복수 기준점, 투영·원점·축·높이, 차선 방향, 목적지 측 정차 허용을 확인해야 한다. 웹 좌표의 ERP42 지도 호환 **확인 0/41, 미검증 41/41**이다. [Hjb 후보 생성](../latest/Hjb/06_GoGun_Live/kcity.py#L4), [ERP42 목표 허용오차](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L69), [41개 후보별 결과](int4_evidence.json), [INT-3 지도 근거](map_audit.json) |
| 로컬 ERP42 차체·센서 | MORAI Launcher에 H2 `erp42.vehicle` 번들과 manifest, H3 `SensorInfo_WeGo_ERP42.json` 및 `NetworkInfo_WeGo_ERP42.json`이 있다. 파일은 재사용 후보다. 선택된 H3 저장 설정은 Bridge 코드 3, LiDAR `/lidar3D`·`Lidar3D-2`·TCP 9090, 약 10 Hz, 장착 좌표 (0.420, −0.009, 0.619) m, RPY 0이다. Native 설정 칸에는 `/lidar/points`와 `/map`이 있으나 선택된 방식은 Bridge다. Ego는 저장된 `/Ego_topic`; CITY30 코드는 Native 형태의 `/ego_vehicle_status`를 요구한다. GPS·IMU 목록은 비어 있고 H3 저장 파일을 실제 CITY30 실행에서 선택했다는 증거도 없다. 차량 launch 기본 `sample_vehicle`·`sample_sensor_kit`은 ERP42 실차 제원을 제공하지 않는다. [CITY30 모델 기본값](../latest/hyojun/ERP42_CITY30/01_environment/city30_system_control.launch.xml#L4), [Ego 입력](../latest/hyojun/ERP42_CITY30/03_localization_sensor/morai_localization_bridge_city30_v2.py#L15) |
| 로컬 런타임 | `~/morai_ws/install/setup.bash` 및 `morai_ros2_msgs` 정의를 확인했다. 이 소스·메시지는 재사용 가능하다. `~/autoware/install/setup.bash`, `~/morai_ws/tools`, 원래 DDS 경로·MORAI gRPC 생성 정의, `~/city30_checkpoints`, lanelet 릴리스와 이전 승인 주행 보고서는 지정 위치에서 미발견이다. Docker 상태 조회는 소켓 권한 제한으로 실패했다. 따라서 이미 설치한 Autoware의 이미지·버전·가동 상태·마운트는 확인하지 못했다. [실행 환경 검사](../latest/hyojun/ERP42_CITY30/12_recovery/city30_restart.py#L72), [이전 보고서 요구](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L801) |

## 3. 기능별 구현 및 근거

| 기능 | Hjb 구현·단계 | ERP42 CITY30 구현·단계 |
|---|---|---|
| **LiDAR 원본 수신** | **독립 데모.** `detector.py`는 기본 `/morai/lidar/points`의 `PointCloud2`를, `obstacle_monitor.py`는 `/points_raw`를 구독한다. 깊이 10의 기본 Reliable 구독이며 원본 발행자가 Best Effort라면 직접 연결되지 않을 수 있다. ERP42 H3 저장 Bridge의 `/lidar3D`와도 이름이 다르다. [detector 수신](../latest/Hjb/gogun_obstacle_demo/detector.py#L14), [monitor 수신](../latest/Hjb/obstacle_monitor.py#L14) | **수신 경로 기대값만 확인.** 복원 스크립트가 `morai_lidar_frame_bridge.py`·`morai_pointcloud_autoware_adapter.py`를 요구하지만 해당 구현은 팀 트리에 없다. 복구 도구의 RAW 입력은 이미 합쳐진 `/sensing/lidar/concatenated/pointcloud`다. 로컬 H3 저장값에서 이 토픽으로 이어지는 센서 어댑터·QoS·TF·타임스탬프는 미검증이다. 출처가 확인된 CITY30 원본 점군이나 bag도 확보되지 않았다. [브리지 목록](../latest/hyojun/ERP42_CITY30/12_recovery/city30_restart.py#L9), [복구 토픽](../latest/hyojun/ERP42_CITY30/12_recovery/restore_obstacle_components.py#L33) |
| **장애물 검출·거리** | **독립 데모, 합성 콜백 통과.** detector는 유한 XYZ의 전방 ROI에서 최소 X를 `Float32`로 출력한다. 전방 깊이이며 유클리드 거리, 물체 크기·분류·추적 또는 궤적상의 충돌 거리가 아니다. 유효점이 없으면 `inf`다. monitor의 전방 필터에는 detector와 같은 X 상한이 없으며 상태만 출력한다. [detector ROI와 거리](../latest/Hjb/gogun_obstacle_demo/detector.py#L30), [monitor 거리](../latest/Hjb/obstacle_monitor.py#L32) | **전처리·점유 격자 복원 코드.** CropBox, 지면 분할, 점유 격자와 최종 비지면 토픽을 취급한다. 확보한 복구 도구는 객체별 거리 산출기나 물체 검출기 구현을 제공하지 않는다. 진단 YAML의 객체 갱신 검사만으로 검출·추적·경로 충돌 거리의 가동을 입증할 수 없다. [복구 노드와 리맵](../latest/hyojun/ERP42_CITY30/12_recovery/restore_obstacle_components.py#L35), [지면필터 플러그인](../latest/hyojun/ERP42_CITY30/04_map_planning/erp42_apply_ground_filter.py#L112), [객체·점군 진단](../latest/hyojun/ERP42_CITY30/13_development/perception.yaml#L1) |
| **감속** | **상태 표시 데모.** monitor의 5 m 초과 12 m 이하 `SLOW_DOWN`은 문자열이다. planner는 이 문자열을 읽지 않으며 controller는 유효 경로에서 고정 2 m/s를 만든다. LIVE UI는 별도의 `/gogun/perception_status`를 표시하며 monitor와 자동 연결되어 있지 않다. [상태 경계](../latest/Hjb/obstacle_monitor.py#L52), [제어기 고정 속도](../latest/Hjb/gogun_obstacle_demo/controller.py#L69), [LIVE 인지 입력](../latest/Hjb/06_GoGun_Live/bridge.py#L17) | **Gate 종방향 값 처리 구현, 장애물 전용 감속은 미검증.** 연속 스크립트는 Gate 종방향 속도·가속도·조향각을 받는다. 해시가 맞는 converter는 감속 또는 매우 낮은 속도 요청을 브레이크 명령으로 바꾸는 보수적 경로가 있다. 별도의 장애물 감속 플러그인이 언제 중간 속도를 생성하는지는 실제 preset 및 출력 증거가 필요하다. [Gate→변환](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L638), [변환의 감속 분기](../latest/hyojun/ERP42_CITY30/13_development/morai_command_converter_copy2.py#L57) |
| **정지** | **데모 출력.** monitor는 5 m 이하 `STOP`, planner는 8 m 이하·NaN·미수신/오래된 값에서 빈 경로, controller는 빈 경로·오래된 경로에서 속도 0이다. 모두 데모 인터페이스다. `inf`는 planner에서 직선 경로가 되며 monitor에서 유효점이 없을 때 `CLEAR`가 나올 수 있다. [정지 분기](../latest/Hjb/gogun_obstacle_demo/planner.py#L40), [출력 기본값](../latest/Hjb/gogun_obstacle_demo/controller.py#L37) | **안전 정지·신호 정지 로직 확인.** 과속과 Gate/route/안전 조건 손실에서 `STOPPING` 및 제동, 신호 정지는 `velocity_factors`의 `traffic-signal`만 선별한다. Safety Supervisor는 독립 제동 검증 미완료를 blocker로 둔다. 정적 장애물 앞에서 감지 → 정지점 → 실제 제동이 있었다는 증거는 없다. [속도·안전 정지](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L518), [신호 필터](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L135), [Safety Supervisor](../latest/hyojun/ERP42_CITY30/06_safety/kcity_safety_supervisor_v1.py#L60) |
| **회피 경로 생성** | **기하 데모.** 8<X<20 m에서 `base_link` 기준 x 방향 0.5 m 간격 41점에 좌측 최대 1.5 m 오프셋을 만든다. 지도·차선·반대차량·충돌 검사는 없다. [회피 곡선](../latest/Hjb/gogun_obstacle_demo/planner.py#L58) | **가로 오프셋 실험 후보.** `erp42_side_shift_probe.py`가 정차 확인 후 수동 `LateralOffset`을 발행하고 behavior path/trajectory/candidate를 전후 비교하도록 되어 있다. LiDAR 장애물에서 입력을 만드는 코드가 없고, 실행 로그나 운영 시작 목록에서 이 실험을 사용했다는 근거가 없다. [시험 토픽](../latest/hyojun/ERP42_CITY30/13_development/erp42_side_shift_probe.py#L18), [발행과 전후 비교](../latest/hyojun/ERP42_CITY30/13_development/erp42_side_shift_probe.py#L137) |
| **조향 제어** | **제어식 존재, 회피 조향 재현 실패.** 첫 x≥4 m 점을 선택해 pure-pursuit 형태로 계산한다. 회피 시작점 x=4 m는 smoothstep의 t=0으로 y=0이다. 합성 12 m 장애물에서 경로의 최대 y는 1.5 m였으나 출력은 2 m/s와 조향 0 rad였다. 이 명령은 `AckermannDriveStamped`의 `/gogun/vehicle/command` 전용이며 ECU/MORAI에 연결된 근거가 없다. [조향점 선택·계산](../latest/Hjb/gogun_obstacle_demo/controller.py#L58), [출력 타입과 토픽](../latest/Hjb/gogun_obstacle_demo/controller.py#L23) | **기존 궤적 조향 전달 구현.** 연속 후보는 raw trajectory follower를 진단용으로 사용하고, actuator에는 Gate의 steering을 사용한다. 정차 조향 준비와 Gate 검증도 있다. 별도 주행 후보에는 경로편차·헤딩 이탈 시 정지 검사가 있다. 장애물을 피해 조향한 실험 결과는 미확보다. [Gate 조향과 피드백](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L396), [시험 writer 발행 구간](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L638), [경로 추종 안전 검사](../latest/hyojun/ERP42_CITY30/05_vehicle_control/erp42_priority_tracking_10s.py#L437) |
| **회피 후 원래 경로 복귀** | **곡선 복귀 모양만 존재.** x=14~20 m에서 y를 1.5→0으로 되돌린다. 기존 lanelet 경로 ID, 이탈/복귀 상태, 차선 중심 수렴 검증이 없으며, 위 조향 문제 때문에 차량 복귀로 볼 수 없다. [복귀 곡선](../latest/Hjb/gogun_obstacle_demo/planner.py#L68) | **운영 경로 복귀 증거 없음.** side-shift 시험은 한 번 발행하고 전후 좌표를 출력한 뒤 종료한다. 연속 주행의 resume은 신호 정지 후 승인된 기존 경로를 계속하는 분기다. parked 복원 역시 노드·정차 상태 복구다. 회피 이후 원래 차선으로 수렴한 lanelet·궤적·차량 위치 기록이 없다. [side-shift 종료](../latest/hyojun/ERP42_CITY30/13_development/erp42_side_shift_probe.py#L174), [신호 정지 상태](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L602) |

Hjb `demo.launch.py`는 detector·planner·controller를 모두 포함한다. ament 엔트리 포인트는 있으나 체크아웃에는 선언된 resource 파일과 내부 Python 패키지, 설치 대상 launch 디렉터리가 없다. 이 demo를 ERP42 부팅 절차에 추가할 수 있는 상태로 확인하지 않았다. [Hjb launch](../latest/Hjb/gogun_obstacle_demo/demo.launch.py#L5), [패키징 선언](../latest/Hjb/gogun_obstacle_demo/setup.py#L7)

## 4. Autoware 인지·회피 활성화와 제어 연결 판정

**실제 활성화는 미검증이다.** 이 단계에서 확인한 것은 서로 다른 실행 역할의 소스상 설정이다.

1. **XML 기본값.** `city30_system_control.launch.xml`과 `erp42_planning_group.launch.xml`은 기본 `launch_perception=true`, `launch_planning=true`, `launch_control=true`, `perception_mode=lidar`, `planning_module_preset=default`, `enable_all_modules_auto_mode=false`를 선언한다. 외부 Autoware 컴포넌트를 조건부 include하며, `planning_module_preset`을 하위 launch로 넘긴다. 개별 회피·장애물 감속/정지 플러그인의 설정과 인지·계획의 실제 토픽 리맵은 이 파일에서 확정할 수 없다. `enable_all_modules_auto_mode=false`는 모든 회피 모듈이 로드되지 않는다는 뜻이 아니다. [시스템 launch 기본값](../latest/hyojun/ERP42_CITY30/01_environment/city30_system_control.launch.xml#L17), [시스템 모드 인자](../latest/hyojun/ERP42_CITY30/01_environment/city30_system_control.launch.xml#L48), [planning include](../latest/hyojun/ERP42_CITY30/04_map_planning/erp42_planning_group.launch.xml#L99)
2. **분리 launch 사용 흔적.** `restore_morai_diagnostics.py`는 시스템/제어 쪽 기존 프로세스 argv에 `launch_perception:=false`, `launch_planning:=false`, `launch_control:=true`, `rviz:=false`가 있어야 진행한다. 이는 해당 시스템/제어 프로세스가 인지·계획을 맡지 않는 구성에 대한 구체적 근거다. 별도 planning process의 실제 옵션은 체크포인트 argv나 설치 launch가 필요하다. 복구 스크립트가 이 조건을 확인하도록 작성된 사실과 실제 당시 실행 결과는 구분해야 한다. 이 복구 코드는 설치 launch를 수정하고 프로세스를 재시작하므로 실행하지 않았다. [argv 검사](../latest/hyojun/ERP42_CITY30/12_recovery/restore_morai_diagnostics.py#L117), [변경·재시작 범위](../latest/hyojun/ERP42_CITY30/12_recovery/restore_morai_diagnostics.py#L139)
3. **전처리 배선 후보.** 복구 코드의 기대 흐름은 `/sensing/lidar/concatenated/pointcloud` → CropBox의 `/perception/obstacle_segmentation/range_cropped/pointcloud` → ScanGroundFilter의 `/perception/obstacle_segmentation/single_frame/pointcloud`이며, raw/ground 점군으로 occupancy grid를 만든다. 최종 `/perception/obstacle_segmentation/pointcloud`와 trajectory·follower·gate를 관측하지만, 최종 점군의 발행 플러그인과 객체의 planner 입력을 직접 확정하지 않는다. 복구 원본의 CropBox 리맵 `~/input/points`·`~/output/points`는 별도 오프라인 패치 후보에서 `input`·`output`으로 변경된다. 최신 주행에서 어느 리맵이 적용됐는지 확인되지 않았다. [복구 배선](../latest/hyojun/ERP42_CITY30/12_recovery/restore_obstacle_components.py#L33), [입출력 관측](../latest/hyojun/ERP42_CITY30/12_recovery/restore_obstacle_components.py#L583), [별도 오프라인 패치](../latest/hyojun/ERP42_CITY30/13_development/city30_integration_stage.py#L112), [패치 검증 범위](../latest/hyojun/ERP42_CITY30/13_development/city30_integration_stage.py#L245)
4. **인지에서 제어까지.** 소스상 확인되는 후단은 `/planning/trajectory`와 `/control/trajectory_follower/control_cmd`를 관측하고 **Gate의 `/control/command/control_cmd`**를 ERP42 변환에 쓰는 부분이다. Hjb `/gogun/obstacle/distance`, `/gogun/obstacle_state`, `/gogun/avoidance/path`, `/gogun/vehicle/command`의 CITY30 소비자는 검색 범위에서 발견되지 않았다. 일반 Autoware의 정적 장애물 회피는 perception·지도·참조 경로를 사용하며, obstacle-stop은 별도 플러그인이다. 이 upstream 기능의 존재가 CITY30에서 로드됐다는 근거는 아니다. 실제 판단에는 최종 preset과 플러그인 목록, 객체/비지면 점군의 planner subscriber, 동일 시각의 궤적·Gate 출력, 회피·복귀 기록이 필요하다. [연속 코드 토픽 목록](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L193), [parked V5 게이트 구독](../latest/hyojun/ERP42_CITY30/02_vehicle_bridge/morai_vehicle_interface_v5_city30_parked_producer.py#L52), [Autoware 정적 장애물 회피](https://autowarefoundation.github.io/autoware_universe/latest/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/), [Autoware 장애물 정지 모듈](https://autowarefoundation.github.io/autoware_core/latest/planning/motion_velocity_planner/autoware_motion_velocity_obstacle_stop_module/)

## 5. 안전 범위 내 재현 준비 명령

### A. 지금 실행 가능한 오프라인 확인

다음 명령은 순수 함수·콜백을 대역 입력으로 시험하고 값만 출력한다. Hjb의 `.publish()` 호출은 인메모리 리스트에만 기록한다. 원본 10·20·30 km/h 및 연속 목적지 스크립트는 `--self-test` 분기에서 종료하는 것을 확인했다. 이번에 네 단계 self-test 모두 통과했다. [10 km/h 진입 분기](../latest/hyojun/ERP42_CITY30/07_speed_10kmh/city30_autoware_commissioning_10kmh_v2.py#L657), [20 km/h 진입 분기](../latest/hyojun/ERP42_CITY30/08_speed_20kmh/city30_autoware_commissioning_20kmh.py#L660), [30 km/h 진입 분기](../latest/hyojun/ERP42_CITY30/09_speed_30kmh/city30_autoware_commissioning_30kmh.py#L667), [연속 목적지 진입 분기](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L1140)

```bash
set -euo pipefail
cd /home/a/kcity-team-integration
/usr/bin/python3 -B integration_adapter/map_audit.py
/usr/bin/python3 -B integration_adapter/int4_static_checks.py
/usr/bin/python3 -B integration_adapter/test_offline.py -q
CITY=latest/hyojun/ERP42_CITY30
for script in \
  07_speed_10kmh/city30_autoware_commissioning_10kmh_v2.py \
  08_speed_20kmh/city30_autoware_commissioning_20kmh.py \
  09_speed_30kmh/city30_autoware_commissioning_30kmh.py \
  10_destination/city30_autoware_continuous_destination.py; do
  /usr/bin/python3 -B "$CITY/$script" --self-test
done
```

### B. 원래 명령·지도·옵션 복구에 필요한 읽기 전용 확인

원래 체크포인트를 받으면 해당 스냅샷에서 지도 경로, launch 역할, 센서·차량 모델, module preset 및 on/off 인자를 확인한다. 아래 명령은 `restart_plan_v1.json`이 있을 때 인자를 **stdout에만** 표시하고 어떠한 프로세스도 실행하지 않는다. 파일이 없으면 실패하며 명령을 추정해서 채우지 않는다.

```bash
/usr/bin/python3 -B - <<'PY'
import json
from pathlib import Path
path = Path.home() / "city30_checkpoints/20261214_060243_579490/restart_plan_v1.json"
if not path.is_file():
    raise SystemExit(f"Missing team restart plan: {path}")
plan = json.loads(path.read_text())
print("plan issues:", plan["issues"])
for item in plan["entries"]:
    argv = item["argv"]
    flags = [arg for arg in argv if arg.startswith(
        ("launch_", "map_path:=", "lanelet2_map_file:=", "pointcloud_map_file:=",
         "vehicle_model:=", "sensor_model:=", "planning_module_preset:=", "perception_mode:=")
    )]
    print(item["key"], item["cwd"], flags)
PY
```

별도 승인된 기존 관측 세션에서만 구성품과 토픽 정보를 조회할 수 있다. 이번에는 그래프 관측을 실행하지 않았다. 설치된 이름이 다르면 `node list` 및 `topic list`에서 실제 이름을 사용한다. `param dump --print`는 YAML을 stdout으로만 표시한다.

```bash
ros2 node list --no-daemon
ros2 component list --no-daemon
ros2 topic list --no-daemon -t
for topic in \
  /lidar3D \
  /sensing/lidar/concatenated/pointcloud \
  /perception/obstacle_segmentation/pointcloud \
  /planning/mission_planning/route \
  /planning/trajectory \
  /control/trajectory_follower/control_cmd \
  /control/command/control_cmd; do
  ros2 topic info --no-daemon --verbose "$topic"
done
# 아래 환경 변수에는 현재 그래프에서 확인한 노드 이름을 넣는다.
ros2 param dump --no-daemon --print "${CITY30_PLANNER_NODE:?Planner node name from node list}"
```

### C. 실제 재현 진입점과 현재 차단 조건

원본은 `city30_restart.py`의 `prepare` 또는 별도 `city30_restart_prepare_v2.py`의 `prepare`로 계획 파일을 작성한다. 원래 `city30_restart.py`의 `boot`는 정차 브레이크 writer와 복구 프로세스를 시작한다. 단계별 주행 및 연속 목적지의 실제 분기는 `--sim-only-trial`이다. 이 분기들은 실제 메시지·서비스·프로세스 상태를 바꾸므로 이번 실행 명령에서 제외했다. `prepare`도 기존 체크포인트에 파일을 작성하므로 실행하지 않았다. 현재의 차단을 해제하려면 팀 승인 지도·프로젝터·PCD·lanelet ID 릴리스, 실제 브리지 소스와 당시의 실행 argv, 일치하는 설치/센서 프로필, 별도의 운용 허가가 필요하다. [원본 boot 진입점](../latest/hyojun/ERP42_CITY30/12_recovery/city30_restart.py#L147), [prepare_v2의 파일 쓰기](../latest/hyojun/ERP42_CITY30/12_recovery/city30_restart_prepare_v2.py#L97)

이번에 새로 생성한 파일은 이 보고서, [오프라인 검사 스크립트](int4_static_checks.py), [수치 결과 및 후보 41개](int4_evidence.json)다. 기존 지도·코드·Docker를 변경하거나 MORAI를 실행하지 않았다. 실제 경로 요청, 제어 발행, 차량 동작 및 실제 회피·복귀 검증도 수행하지 않았다.
