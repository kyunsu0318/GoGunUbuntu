# STEP INT-8 · ERP42 재현 및 웹앱 통합 준비

2026-12-15 KST · **CONTROL_BLOCKED · DRIVING_PERMITTED=false**

**판정.** INT-7 번들에서 Native ROS 2 ERP42 센서·통신 설정과 Lanelet2 지도 3개, PCD 타일 457개를 확보했다. 파일 구조·참조·바이너리 검사는 통과했으나, **후보 지도와 PCD를 한 쌍으로 사용해 CITY30을 재현할 수 있는 상태는 아니다.** 연속 주행의 고정 목표는 전체 도시 OSM의 lanelet `3006472` 안에 있지만 동봉 PCD의 범위 밖이다. 웹 호출 후보 41개 중 20개는 보정 지도 차로 안에 들어가며 전체 도시 지도 차로 안의 후보는 0개다. 승인한 정차점은 **0개**다.

분석 기준은 `latest/hyojun-int7` HEAD `0d43e060c37283dba4b832fd4a2325c0402e969e`, Hjb `731d446`, 기존 [INT-5 보고서](INT5_REPORT.md)와 오프라인 어댑터다. Porter2 및 `main/lidar_perception`은 제외했다. Git 작업 트리·객체를 확인하고 원본은 수정하지 않았다. 아래 명령의 기준 경로는 `B=latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION`이다.

## 1. Lanelet2와 PCD 무결성

| 대상 | 확인 결과 |
|---|---|
| [lanelet2_map.osm](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map.osm) | generator `KCity-FullCity-Review`, `map_version=0.1`. 노드 110,938개, way 1,845개, lanelet 532개와 신호 규제 relation 35개. `participant:vehicle=yes` 80개, `no` 452개. 로컬 y **−775.046~573.008 m**, z **27.143~37.378 m**. SHA-256 `1f5a782f54297aafae5c06b6a6e3efde894bfba8eca85af89df91e64cb40a3ba`. |
| [lanelet2_map_erp42_centerline_test.osm](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map_erp42_centerline_test.osm) | generator `kcity_csv_to_lanelet2 experimental`, `map_version=2`, 노드 1,952개·way 102개·lanelet 50개, centerline way가 지정된 lanelet 2개. 로컬 y **1088.910~1856.859 m**, z **0.772~1.096 m**. SHA-256 `58ffff44436f1642264fc4f9a8f3f807d4b710c973d62b5e4de34b0402725c90`. |
| [lanelet2_map_erp42_centerline_v2_1797087111765655325.osm](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map_erp42_centerline_v2_1797087111765655325.osm) | 위 test 지도와 way·relation·lanelet ID 동일. 노드 8개 `1002076~1002083`의 local XYZ 중 XY만 이동했고 최대 변위 **0.10 m**다. 차로 외곽의 후보 포함 판정은 동일했다. SHA-256 `cec19a6c0b8b2f1d744648510cd654f64fe9c00a6ff7625d39b919a22aa9cee4`. |
| [프로젝터 설정](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/map_projector_info.yaml) | `projector_type: Local`. OSM의 `local_x/local_y/ele`와 PCD 수치를 직접 대조했다. 위경도 재투영·프레임 추정·지도 생성은 하지 않았다. Autoware의 Local 설정은 로컬 좌표를 사용하며 GNSS 좌표 기능에는 제약이 있다. [Autoware Local 프로젝터](https://autowarefoundation.github.io/autoware_core/latest/map/autoware_map_projection_loader/) |
| [PCD metadata](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/pointcloud_map_metadata.yaml) | 20×20 m 셀, 파일 **457/457** 일치, 중복 키·셀 및 누락·초과 타일 없음. binary little-endian FLOAT32 `x y z intensity`, **2,637,582점**의 길이·WIDTH×HEIGHT·유한값·셀 경계를 확인했다. 전체 XYZ 범위 X **−96.277~237.458**, Y **−99.343~1773.218**, Z **−2.726~12.510 m**. metadata SHA-256과 타일별 SHA-256은 증거 JSON에 있다. [Autoware 지도 파일 구성](https://docs.autoware.org/main/tutorials/integrating-autoware/creating-maps/) |

세 OSM의 XML 파싱, 종류별 ID 중복 검사, node/way/relation 참조 및 좌·우 경계 참조 검사에 통과했다. 이 검사는 설치된 Autoware loader의 Lanelet2 파싱, 차선 연결성, 교통규칙이나 절대 지도 정합을 인증하지 않는다. 새 번들의 Python 16개를 AST로, JSON 3개와 XML 4개를 데이터로 파싱했다. [해시와 상세 검사 결과](int8_evidence.json)

## 2. 실제 주행 지도 식별과 웹 좌표 41개

- **초기 ERP42 시험**은 `lanelet2_map_erp42_centerline_v2_1797087111765655325.osm`을 코드에서 명시한다. 지도 교체 코드의 대상이고 `erp42_arrival_test.py`·`erp42_arrival_resume.py`·`erp42_road_diagnostic_10s.py`가 사용하는 버전이다. 이 참조는 해당 시험의 지도 후보를 특정하지만 연속 CITY30 주행 당시의 로딩 로그를 대체하지 않는다. [교체 지도 지정](../latest/hyojun-int7/ERP42_CITY30/04_map_planning/erp42_apply_centerline_v2.py#L18), [도착 시험](../latest/hyojun-int7/ERP42_CITY30/10_destination/erp42_arrival_test.py#L60)
- **연속 CITY30**의 `DESTINATION=(-33.519830207891076,-252.32047135890633)`은 전체 도시 OSM의 차량 허용 lanelet `3006472` (`source_link=A2256W000343`, `review_only=yes`) 안이고 두 보정 지도 밖이다. 기본 launch 파일명도 `lanelet2_map.osm`이므로 **전체 도시 계열이 가장 일치하는 후보**다. 그러나 동일 OSM 해시의 실제 로딩 증거, route 릴리스 `main_route_ids` 및 중첩하지 않은 실행 argv가 없어 **실제 사용한 최종 지도 파일은 미확정**이다. 연속 실행 소스의 SHA-256은 이전 검토본과 동일하다. [고정 목적지](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L12), [lanelet 3006472](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map.osm#L679297), [route 선행 검사](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L827)
- **전체 도시 OSM과 동봉 PCD의 조합은 승인 보류.** 원본 Local 좌표에서 CITY30 목표의 PCD 셀이 없고 목표 Y는 PCD 최솟값보다 약 **153.0 m** 낮다. 전체 도시 OSM의 z 최솟값 27.143 m는 PCD z 최댓값 12.510 m보다 약 **14.63 m** 높다. 보정 지도와 PCD의 범위는 일부 겹치지만 전체 방향·높이·위치추정 일치까지 입증되지 않았다. PCD 기준이나 OSM을 임의 이동하지 않았다.

| 웹 원본 비교 | 41개 후보 및 가상 차고지 결과 |
|---|---|
| 전체 도시 OSM | lanelet 폴리곤 내부 **0/41**. 경계 최근접 XY 거리 **431.667~1323.685 m**. 가상 차고지는 밖이다. |
| 보정 test / v2 OSM | 각각 차량 허용 차로 내부 **20/41**, 외부 **21/41**. 내부는 CSV 데이터 인덱스 100~2000의 100 간격 값이다. 가상 차고지 `(-3.191398,1069.876099)`는 두 지도 모두 밖으로 최근접 경계까지 **23.118 m**다. |
| PCD | 후보 **23/41**의 XY 셀에 PCD 타일이 있다. **18/41**에는 셀이 없다. 셀에 점군이 있는 것만으로 해당 도로·고도·시작 자세의 유효성을 판정할 수 없다. |
| 정차 승인 | **0/41**. 보정 지도는 정차·주차 구역 태그가 확인되지 않았다. 전체 도시 지도에서 확인된 `stop_line` 28개는 정차 서비스 위치 승인 자료가 아니다. 안전 정차 지점, 접근 방향·z·차량 여유, 출발지부터의 도달 가능성 및 팀 승인 지도가 필요하다. |

[Hjb 후보 생성](../latest/Hjb/06_GoGun_Live/kcity.py#L4), [41개 후보·차고지 상세 증거](int8_evidence.json)

## 3. 기존 어댑터의 신규 지도 기준 오프라인 재검증

[새 검사 스크립트](int8_audit.py)가 각 원본 CSV 점을 세 OSM 및 PCD metadata에 대조한 뒤, Hjb LIVE의 `x,y,yaw,frame_id,dispatch` 본문을 그대로 기존 어댑터에 재생했다. 차로 안의 20개를 포함해 **41개와 차고지 1개 전부 HTTP 409**, `queued=false`, 경로 mock 호출 **0건**이었다. `coordinate_identity_unverified`는 어댑터 기존 차단 모드의 사유다. 이 테스트에서 부분적인 차로 중첩을 정차 승인으로 바꾸거나 좌표를 스냅하지 않았다. 기존 어댑터 구현은 그대로 유지했다.

기존 오프라인 통합 시험 **10개**, 새 번들의 연속 목적지 `--self-test` **14개 그룹**, Hjb 장애물 데모의 INT-4 인메모리 결과 재현이 통과했다. 유효 합성점의 HTTP 202 접수와 모의 경로 수락은 여전히 별도 상태다. 새 지도에서 실제 Autoware 목표를 보내거나 브라우저·DDS·MORAI를 실행하지 않았다. [어댑터 차단 분기](adapter.py#L84), [기존 합성 테스트](test_offline.py), [연속 후보 self-test](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L1140)

## 4. ERP42 센서·NetworkInfo·브리지·Launch

| 구성 | 소스에서 확인한 내용 및 남은 의존성 |
|---|---|
| 팀 센서 | `SensorInfo_WeGo_ERP42.json`에서 모두 Native 코드 9. 카메라 `/camera/image/compressed`, 약 30 Hz, frame `Camera-3`. LiDAR 모델 코드 0, ID 4, 약 10 Hz, `/lidar/points`, **`Lidar3D-4`**, 위치 (0.425, 0.021, 0.600) m, RPY 0. GPS `/gps`, `GPS-1`, 5 Hz. IMU는 대소문자를 구분하는 **`/Imu`**, `IMU-2`, 50 Hz. 별도 `erp42_base_sensors.json`은 코드 1 GPS/IMU만 담아 이 Native 운영 후보를 대체할 수 없다. [팀 LiDAR 설정](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/02_sensor_config/SensorInfo_WeGo_ERP42.json#L193), [IMU 설정](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/02_sensor_config/SensorInfo_WeGo_ERP42.json#L352) |
| 팀 네트워크 | Ego ID 0에서 Native 코드 9. `/ego_vehicle_status`, `/object_status`, `/traffic_light_status`, `/tf`의 `/map → /base_link`, 그리고 `/ctrl_cmd` 구독 설정. INT-5에서 확인한 로컬 H2 빈 센서/H3 Bridge와 다른 파일이며 팀 위치 코드의 입력과 이름이 일치한다. 실제 런타임의 타입·QoS와 H2 장면에 로드된 사실은 미확인. 이 JSON에는 연속 후보가 요구하는 시험 전용 엔드포인트가 확인되지 않았다. TCP 9090의 Bridge 항목은 Native 선택과 별개다. [팀 Ego 통신](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/04_communication/NetworkInfo_WeGo_ERP42.json#L5), [Ego 토픽](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/04_communication/NetworkInfo_WeGo_ERP42.json#L1040) |
| 기본 브리지 | `morai_localization_bridge_city30_v2.py` → `/localization/kinematic_state` Odometry, `morai_velocity_status_bridge_city30_v2.py` → VelocityReport, 같은 디렉터리에 추정기 있음. `morai_grpc_gear_bridge.py`는 TCP 7789 Actor API, `grpcio`, `~/morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto` 생성 모듈 필요. 신호 브리지는 같은 디렉터리의 `city_loop_offline_plan.json`, `kcity2025_regulatory_mapping.json`, `city_loop_signal_worker.py`와 `~/morai_ws/gear_bridge_venv/bin/python`을 요구한다. 이 실행 의존 파일은 여전히 미발견. [Odometry](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/morai_localization_bridge_city30_v2.py#L11), [gRPC 모듈 경로](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/morai_grpc_gear_bridge.py#L10), [신호 JSON](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/city_loop_signal_bridge_city30_ready.py#L17), [신호 worker](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/city_loop_signal_bridge_city30_ready.py#L208) |
| 차량·복원 | 두 V5 후보가 `morai_command_converter`를 import하나 번들 옆에 해당 파일 없음. 기존 팀 소스의 `13_development/morai_command_converter_copy2.py`는 연속 후보의 개행 제거 텍스트 SHA와 일치한다. 원래 배치·실행 해시는 체크포인트가 필요하다. 연속 실행이 요구하는 V4 손인계 원본과 parked writer는 기존 트리에 있으나 원래 홈 경로에는 배치되지 않았다. V5/복구/시험 스크립트를 검증 중 실행하면 차량 출력이나 프로세스 상태에 영향을 줄 수 있다. [V5 의존](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/morai_vehicle_interface_v5_city30_parked_producer.py#L14), [명령 변환 검증](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L211) |
| Launch·DDS | `05_launch`에 system/control, planning group, AD API XML 3개가 있다. `map_path` 필요, 기본 OSM `lanelet2_map.osm`과 PCD `pointcloud_map.pcd`, `sample_vehicle/sample_sensor_kit`, planning preset `default`. `autoware_launch` 하위 컴포넌트, `tier4_vehicle_launch`, global parameter loader, `autoware_default_adapi_universe`와 원래 진단 YAML 경로가 필요하다. 루트 launch를 중복 실행하지 말고 실제 `argv`의 `launch_perception/planning/control` 분리를 확인해야 한다. Domain 0·CycloneDDS 및 10 MB 수신 버퍼 설정은 파일명과 내용 확인 완료. 설치 로더/메시지 ABI·net/IPC는 미검증. [launch 인자](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/05_launch/city30_system_control.launch.xml#L4), [AD API](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/05_launch/erp42_adapi.launch.xml#L4), [DDS](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/04_communication/cyclonedds_city30.xml) |

## 5. LiDAR 인지와 회피 재확인

- **이제 원시 입력 설정은 있다.** Native `/lidar/points`·`Lidar3D-4`에서 실제 `PointCloud2` 수신, XYZ 위치 의미·시각·QoS, 센서→`base_link` TF와 Autoware의 `/sensing/lidar/concatenated/pointcloud` 배선은 아직 확인되지 않았다. `morai_lidar_frame_bridge.py`와 `morai_pointcloud_autoware_adapter.py`는 새 번들과 기존 팀 트리 모두에 없다. 동봉 PCD는 정적 지도 타일이며 원시 LiDAR 수신 기록이 아니다. [복구 코드의 브리지 계약](../latest/hyojun-int7/ERP42_CITY30/12_recovery/city30_restart.py#L9)
- **인지 전처리 경로와 제어 후단은 소스에서 확인된다.** 기존 복구 코드는 CropBox → 지면 분할, 점유 격자·비지면 점군을 기대한다. 연속 스크립트는 Autoware trajectory/Gate를 읽고 신호 정지와 안전 정지를 구분한다. 실제 obstacle stop/slow-down/avoidance 플러그인의 로드, 인지 출력→플래너 구독, 장애물을 피하는 조향과 원래 차선 복귀에 대한 운영 증거는 추가되지 않았다. [인지 복구 토픽](../latest/hyojun-int7/ERP42_CITY30/12_recovery/restore_obstacle_components.py#L33), [Gate 입력](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L193), [Gate 출력 변환](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L638)
- **Hjb 데모와 CITY30 연결은 확인되지 않았다.** 데모 기본 입력 이름은 `/morai/lidar/points`이며 Native 설정과 다르다. 12 m 합성 장애물에서 lateral 후보는 1.5 m까지 만들어졌으나 controller가 고른 첫 `x≥4 m` 점의 y는 0이므로 조향도 0 rad였다. LIVE 인지·경로 표시용 `/gogun/perception_status`, `/gogun/route_xy` 변환 발행자는 새 번들에 없다. [Hjb 데모 리플레이](int4_evidence.json), [Hjb LIVE 인지 구독](../latest/Hjb/06_GoGun_Live/bridge.py#L17)

## 6. 재사용 판정과 추가 자료

호스트의 MORAI H2 장면·ERP42 번들, Humble과 `/home/a/morai_ws/install`의 MORAI 메시지는 재사용 후보로 유지한다. 호스트에 `~/autoware/install/setup.bash`가 없었고 Docker `inspect autoware-morai`는 소켓 권한 거부였다. 기존 스크립트는 컨테이너의 `/opt/ros/humble`, `/opt/autoware` 및 선택적 `/tmp/morai_build/install`을 참조한다. 현재 이미지·마운트·설치 패키지는 읽기 권한이 있는 일반 터미널에서 확인해야 한다. 호스트 기본 Python에는 Streamlit·Plotly가 없고 Requests 2.25.1은 Hjb 요구사항 2.32 이상에 미달했다. 사용할 수 있는 기존 웹 Python 경로가 있을 때만 실행한다. [기존 컨테이너 환경 경로](/home/a/start_autoware.sh:17), [Hjb 의존 범위](../latest/Hjb/06_GoGun_Live/requirements.txt)

팀에 우선 요청할 자료는 다음과 같다.

1. `~/city30_checkpoints/20261214_060243_579490/{manifest.json,evidence/processes.json,RESTART_COMMANDS.txt,restart_plan_v1.json}` 중 당시 생성된 파일과 `evidence/{route.txt,pose.txt,limit.txt,ctrl_graph.txt}`. 실제 `map_path`·`lanelet2_map_file`·PCD 경로/해시, DDS, launch preset, sensor kit 및 컨테이너 배치를 확정한다.
2. `~/morai_ws/tools/kcity_city/city30_final_review_1797142625121323453/city30_release_1797146685363937348.json`, `~/city30_autoware_commissioning_1797188735642546897.json` 및 성공한 신호 정차 증거. **전체 도시 OSM과 같은 Local 원점·높이에서 CITY30 목표를 덮는 해당 PCD와 metadata**, 또는 당시 다른 위치추정 구성을 썼다면 그 설정과 로그가 필요하다.
3. `~/morai_ws/tools/{morai_acceleration_bridge.py,morai_steering_status_bridge.py,morai_odom_tf_pose_adapter.py,morai_lidar_frame_bridge.py,morai_pointcloud_autoware_adapter.py}`, 신호 JSON 2개와 worker, gRPC 생성 소스 및 Python 의존 명세. `~/morai_ws/config/diagnostics_morai/autoware-main.yaml`과 상대 include 파일도 당시 실행본과 맞춰야 한다. 정확한 실행본 확인 없이 유사 사본으로 교체하지 않는다.
4. `R_KR_PR_K-city_2025`·`WeGo_ERP42`의 팀 저장 시나리오/초기 위치와 정차 프로필, 별도 주행 시험 시 사용한 실제 프로필 출처. 웹용 정차 지점 카탈로그에는 승인된 지도 SHA, x/y/z/yaw, lanelet 또는 정차 구역 ID, 접근·정차 허용 정보가 필요하다. **이번에 찾은 Native 센서와 NetworkInfo를 다시 받을 필요는 없다.** 실행 체크포인트의 파일 해시와 다를 경우에만 정확한 저장본을 받는다.

[원래 체크포인트 구조](../latest/hyojun-int7/ERP42_CITY30/12_recovery/city30_checkpoint.py#L99), [INT-5 원래 경로 보충](INT5_REPORT.md)

## 7. 일반 터미널과 후속 시험 명령

### A. 일반 터미널에서 Docker 읽기 전용 점검

현재 권한으로 실패하는 Docker 조회를 일반 터미널에서 수행한다. 이 명령은 설정을 변경하지 않는다. 두 번째 블록은 검사 결과 컨테이너가 **이미 실행 중**일 때만 사용한다.

```bash
docker context show
docker inspect --type=container --format 'state={{.State.Status}} image={{.Config.Image}} image_id={{.Image}} network={{.HostConfig.NetworkMode}} ipc={{.HostConfig.IpcMode}}{{range .Mounts}}{{printf "\n%s -> %s (rw=%t)" .Source .Destination .RW}}{{end}}' autoware-morai
```

```bash
test "$(docker inspect -f '{{.State.Running}}' autoware-morai)" = true &&
docker exec autoware-morai /bin/bash --noprofile --norc -c '
  source /opt/ros/humble/setup.bash
  for setup in /opt/autoware/setup.bash /tmp/morai_build/install/setup.bash; do
    if [ -r "$setup" ]; then printf "%s\n" "$setup"; source "$setup"; fi
  done
  for pkg in autoware_launch autoware_map_loader autoware_map_projection_loader     autoware_planning_msgs autoware_adapi_v1_msgs autoware_control_msgs     morai_ros2_msgs rmw_cyclonedds_cpp; do
    printf "%s " "$pkg"; ros2 pkg prefix "$pkg" || true
  done
'
```

### B. ERP42 오프라인 확인 및 실제 재현 전 순서

```bash
set -euo pipefail
cd /home/a/kcity-team-integration
B="$PWD/latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION"
/usr/bin/python3 -B integration_adapter/int8_audit.py
/usr/bin/python3 -B integration_adapter/test_offline.py -q
/usr/bin/python3 -B "$B/06_execution/city30_autoware_continuous_destination.py" --self-test
```

확인한 Autoware overlay가 있는 셸에서 아래로 인자를 **표시**한다. 실제 launch·route 설정은 하지 않는다.

```bash
B=/home/a/kcity-team-integration/latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION
ros2 launch --show-args "$B/05_launch/city30_system_control.launch.xml" map_path:="$B/01_map"
ros2 launch --show-args "$B/05_launch/erp42_planning_group.launch.xml" map_path:="$B/01_map"
ros2 interface show autoware_adapi_v1_msgs/srv/SetRoutePoints
ros2 interface show morai_ros2_msgs/msg/EgoVehicleStatus
```

원래 실행 순서는 **승인 지도·PCD·launch argv 확인 → MORAI의 팀 시나리오·Native 설정과 일치 검증 → 정차 상태의 단일 writer/브리지 및 Autoware launch 복원 → 위치·인지·planning/Gate 상태 확인 → 기존 경로와 승인 목록 대조**다. 현재는 첫 단계에서 정지한다. `city30_restart.py`의 `boot`와 연속 후보의 `--sim-only-trial`은 제어를 발행하거나 실제 서비스 상태를 바꿀 수 있는 원래 진입점이다. 이번 실행 명령에 포함하지 않았다. [원본 정차 복원 순서](../latest/hyojun-int7/ERP42_CITY30/12_recovery/city30_restart.py#L122)

### C. 웹앱 실시간 관제·미리보기만 연결

이미 승인된 관측용 ROS 그래프가 있을 때의 명령이다. 팀의 ROS overlay와 DDS를 사용한 별도 셸에서 실제 Odometry 이름/타입을 조회한다. `/goal`은 마커 미리보기에만 사용한다. 아래 원본 bridge는 목표 게이트를 끄고 목표 발행자 이름도 `/gogun_offline/unused_goal`로 바꾼다. 기존 포트 8765 서비스를 종료하거나 같은 포트에 둘을 함께 실행하지 않는다.

```bash
cd /home/a/kcity-team-integration
ros2 topic info --no-daemon --verbose /localization/kinematic_state
export ROS_LOG_DIR="$PWD/integration_adapter/int8-ros-log"
env GOGUN_ENABLE_GOAL=0 GOGUN_FRAME=map \
  GOGUN_GOAL=/gogun_offline/unused_goal GOGUN_ODOM=/localization/kinematic_state \
  /usr/bin/python3 -B latest/Hjb/06_GoGun_Live/bridge.py
```

이미 필요한 버전이 설치된 별도 웹 Python을 사용할 때만 두 번째 셸에서 실행한다. LIVE에서 현재 위치/상태를 확인할 수 있다. 첫 번째 셸의 bridge와 Streamlit 서버는 127.0.0.1을 공유하는 호스트/네임스페이스에 있어야 한다.

```bash
: "${GOGUN_WEB_PY:?이미 준비된 웹 의존성의 Python 절대 경로를 지정}"
cd /home/a/kcity-team-integration/latest/Hjb/06_GoGun_Live
env -u GOGUN_API PYTHONDONTWRITEBYTECODE=1 STREAMLIT_BROWSER_GATHER_USAGE_STATS=false \
  "$GOGUN_WEB_PY" -m streamlit run app.py --server.address 127.0.0.1 --server.port 8501
```

ROS 그래프 없이 미리 보기만 필요하면 원본 bridge 대신 `/usr/bin/python3 -B integration_adapter/adapter.py`를 사용한다. 이 기본 모드는 실제 좌표의 dispatch를 차단하며 연구용 합성 상태 점검과 구분된다. 현재 세션에서는 Docker 조회 권한과 TCP 포트 제약이 있어 이 실시간 관제 명령을 실행하지 않았다. [기본 목표 차단](../latest/Hjb/06_GoGun_Live/bridge.py#L15), [소비 토픽·포트](../latest/Hjb/06_GoGun_Live/bridge.py#L18)

새 산출물은 [검사 코드](int8_audit.py), [데이터 증거](int8_evidence.json), 이 보고서다. 원본 지도·센서·소스 및 Docker를 수정하거나 설치·빌드·MORAI 실행·실제 경로 요청·차량 제어를 수행하지 않았다. 작업 공간은 약 114 MiB, SSD 가용량은 약 61.93 GB였다.
