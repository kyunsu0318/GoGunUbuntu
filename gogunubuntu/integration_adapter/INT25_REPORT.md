# INT-25 · ERP42 Autoware 지도 로딩 준비

**CONTROL_BLOCKED · DRIVING_PERMITTED=false**

팀 번들 커밋 `0d43e060c37283dba4b832fd4a2325c0402e969e`에서 **`01_map/lanelet2_map.osm` (`map_version=0.1`)와 `map_projector_info.yaml`만** 현재 차량 위치를 확인할 벡터 지도 검사에 사용한다. 제공된 Ego 위치와 CITY30 고정 목적지는 둘 다 이 지도 차로 안에 있다. 번들 PCD는 두 지점을 모두 덮지 않는다. 적합한 PCD 조합, 실제 주행 당시 지도 해시, 설치된 컨테이너의 지도 로딩과 RViz 표시는 미검증이다.

## 위치 브리지와 좌표 기준

- 팀 [localization bridge](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/morai_localization_bridge_city30_v2.py#L15)는 `/ego_vehicle_status`를 sensor-data QoS로 구독하고 `/localization/kinematic_state`에 `nav_msgs/msg/Odometry`를 발행한다. [콜백](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/morai_localization_bridge_city30_v2.py#L25)은 XYZ를 그대로 쓰고 heading만 degree에서 radian으로 바꾼다. [발행부](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/morai_localization_bridge_city30_v2.py#L40)는 속도 추정기가 값을 반환하면 노드 시각으로 스탬프하고 `map` / `base_link` 헤더와 yaw 쿼터니언을 설정한다. 해당 브리지는 GPS 변환, 원점 보정, TF 발행을 수행하지 않는다. 제공 heading의 yaw는 **1.120140 rad**이고 쿼터니언은 `(0, 0, 0.531246, 0.847218)`이다.
- 번들 [프로젝터 설정](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/map_projector_info.yaml)은 `Local`이다. 따라서 Ego XYZ와 OSM의 `local_x/local_y/ele`를 직접 비교했다. 팀 [지도 생성기](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/07_map_converter/build_city_map.py#L24)에는 원본 MGeo 가공용 XYZ 보정이 있고, [OSM 위경도 저장 코드](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/07_map_converter/build_city_map.py#L494)는 별도의 UTM 원점 `(302459.942, 4122635.537)`을 사용한다. 이 값들은 런타임 Ego나 PCD에 적용하지 않았다. [Autoware 지도 프로젝터 설정](https://autowarefoundation.github.io/autoware_core/latest/map/autoware_map_projection_loader/)
- 별도 진단으로만 제공 GPS를 WGS84 / UTM 52N(팀 변환기가 명시한 EPSG:32652)에 투영했다. `(302581.622234, 4123921.906370)`에서 제공 offset `(302595, 4124145)`을 빼면 `(-13.377766, -223.093630)`이다. Ego와 XY 차이는 **0.286 m**이다. 샘플 동시성, GPS 센서 장착 오프셋, 높이 기준 및 장면 전체의 위치 오차는 확인되지 않았다.

## 세 Lanelet2 지도와 PCD 대조

현재 위치는 `(-13.6022329, -223.2714386, 28.4613152)`다. 팀 [CITY30 연속 실행 코드](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L23)의 목적지는 `(-33.519830207891076, -252.32047135890633)`이며 이 상수에는 Z가 없다. 조사에는 세 OSM의 차로 경계 폴리곤 포함 여부와 최근접 선분을 사용했다.

| 번들 OSM | 현재 차량 | CITY30 목적지 |
|---|---|---|
| [`lanelet2_map.osm`](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map.osm#L675545) · `0.1` · 532 lanelets | `5043853` 내부. `vehicle=yes`, `review_only=yes`, `A2256W000172`. 명시 중심선까지 **0.039 m**, 중심선 Z **28.46254 m**로 Ego와 약 **0.00122 m** 차이. 해당 선분 방위 **61.075°**, Ego heading과 **3.105°** 차이. | [`3006472`](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map.osm#L679297) 내부. `vehicle=yes`, `review_only=yes`, `A2256W000343`. 명시 중심선까지 **0.006 m**. |
| [`lanelet2_map_erp42_centerline_test.osm`](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map_erp42_centerline_test.osm) · `2` · 50 lanelets | 외부. 가장 가까운 차로 경계까지 **1312.395 m**. | 외부. 가장 가까운 차로 경계까지 **1341.939 m**. |
| [`lanelet2_map_erp42_centerline_v2_1797087111765655325.osm`](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map_erp42_centerline_v2_1797087111765655325.osm) · `2` · 50 lanelets | 외부. 가장 가까운 차로 경계까지 **1312.395 m**. | 외부. 가장 가까운 차로 경계까지 **1341.939 m**. |

전체 도시 OSM의 파일명은 [CITY30 launch 기본값](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/05_launch/city30_system_control.launch.xml#L35)과 일치한다. 보정 v2의 소스 참조는 [별도 ERP42 도착 시험](../latest/hyojun-int7/ERP42_CITY30/10_destination/erp42_arrival_test.py#L60)에서 확인된다. 현재 확인한 증거로 전체 도시 OSM을 **벡터 검사용**으로 선택했다. 주행 당시 실사용 버전을 확정하려면 그때의 launch 인자, OSM 해시 또는 지도 로딩 기록이 필요하다.

[PCD metadata](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/pointcloud_map_metadata.yaml)와 **457개 타일, 2,637,582점**을 다시 읽었다. metadata와 파일명, payload 길이, 수치 유효성 및 셀 경계가 일치했다. 점의 실제 범위는 X **−96.277~237.458 m**, Y **−99.343~1773.218 m**, Z **−2.726~12.510 m**다. 타일 셀은 20×20 m다. [검사 로직](int8_audit.py#L145)

| 검사점 | 20 m 셀 시작 XY | XY 커버리지 |
|---|---:|---|
| 현재 Ego | `(-20, -240)` | metadata 및 파일에 없음. 전체 PCD 최저 Y보다 **123.929 m** 남쪽이며 Ego Z는 가장 높은 PCD 점보다 **15.951 m** 높다. |
| CITY30 목적지 | `(-40, -260)` | metadata 및 파일에 없음. 전체 PCD 최저 Y보다 **152.978 m** 남쪽이다. 목적지 Z 검사에 필요한 소스 값이 없다. |

## 초기 배치 자료

- **현재 벡터 지도 확인에는 재배치가 필요 없다.** 동일 장면에서 PCD를 사용하는 위치 확인까지 진행하려면 현재 위치와 목적지를 함께 덮는 팀의 검증된 PCD, 또는 일치하는 OSM/PCD 쌍과 팀 MORAI 시나리오의 초기 pose가 필요하다.
- [과거 ERP42 시험용 reset 코드](../latest/hyojun-int7/ERP42_CITY30/13_development/erp42_reset_test_pose.py#L55)에 `(29.984320, 1129.071983, -0.699352)`, yaw **61.726960°**가 있다. 두 보정 OSM의 차로 `1001909` 안이며, 중심선 높이는 약 **0.781 m**로 코드의 높이보다 **1.481 m** 높다. PCD 타일 `kcity_0605_20_1120.pcd`는 해당 XY를 포함하고 타일 내 XY 최근접 점은 **0.079 m**, 그 점의 Z는 **−0.416 m**다. 전체 도시 OSM의 가장 가까운 차로 경계는 **594.518 m** 떨어져 있다. 이 좌표는 과거 시험의 비교 기준으로만 쓸 수 있다. 현재 MORAI 장면·차종에서의 재현과 높이 정합은 미검증이고 reset 코드는 평가 중 실행하지 않았다.

## 일반 터미널에서 실행할 지도 로딩 절차

현재 분석 셸에서는 Docker 소켓 접근이 거부됐다. 아래 절차는 **이미 실행 중인** `autoware-morai`에 접근 가능한 터미널에서 수행한다. 설치 확인 후 OSM 1개와 YAML 1개만 컨테이너의 새 임시 디렉터리에 복사한다. 호스트 작업 디스크의 확인 시점 여유 공간은 **58 GB**, OSM 크기는 약 **26 MiB**다. 아래 명령은 복사 및 지도 표시용이며, 실제 실행은 이번 분석에 포함하지 않았다.

### 1. 재사용할 실행 파일 확인과 새 경로 복사

```bash
(
  set -e
  C=autoware-morai
  SRC=/home/a/kcity-team-integration/latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map
  docker inspect --type container -f '{{.State.Status}} net={{.HostConfig.NetworkMode}}' "$C"
  test "$(docker inspect --type container -f '{{.State.Running}}' "$C")" = true
  docker exec "$C" bash --noprofile --norc -c '
    source /opt/ros/humble/setup.bash &&
    source /opt/autoware/setup.bash &&
    ros2 pkg executables autoware_map_projection_loader &&
    ros2 pkg executables autoware_map_loader &&
    ros2 pkg executables autoware_lanelet2_map_visualizer
  '
)
```

출력에 각각 `autoware_map_projection_loader_node`, `autoware_lanelet2_map_loader`, `autoware_lanelet2_map_visualizer`가 있는지 확인한다. 이름이 다르면 컨테이너에 설치된 패키지의 launch/실행 파일 구성을 먼저 확인한다. CLI의 실행 파일명, 파라미터 및 remap은 노트북의 Autoware Core 1.10.0 소스 백업과 대조했다. 현재 컨테이너의 설치 버전은 미확인이다.

```bash
(
  set -e
  C=autoware-morai
  SRC=/home/a/kcity-team-integration/latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map
  cd "$SRC"
  printf '%s\n' \
    '1f5a782f54297aafae5c06b6a6e3efde894bfba8eca85af89df91e64cb40a3ba  lanelet2_map.osm' \
    'a6fb6af33e164e61a075f9a79eeffa5eca3ead4435dc3de49e811525175b8307  map_projector_info.yaml' |
    sha256sum -c -
  docker exec "$C" df -h /tmp
  STAGE="$(docker exec "$C" mktemp -d /tmp/erp42-int25-map.XXXXXXXX)"
  docker cp "$SRC/lanelet2_map.osm" "${C}:${STAGE}/lanelet2_map.osm"
  docker cp "$SRC/map_projector_info.yaml" "${C}:${STAGE}/map_projector_info.yaml"
  docker exec -i -w "$STAGE" "$C" sha256sum -c - <<'SHA256'
1f5a782f54297aafae5c06b6a6e3efde894bfba8eca85af89df91e64cb40a3ba  lanelet2_map.osm
a6fb6af33e164e61a075f9a79eeffa5eca3ead4435dc3de49e811525175b8307  map_projector_info.yaml
SHA256
  printf 'INT25_MAP_DIR=%s\n' "$STAGE"
  docker exec "$C" df -h /tmp
)
```

### 2. 지도 발행과 시각화

컨테이너 셸 3개를 연다. 각 일반 터미널의 `STAGE`에 위에서 출력된 동일 경로를 입력하고, 각 컨테이너 셸에서 같은 DDS 설정을 사용한다. RViz도 같은 ROS 도메인에서 시작한다. 기존 위치를 함께 볼 때는 센서 수신에 성공한 세션에서 사용한 `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, DDS 설정과 네트워크 도달 여부를 확인한다.

```bash
read -r -p 'INT25_MAP_DIR 값: ' STAGE
docker exec -it -e INT25_MAP_DIR="$STAGE" autoware-morai bash --noprofile --norc
```

각 컨테이너 셸에서 다음을 실행한다.

```bash
source /opt/ros/humble/setup.bash &&
source /opt/autoware/setup.bash &&
test -r "$INT25_MAP_DIR/lanelet2_map.osm" &&
test -r "$INT25_MAP_DIR/map_projector_info.yaml"
```

**터미널 A · 프로젝터 정보**

```bash
ros2 run autoware_map_projection_loader autoware_map_projection_loader_node --ros-args \
  -r __ns:=/int25 -r __node:=map_projection_loader \
  -p "lanelet2_map_path:=$INT25_MAP_DIR/lanelet2_map.osm" \
  -p "map_projector_info_path:=$INT25_MAP_DIR/map_projector_info.yaml" \
  -r /map/map_projector_info:=/int25/map/map_projector_info \
  -r '~/map_projector_info:=/int25/map/map_projector_info'
```

**터미널 B · Lanelet2 벡터 지도**

```bash
ros2 run autoware_map_loader autoware_lanelet2_map_loader --ros-args \
  -r __ns:=/int25 -r __node:=lanelet2_map_loader \
  -p "lanelet2_map_path:=$INT25_MAP_DIR/lanelet2_map.osm" \
  -p 'lanelet2_map_metadata_path:=""' \
  -p center_line_resolution:=5.0 -p allow_unsupported_version:=true \
  -p use_waypoints:=true -p enable_selected_map_loading:=false \
  -r /map/map_projector_info:=/int25/map/map_projector_info \
  -r /map/vector_map:=/int25/map/vector_map \
  -r output/lanelet2_map:=/int25/map/vector_map
```

**터미널 C · RViz용 마커**

```bash
ros2 run autoware_lanelet2_map_visualizer autoware_lanelet2_map_visualizer --ros-args \
  -r __ns:=/int25 -r __node:=lanelet2_map_visualizer \
  -r input/lanelet2_map:=/int25/map/vector_map \
  -r output/lanelet2_map_marker:=/int25/map/vector_map_marker
```

같은 ROS 환경에서 다음 읽기 점검을 수행한다.

```bash
ros2 node info /int25/map_projection_loader
ros2 node info /int25/lanelet2_map_loader
ros2 node info /int25/lanelet2_map_visualizer
timeout 10s ros2 topic echo /int25/map/map_projector_info --once --qos-durability transient_local
timeout 10s ros2 topic echo /int25/map/vector_map --once --qos-durability transient_local --field header
ros2 topic info /int25/map/vector_map_marker --verbose
```

프로젝터의 `Local`, 벡터 지도 헤더의 `map`, 마커 publisher와 `TRANSIENT_LOCAL` QoS를 확인한다. loader의 Lanelet2 파싱 메시지와 경고를 기록한다. 예상 토픽이 없거나 일반 `/map/*` 토픽에 새 publisher가 연결됐다면 이번에 띄운 터미널의 노드만 Ctrl+C로 종료하고 설치 버전의 인터페이스를 확인한다.

### 3. RViz에서 지도와 차량 위치 확인

1. GUI 호스트에서 센서/지도와 통신하는 ROS 환경을 확인하고 `source /opt/ros/humble/setup.bash` 후 `rviz2`를 실행한다. Fixed Frame은 `map`이다. **MarkerArray**를 추가하고 Topic은 `/int25/map/vector_map_marker`, Durability는 **Transient Local**, Reliability는 **Reliable**로 설정한다. Views의 **Orbit**에서 Focal Point를 `(-13.602, -223.271, 28.461)` 근처에 두면 스냅샷의 차로를 찾을 수 있다.
2. 기존 `/localization/kinematic_state` publisher가 있다면 아래 명령으로 발행자와 자세를 확인하고 **Odometry** 표시를 추가한다. 토픽 두 곳 이상의 publisher가 있으면 출처를 먼저 확인한다. 기존 TF가 있다면 **TF**를 추가해 `map → base_link`가 그 위치에 놓이는지 확인한다. 수신한 최신 좌표가 제공 스냅샷과 달라졌다면 비교 기준을 기록한다.
3. Odometry와 TF 둘 다 없으면 지도 시각화와 Ego 원시 메시지 읽기까지만 확인할 수 있다. 실제 차량 위치 표시를 합격으로 기록하는 조건은 선택된 map과 이미 관찰 가능한 자세의 프레임·좌표가 일치하는 것이다. RViz의 `2D Pose Estimate`, `2D Goal Pose` 및 경로 도구는 이 검사에 사용하지 않는다.

```bash
ros2 topic info /localization/kinematic_state --verbose
timeout 10s ros2 topic echo /localization/kinematic_state nav_msgs/msg/Odometry --once
timeout 10s ros2 run tf2_ros tf2_echo map base_link
```

MORAI 사용자 정의 메시지 overlay는 앞의 세 지도 노드에 필요하지 않다. Ego를 읽을 때는 INT-23에서 수신에 성공한 셸을 사용하거나, 복구 경로가 실제로 보이는 동일 환경에서 다음과 같이 확인한다. 이번 분석 호스트에서는 해당 임시 경로가 보이지 않았다.

```bash
source /opt/ros/humble/setup.bash &&
source /tmp/erp42-msgs-int23.RCbq1IPY/install/setup.bash &&
timeout 10s ros2 topic echo /ego_vehicle_status morai_ros2_msgs/msg/EgoVehicleStatus \
  --once --qos-reliability best_effort
```

**검증 범위.** 제공 스냅샷의 오프라인 지도 정합, 번들 PCD 범위, 과거 배치 좌표를 확인했다. Docker 복사, Autoware 지도 로딩, RViz/TF 비교는 일반 터미널에서 확인할 항목으로 남아 있다. 실제 경로 요청, 제어 명령 발행 및 MORAI 배치 변경은 수행하지 않았다.
