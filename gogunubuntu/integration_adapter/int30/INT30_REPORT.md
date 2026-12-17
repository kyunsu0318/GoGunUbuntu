# INT-30 · RViz2 Lanelet2 지도와 ERP42 실시간 위치

**CONTROL_BLOCKED · DRIVING_PERMITTED=false**

INT-29C에서 수신에 성공한 프로젝터와 벡터 지도 토픽을 재사용한다. 발행자가 없을 때는 기존 컨테이너 `autoware-morai`에서 아래 파일로 필요한 지도 노드만 시작한다.

| 사용 항목 | 경로 또는 토픽 |
|---|---|
| Lanelet2 OSM 및 프로젝터 YAML | `/tmp/erp42-map-int26.lbedcKfO/` |
| INT-29A Lanelet2 파라미터 | `/tmp/erp42-int29a.P9TSxw3h/lanelet.param.yaml` |
| INT-23 MORAI 메시지 overlay | `/tmp/erp42-msgs-int23.RCbq1IPY/install/setup.bash` |
| 프로젝터 및 벡터 지도 입력 | `/int25/map/map_projector_info` · `/int25/map/vector_map` |
| INT-30 출력 | `/int30/map/markers` · `/int30/ego/markers` · `/int30/rviz/tf` |

지도 스크립트는 INT-29C의 필수 remap `/map/vector_map:=/int25/map/vector_map`을 적용한다. 시작 전에 발행자 수를 확인하고, 수신한 프로젝터 유형 `Local`과 벡터 지도 헤더 `map`을 검사한다. 기존 발행자가 있을 때는 수신한 헤더를 확인하는 단계이며 파일 해시는 [INT-25 보고서](../INT25_REPORT.md)에서 별도로 대조할 수 있다.

차량 노드는 `/ego_vehicle_status`에서 XYZ와 heading을 읽는다. 팀 CITY30 브리지처럼 XYZ를 `map`에 그대로 쓰고 heading을 yaw 쿼터니언으로 바꾼다. RViz에서는 파란 박스가 차량을 나타내고 노란 화살표가 전방을 가리킨다. 두 도형은 위치 확인용 크기다. 위치·방향과 화면 추적은 최대 10 Hz로 갱신한다. 유효 샘플이 0.5초 동안 없으면 갱신을 멈추고 마지막 마커는 수명 0.6초 후 사라진다. 추적 화면은 그때까지 확인한 마지막 위치에 머문다. [팀 브리지 좌표 처리](../../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/03_ros2_bridge/morai_localization_bridge_city30_v2.py#L25)

## 일반 터미널 명령

GUI로 로그인한 호스트에서 터미널 3개를 사용한다. **INT-30C 실행기는 각 모드에서 마지막 `setup.bash`를 읽은 뒤 INT-29C의 DDS 설정을 적용한다.** 호스트와 컨테이너 모두 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=0`, `ROS_LOCALHOST_ONLY=0`, `ENABLE_AGNOCAST=0`을 사용하고 `CYCLONEDDS_URI`를 해제한다. 컨테이너 지도 노드와 컨테이너 또는 호스트의 Ego 노드, 호스트 RViz, 스크립트가 부르는 ROS 2 CLI가 이 설정을 상속한다. [공통 DDS 설정](dds_env.sh)

터미널 1에서 지도 및 Lanelet2 시각화 노드를 시작한다.

```bash
cd /home/a/kcity-team-integration
bash integration_adapter/int30/run.sh map
```

터미널 2에서 ERP42 마커와 화면 추적 TF를 시작한다.

```bash
cd /home/a/kcity-team-integration
bash integration_adapter/int30/run.sh ego
```

`ego`는 INT-23 overlay를 읽을 수 있는 호스트를 먼저 사용한다. 호스트에 없으면 동일한 경로를 컨테이너에서 확인한다. INT-23 수신 성공 셸이 컨테이너였다면 아래처럼 지정할 수 있다.

```bash
INT30_EGO_LOCATION=docker bash integration_adapter/int30/run.sh ego
```

터미널 3에서 RViz를 시작한다.

```bash
cd /home/a/kcity-team-integration
bash integration_adapter/int30/run.sh rviz
```

Fixed Frame은 **`map`**, Orbit의 Target Frame은 **`int30_erp42_view`**다. 차량 위치가 수신되면 도로가 차량을 중심으로 표시된다. 마우스 휠로 확대·축소할 수 있다. 추적 중 시점을 옮긴 뒤 다시 차량 가운데로 맞추려면 Views의 **Focal Point**를 `0, 0, 0`으로 맞춘다. 자세 토픽이 아직 없을 때 지도부터 보고 싶으면 Target Frame을 `<Fixed Frame>`으로 선택하고 Focal Point에 INT-25 점검 좌표 `(-13.602, -223.271, 28.461)`를 입력한다. Ego 수신 후 Target Frame을 `int30_erp42_view`로 되돌리고 Focal Point를 다시 0으로 설정한다. [ROS 2 Humble RViz 사용자 가이드](https://docs.ros.org/en/humble/Tutorials/Intermediate/RViz/RViz-User-Guide/RViz-User-Guide.html)

RTX 3050 4 GB 환경을 위해 기본 창은 1024×700, 렌더링 설정은 20 FPS로 제한했다. Lanelet2 지도와 ERP42 마커 두 표시만 켜 두었다. 정적 지도는 Transient Local로 받으며 차로 ID 등 일부 표식은 숨겼다. PCD 로더, 카메라 스트림, LiDAR 스트림 및 RobotModel은 구성에 포함하지 않았다. 실제 GPU 메모리와 프레임률은 실행 시 확인할 항목이다.

## 읽기 점검과 종료

RViz 호스트의 같은 ROS 환경에서 아래 명령으로 DDS 도달 여부와 TF를 확인한다. 지도 마커는 `TRANSIENT_LOCAL`이고, Ego 마커와 TF는 Ego 데이터가 들어오는 동안 갱신된다.

```bash
source /opt/ros/humble/setup.bash
source /home/a/kcity-team-integration/integration_adapter/int30/dds_env.sh
int30_apply_dds
ros2 topic info /int30/map/markers --no-daemon --verbose
ros2 topic info /int30/ego/markers --no-daemon --verbose
timeout 10s ros2 topic echo /int30/rviz/tf tf2_msgs/msg/TFMessage --no-daemon --once
```

지도가 비어 있으면 터미널 1에서 두 `/int25/map/*` 토픽 수신과 visualizer 로그를 확인한다. 호스트에서만 토픽이 보이지 않으면 INT-29C의 DDS 도메인과 컨테이너↔호스트 discovery를 확인한다. 차량만 비어 있으면 터미널 2의 `Showing ERP42 in map` 메시지와 TF 토픽의 `child_frame_id: int30_erp42_view`를 확인한다.

지도 스크립트의 graph 조회 및 메시지 수신은 `--no-daemon`으로 수행한다. DDS 초기화가 실패하면 `DDS 초기화 실패`와 원문 오류를 출력하고 중단한다. 종료 코드와 출력을 확인해 정상적인 미발견을 발행자 0건으로 처리한다. 일반 graph 조회 오류는 `기존 지도 발행자 확인 실패`, 중복 발행자는 단일 출처 확인 실패, 수신 시간 초과는 30초 초과로 각각 출력한다.

종료는 RViz 창을 닫고 터미널 2, 터미널 1 순서로 **Ctrl+C**를 누른다. 지도 스크립트는 자신이 시작한 프로젝터, 벡터 로더, visualizer만 종료한다. 이미 실행 중이던 INT-29C 발행자는 계속 동작한다. 별도 터미널에서 종료해야 한다면, 출력된 PID가 지금도 해당 INT-30 프로세스인지 확인한 다음 아래 명령에서 해당하는 줄을 사용한다.

```bash
kill -TERM "$RVIZ_PID"                      # 호스트 RViz PID
kill -TERM "$EGO_PID"                       # 호스트에서 시작한 Ego PID
docker exec autoware-morai kill -TERM "$EGO_PID"  # Docker에서 시작한 Ego PID
docker exec autoware-morai kill -TERM "$MAP_PID"  # Docker 지도 감독 PID
```

## 검증 상태

- ROS 2 Humble의 격리된 단일 프로세스 시험에서 합성 Ego 자세 두 건의 위치, yaw, 박스·화살표, 화면 추적 TF, 비유한 값 무시와 수신 중단 동작을 확인했다. 기존 호스트의 메시지 overlay를 시험에 사용했다.
- 실행 스크립트 문법과 RViz 설정 구조 및 설치된 Humble 플러그인 이름을 확인했다. 모의 지도 시험에서 발행자 재사용, 중복 발행자 감지, INT-29C 필수 remap, 소유 프로세스 종료를 확인했다.
- INT-30C 오프라인 회귀 시험 5개에서 호스트·컨테이너의 setup이 다른 DDS 값을 설정해도 최종 환경이 적용되는지 확인했다. 지도 자식 프로세스 및 `ros2 topic`의 직접 조회, 호스트·컨테이너 Ego, 호스트 RViz, DDS 초기화 오류와 graph 조회 오류·시간 초과 구분을 모의 환경에서 검사했다. 재현 명령은 `python3 -B integration_adapter/int30/test_dds.py -v`다.
- 현재 분석 셸은 Docker 소켓 접근이 거부되어 컨테이너의 실제 파라미터, INT-23 overlay 경로와 RViz 렌더링을 확인하지 못했다. INT-29C 수신 성공은 사용자가 확인한 결과다.
- 작업 파일은 [run.sh](run.sh), [map.sh](map.sh), [ego_marker.py](ego_marker.py), [erp42_light.rviz](erp42_light.rviz), 이 보고서다.
