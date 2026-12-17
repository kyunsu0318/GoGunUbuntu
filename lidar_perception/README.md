# K-City LiDAR 장애물 검출

MORAI Porter2의 LiDAR 점군으로 전방 관심 영역의 비지면 점을 추출하고 장애물 후보의 위치와 거리를 발행하는 Ubuntu 22.04 / ROS 2 Humble 패키지입니다. 기존 자율주행과 같은 ROS 도메인에서 센서 토픽을 구독하고 결과는 `/kcity/lidar_perception/` 아래에 발행합니다. Autoware, Docker, MORAI 메시지 패키지, 지도, 글로벌 TF 없이 동작합니다.

**CONTROL_BLOCKED / DRIVING_PERMITTED=false**
이 패키지의 범위는 인지와 시각화입니다. 차량 제어, 감속·정지 판단, 장애물 회피, 경로 계획, Safety Gate, `/ctrl_cmd` 발행은 제외했습니다.

## 설치

GitHub에서 GoGunUbuntu를 다운로드한 뒤 저장소의 루트에서 다음 명령을 실행합니다. ZIP을 사용한 경우에도 압축을 푼 루트에서 같은 명령을 실행합니다.

```bash
bash lidar_perception/scripts/install.sh
```

필요한 apt 패키지와 Humble을 설치하고, ROS 2 apt 소스가 없으면 공식 `ros2-apt-source`로 설정합니다. 최초 설치에는 인터넷과 sudo 권한이 필요합니다. 빌드는 기본 `${XDG_DATA_HOME:-$HOME/.local/share}/kcity_lidar_ws` 내 새 작업 공간에서 진행합니다. 동일 명령으로 다시 빌드할 수 있으며 성공한 빌드가 `current`로 선택됩니다.

```bash
# 개발 도구와 ROS 2 의존성이 이미 있을 때 apt 없이 클린 빌드 및 오프라인 테스트
bash lidar_perception/scripts/install.sh --skip-apt --test

# 의존성 설치를 포함해 검증할 때
bash lidar_perception/scripts/install.sh --test
```

`--workspace 경로`로 작업 공간을 바꿀 수 있습니다. 같은 경로를 실행 스크립트에도 전달합니다. 스크립트는 Humble과 자체 패키지 환경을 불러오며 ROS 도메인과 DDS 설정은 실행한 셸에서 상속합니다. [ROS 2 Humble Ubuntu 설치 문서](https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Installation/Ubuntu-Install-Debs.rst)

## Porter2 센서와 실행

팀원의 기존 MORAI 세션에서 아래 LiDAR 설정을 확인한 뒤 실행합니다. 스크립트는 시뮬레이터를 시작하거나 센서 저장 파일을 변경하지 않습니다. MORAI가 다른 PC에서 실행 중이면 **활성 Porter2 프로필의 센서 저장 JSON**을 ROS 2 PC로 복사해 `--sensor-file`로 지정합니다.

| 항목 | 확인된 저장 설정 |
|---|---|
| 차량, 시뮬레이터 | `2013_Hyundai_Porter2`, `v.R1.260527.H2` |
| 센서 파일과 항목 | `SensorInfo_2013_Hyundai_Porter2.json`, `Lidar3DList`의 대상 ID 0, 센서 ID 2 |
| LiDAR | VLP16 Puck, 모델 코드 0, intensityType 0, frequencyIndex 1, 센서 주기 0.1초 |
| 발행 | ROS 2 Native 활성, `/lidar/points`, 헤더 frameID `/map` |
| 장착 | 위치 (2.58, 0.00, 1.59) m, roll/pitch/yaw (0, 0, 0)° |

```bash
bash lidar_perception/scripts/run.sh --sensor-file ~/SensorInfo_2013_Hyundai_Porter2.json --rviz
```

`--rviz` 생략 시 인지 노드만 시작합니다. 파일 인자 생략 시 현재 디렉터리, 홈 디렉터리, Downloads 또는 .config 아래의 일반적인 MORAI Launcher 저장 위치를 확인합니다. 후보를 하나로 정할 수 없을 때 `--sensor-file`로 지정합니다. `--input-topic`은 센서 저장 파일에도 같은 토픽명이 설정돼 있을 때 사용합니다.

```bash
# 사전 점검만 수행
bash lidar_perception/scripts/run.sh --preflight-only --timeout 20
```

사전 점검은 입력 발행자 1개, PointCloud2 타입, SensorDataQoS 호환성, 출력 토픽 중복, 정상 크기·헤더·필드·유한값과 시각이 증가하는 프레임 2개를 확인합니다. 센서 파일의 모델, ROS 2 Native 방식, 주기, 토픽, 프레임, 장착 위치 및 회전도 비교합니다. 점검 실패 시 메시지를 표시하고 인지 노드를 시작하기 전에 종료합니다. 저장 파일과 실행 중인 센서의 대응은 운영자가 확인해야 합니다. 실행 중 장착 위치 변경은 센서 파일이나 PointCloud2만으로 조회할 수 없습니다.

`/map` 헤더에 들어 있는 센서 로컬 XYZ에 아래 장착 변환을 적용한 뒤 `base_link`로 발행합니다. 전방이 +X, 좌측이 +Y, 상방이 +Z입니다. 이 변환에는 지도나 표준 TF 연결이 필요하지 않습니다.

```text
p_base_link = R(q) * p_morai_lidar + [2.58, 0.00, 1.59] m
q_xyzw = [0, 0, 0, 1]
```

`config/porter2.sensor.yaml`은 MORAI UI 확인용 참조입니다. `config/porter2.param.yaml`은 Bridge, ROI, 지면 분할, 군집 설정입니다. 기본 ROI는 X 3.8~45 m, Y −8~8 m, Z −0.8~3.5 m입니다. RViz2 고정 프레임은 `base_link`입니다. ROS 2 launch를 직접 호출하는 경우 사전 점검을 수동으로 실행해야 합니다.

## 토픽과 메시지

| 방향 | 토픽 | 타입 | 내용 |
|---|---|---|---|
| 입력 | `/lidar/points` | `sensor_msgs/msg/PointCloud2` | XYZI |
| 출력 | `/kcity/lidar_perception/points_xyzirc` | `sensor_msgs/msg/PointCloud2` | Bridge 및 장착 변환 결과 |
| 출력 | `/kcity/lidar_perception/roi` | `sensor_msgs/msg/PointCloud2` | ROI에 포함된 점 |
| 출력 | `/kcity/lidar_perception/ground` | `sensor_msgs/msg/PointCloud2` | 지면으로 분류된 점 |
| 출력 | `/kcity/lidar_perception/non_ground` | `sensor_msgs/msg/PointCloud2` | 비지면 점. 군집 최소 개수 미만 점 포함 |
| 출력 | `/kcity/lidar_perception/obstacles` | `kcity_lidar_perception/msg/ObstacleArray` | 프레임별 장애물 후보 |
| 출력 | `/kcity/lidar_perception/markers` | `visualization_msgs/msg/MarkerArray` | RViz2 상자와 수평 거리 라벨 |

- 입력 XYZI는 little-endian 16바이트입니다. `x/y/z/intensity`는 각각 오프셋 0/4/8/12의 단일 FLOAT32입니다. Organised cloud의 행 패딩을 허용합니다. Cloud 토픽은 Best Effort, Volatile, Keep Last 5입니다.
- 출력 XYZIRC는 little-endian 16바이트입니다. XYZ 오프셋은 동일하고 `intensity/return_type/channel`은 오프셋 12/13/14에서 각각 UINT8/UINT8/UINT16입니다. return_type 0과 channel 65535는 미확인 값입니다. 원본 강도 기본 범위 [0, 255]는 잠정값이고 검출의 군집과 지면 판단은 XYZ를 사용합니다. 유한한 0 강도 점을 유지합니다. 비유한 값을 가진 점을 제외하며 잘못된 레이아웃과 프레임을 거부합니다.
- `ObstacleArray`는 `header`와 `Obstacle[] obstacles`로 구성합니다. 각 후보에는 프레임 내부 `id`, AABB 중심 `center`, XYZ 길이 `size`, 가장 가까운 관측점 `nearest_point`, `nearest_distance_xy_m = hypot(x,y)`, `point_count`가 들어갑니다. 거리는 `base_link` 원점에서 계산합니다. 범퍼 여유와 지도 좌표는 제공 범위에 포함되지 않습니다. ID는 프레임마다 다시 부여합니다.
- 출력 헤더는 입력 시각을 유지합니다. 장애물 배열과 MarkerArray는 Reliable, Volatile, Keep Last 5입니다. 정상 프레임에서 군집이 없으면 빈 배열을 발행합니다. 미수신, 프레임 거부, 빈 후보 배열 모두 빈 공간을 보증하지 않습니다.

## 검출 범위와 기존 STEP 자료

검출 과정은 XYZI → XYZIRC/장착 변환 → ROI → 방위각별 지면 분할 → 3D 복셀 연결 요소 → AABB·거리입니다. 지면 분할은 기준 높이, 이전 지면점, 국소·전역 경사와 최대 연결 간격을 사용합니다. 군집은 0.36 m 복셀의 26-이웃 연결 요소 중 4점 이상입니다. 따라서 가까운 군집이 합쳐지거나 희소한 물체가 갈라질 수 있습니다.

`/object_status`의 `morai_ros2_msgs/msg/ObjectStatusList`는 시뮬레이터가 제공하는 객체 정보입니다. `npc_list`, `pedestrian_list`, `obstacle_list`에 객체 ID와 위치 등 시뮬레이션 상태가 들어갑니다. STEP 46~47에서는 좌표·정답 검토에 사용했습니다. 이 패키지는 이 토픽을 구독하지 않으며 LiDAR 군집과 정답을 자동 매칭하지 않습니다. [MORAI ROS 통신 메시지](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/ros-2#Object-Info)

| 자료 | 반영 내용 |
|---|---|
| Bridge 및 호스트 검사 | Apache-2.0 변환 소스와 회귀 테스트, Porter2 장착값 및 입력 스키마 |
| STEP 44 | 원본 강도 0 판정의 한계와 포커스 후보의 UNKNOWN 의미 반영. 순번 기반 포커스 제거는 이 배포의 런타임에 포함되지 않습니다 |
| STEP 45 | 기존 Autoware 필터의 66쌍 정지 시험을 참고. 해당 시험의 지면·장애물 정확도는 미평가 |
| STEP 46 | MORAI 객체 정답 경로의 좌표·단위 확인 조건을 문서에 반영 |
| STEP 47 | 두 보관 장면의 회귀 재생에 동일한 화물 상자 관측 영역 사용. 경로·차량 제어 코드는 배포 대상에서 제외 |

[검증 보고서](docs/VERIFICATION.md)에 시험 결과, 재사용 범위와 미검증 항목을 기록했습니다. 소스와 설정의 라이선스는 [LICENSE](LICENSE)와 [NOTICE](NOTICE)에서 확인할 수 있습니다.

## GoGunUbuntu Autonomous Driving
LiDAR perception for the GoGunUbuntu project.
