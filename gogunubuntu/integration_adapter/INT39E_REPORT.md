# INT-39E · MORAI H2 재시작 후 Mission Planner 실행 준비

**CONTROL_BLOCKED · DRIVING_PERMITTED=false**

[INT-39 보고서](INT39_REPORT.md)와 기존 [독립 실행기](int39/run.sh)를 재사용했다. 사용자 확인에 따르면 MORAI H2 재시작 후 지도·프로젝터·Odometry·Ego 마커 토픽이 복구됐다. 기존 실행기의 `check`, `start`, `status`에서 `Local` 프로젝터를 확인하고 `map` Odometry의 유효한 자세와 XYZ를 출력하도록 갱신했다.

## 재시작 후 위치 정합

팀 번들 `0d43e060c37283dba4b832fd4a2325c0402e969e`의 `lanelet2_map.osm` (`map_version=0.1`, SHA-256 `1f5a782f54297aafae5c06b6a6e3efde894bfba8eca85af89df91e64cb40a3ba`)을 사용했다. 제공된 `(-14.1535139, -224.2158508, 28.4618721)`은 [lanelet 5043853](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/01_map/lanelet2_map.osm#L675545)의 좌우 경계 안에 있다.

| 항목 | 결과 |
|---|---:|
| 중심선까지 XY 거리 | **0.01353 m** |
| 가장 가까운 차로 경계까지 XY 거리 | **1.480 m** |
| 최근접 중심선 지점의 지도 Z | **28.4631938 m** |
| 차량 Z − 중심선 Z | **−0.0013217 m** |
| 현재 위치부터 CITY30 목적지까지 | **5043853 → 3006472**, 차량 허용 lanelet **80개**, 중심선 투영점 간 **3,983.74 m** |

두 보정 OSM에서는 현재 XY가 차로 밖이다. 지도와 차량 좌표에 변환을 적용하지 않았다. 수치는 제공된 좌표와 파일의 기하 비교다. 차량 heading, 목표 footprint, 로드된 컨테이너 OSM의 해시와 실제 Mission Planner의 경로 수락은 확인하지 못했다. [INT-33 오프라인 검사기](int33_route_audit.py), [팀 고정 목적지](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L23)

```bash
cd /home/a/kcity-team-integration
/usr/bin/python3 -B integration_adapter/int33_route_audit.py --start -14.1535139 -224.2158508
```

## 실행 버전과 차량 설정

- 팀 launch가 포함하는 `tier4_planning_component.launch.xml`과 팀 주행 코드가 읽는 `/planning/mission_planning/route`는 Universe 계획 스택과 일치한다. 당시에 실행된 정확한 패키지 버전과 실행 인자를 보여 주는 팀 체크포인트 `~/city30_checkpoints/20261214_060243_579490/evidence/processes.json`은 제공 자료와 조회 범위에 없었다. 호스트의 `autoware.repos`에 적힌 Universe `0.53.1`은 독립 실행기의 인터페이스 대조 기준이다. `check`는 현재 컨테이너에 설치된 Universe 패키지 버전과 launch 경로를 출력한다. [팀 계획 launch](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/05_launch/erp42_planning_group.launch.xml#L107), [복구 코드의 체크포인트 참조](../latest/hyojun-int7/ERP42_CITY30/12_recovery/city30_restart.py#L43), [Universe 0.53.1 launch](https://raw.githubusercontent.com/autowarefoundation/autoware_universe/0.53.1/planning/autoware_mission_planner_universe/launch/mission_planner.launch.xml)
- 팀 launch의 기본 `vehicle_model`은 `sample_vehicle`다. 다시 조회한 팀 자료·호스트 설정에서 MORAI H2의 WeGo_ERP42에 대응하는 출처가 확인된 `vehicle_info.param.yaml`은 찾지 못했다. 차량 제원은 계속 미확정이며 sample 값은 적용하지 않았다. `start`에는 검증된 ERP42의 휠베이스·윤거·오버행·바퀴 크기·높이·최대 조향각이 있는 YAML이 필요하다. [팀 기본값](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/05_launch/erp42_planning_group.launch.xml#L5), [INT-39의 차량 파라미터 목록](INT39_REPORT.md)

## 읽기 점검 및 조건부 시작

실행기는 [INT-30 DDS 프로필](int30/dds_env.sh)을 재사용한다. 컨테이너의 ROS Humble·Autoware setup 후 `rmw_cyclonedds_cpp`, Domain 0, `ROS_LOCALHOST_ONLY=0`, `ENABLE_AGNOCAST=0`, `CYCLONEDDS_URI` 해제를 적용한다. 별도 INT-35 설정 파일은 작업 공간에서 확인되지 않았다. ROS 2 CLI 조회는 daemon을 사용하지 않는다. 현재 분석 셸은 Docker 소켓 접근이 거부됐다. 다음 명령은 컨테이너 접근 권한이 있는 일반 터미널에서 실행한다.

```bash
cd /home/a/kcity-team-integration
bash integration_adapter/int39/run.sh check
```

`check`는 Universe 실행 파일 두 개와 설치된 launch·planner YAML, `/int25/map/map_projector_info`의 `Local`, `/int25/map/vector_map`의 `map` 헤더, `/localization/kinematic_state`의 pose 프레임과 XYZ를 확인한다. 프로젝터는 이번 재시작 점검에서 읽는 토픽이며 Planner의 직접 입력은 벡터 지도와 Odometry다. [Autoware 프로젝터 설정](https://autowarefoundation.github.io/autoware_core/latest/map/autoware_map_projection_loader/)

검증된 ERP42 YAML을 받은 뒤 컨테이너에서 읽을 수 있는 **기존 절대 경로**를 지정한다. `check`에 경로를 주면 10개 파라미터와 파일 SHA-256을 확인한다. `check`는 노드를 기동하지 않는다.

```bash
read -r -p '검증된 ERP42 차량 YAML의 컨테이너 절대 경로: ' ERP42_VEHICLE_YAML
bash integration_adapter/int39/run.sh check "$ERP42_VEHICLE_YAML" &&
bash integration_adapter/int39/run.sh start "$ERP42_VEHICLE_YAML"
```

`start`는 Mission Planner Universe와 Route Selector만 실행한다. 지도와 Odometry는 기존 토픽에서 읽으며, Planner의 내부 route/state와 Selector의 main/MRM 출력 및 서비스는 `/int39`에 있다. operation mode·modified goal·reroute availability는 private 입력으로 남겨 둔다. 첫 초기화는 지도 그래프와 Odometry를 기다리고, operation mode와 reroute availability는 후속 재경로 조건에 관여한다. 운행 상태나 경로 요청을 발행하는 명령은 없다. 설치 graph와 두 노드의 토픽·서비스·타입, Planner 및 Selector main의 `UNSET`을 확인한다. [Mission Planner 초기화와 재경로 소스](https://raw.githubusercontent.com/autowarefoundation/autoware_universe/0.53.1/planning/autoware_mission_planner_universe/src/mission_planner/mission_planner.cpp)

별도 터미널에서 같은 작업 경로로 이동해 다음을 실행한다. `UNSET`은 지도와 Odometry를 이용한 초기화 상태다. 종료는 `start` 터미널의 **Ctrl+C**이며 새로 띄운 두 프로세스에 적용된다.

```bash
cd /home/a/kcity-team-integration
bash integration_adapter/int39/run.sh status
```

## 오프라인 검증

좌표·고도·80개 진행 방향 연결을 재현했다. 모의 컨테이너 시험에서 setup 이후 DDS 상속, 정상 입력의 읽기 조회, 프로젝터 불일치·Odometry 프레임 불일치·무효 자세의 실행 차단, 차량 YAML 누락 시 실행 차단, 두 실행 파일과 `/int39` remap을 확인했다. 실제 컨테이너 실행 및 `UNSET`은 확인하지 못했다. 기존 map·ego·localization과 그래픽 설정은 유지했고, 실제 경로 요청과 차량 제어 발행은 수행하지 않았다.
