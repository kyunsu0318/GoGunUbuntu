# INT-39 · ERP42 Mission Planner 독립 실행 준비

**CONTROL_BLOCKED · DRIVING_PERMITTED=false**

MORAI H2 재시작 후의 위치와 최신 실행기 점검은 [INT-39E 보고서](INT39E_REPORT.md)에 기록했다.

`autoware_mission_planner_universe`의 **Mission Planner와 Route Selector**만 시작하는 [실행기](int39/run.sh)를 작성했다. 기존 벡터 지도와 Odometry를 입력으로 사용하며 경로 토픽과 서비스를 `/int39`에 배치한다. **MORAI H2의 WeGo_ERP42와 일치하는 차량 파라미터 YAML은 확보되지 않았다.** 이 파일이 없으면 `start`는 차단된다. 설치 및 지도·Odometry 확인은 `check`로 진행할 수 있다.

## 팀 CITY30에서 확인한 버전 및 차량 자료

- 팀 launch는 `tier4_planning_component.launch.xml`을 포함하며, 팀 실행 코드는 `/planning/mission_planning/route`와 `/api/routing/state`를 읽는다. 이는 Autoware Universe 계획 스택의 표준 연결과 일치한다. 팀 커밋 `0d43e060c37283dba4b832fd4a2325c0402e969e`에 당시 설치 패키지 버전과 실행 argv를 확정할 기록은 확인되지 않았다. 복구 코드가 읽는 `~/city30_checkpoints/20261214_060243_579490/evidence/processes.json`과 당시 Autoware overlay 기록이 필요하다. 호스트의 `autoware.repos`에 Core `1.10.0`, Universe `0.53.1`이 선언되어 있다. [팀 계획 launch](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/05_launch/erp42_planning_group.launch.xml#L107), [팀 route 구독](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/06_execution/city30_autoware_continuous_destination.py#L193), [복구 코드](../latest/hyojun-int7/ERP42_CITY30/12_recovery/city30_restart.py#L43), [호스트 버전 선언](/home/a/autoware/repositories/autoware.repos:36), [Autoware 계획 스택 구성](https://docs.autoware.org/main/design/autoware-architecture-v1/components/planning/)
- 독립 실행 후보는 사용자가 설치를 확인한 **Universe** 패키지다. upstream `0.53.1`의 두 실행 파일과 private 엔드포인트 계약을 기준으로 작성했다. `check`가 현재 설치의 `package.xml` 버전과 실제 launch 경로를 출력하고 필요한 remap과 planner YAML을 검사한다. 이 패키지 버전은 과거 팀 실행 버전과 별개로 기록할 값이다. [Universe 0.53.1 공식 launch](https://raw.githubusercontent.com/autowarefoundation/autoware_universe/0.53.1/planning/autoware_mission_planner_universe/launch/mission_planner.launch.xml)
- 팀 launch와 global parameter loader의 기본 인자는 `sample_vehicle`다. 이는 당시 유효 ERP42 파라미터를 증명하지 않는다. 팀의 [센서 JSON](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/02_sensor_config/SensorInfo_WeGo_ERP42.json)은 센서 배치 자료다. 노트북의 [H2 ERP42 에셋 manifest](/home/a/Downloads/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/Bundle/v.R1.260527.H2/erp42.vehicle.manifest)에서도 Autoware용 차량 치수 YAML을 확인하지 못했다. [팀 global parameter 로더 연결](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/05_launch/erp42_planning_group.launch.xml#L54)
- 공개 자료의 **ERP-42 PRO** 차체는 **1,820 × 1,108 × 558 mm**이고, 별도 연구의 **ERP-42 모델** 휠베이스는 **1.04 m**다. 두 자료가 이번 MORAI H2의 동일 모델 설정을 가리킨다는 근거가 없어 입력값으로 채택하지 않았다. [ERP-42 PRO 장비 등록](https://gbrems.gbtp.or.kr/equip/equipDetail/11973), [ERP-42 연구 모델 제원](https://www.mdpi.com/2504-446X/8/11/685)

팀원 또는 MORAI 모델 자료에서 받아야 할 항목은 **해당 H2 WeGo_ERP42의 승인된 `vehicle_info.param.yaml` 원본과 출처**다. 필요한 키는 `wheel_radius`, `wheel_width`, `wheel_base`, `wheel_tread`, `front_overhang`, `rear_overhang`, `left_overhang`, `right_overhang`, `vehicle_height`, `max_steer_angle`이며 단위는 m와 rad다. 실행기는 10개 키만 검증해 노드 파라미터로 넘기고, YAML SHA-256과 계산된 차체 길이·폭·높이·휠베이스를 표시한다. 차체 길이는 `wheel_base + front_overhang + rear_overhang`, 폭은 `wheel_tread + left_overhang + right_overhang`이다. [VehicleInfoUtils 파라미터](/home/a/kcity_resume_backup_20261214_184429/kcity-core-1.10.0.9SNpbH/core/common/autoware_vehicle_info_utils/include/autoware/vehicle_info_utils/vehicle_info_utils.hpp:35), [차체 크기 산식](/home/a/kcity_resume_backup_20261214_184429/kcity-core-1.10.0.9SNpbH/core/common/autoware_vehicle_info_utils/src/vehicle_info.cpp:124)

## 입력 및 격리

| 용도 | INT-39 연결 |
|---|---|
| 벡터 지도 | `~/input/vector_map` → `/int25/map/vector_map` · `LaneletMapBin`, Reliable/Transient Local |
| 차량 자세 | `~/input/odometry` → `/localization/kinematic_state` · `Odometry`, Reliable/Volatile |
| 초기화 상태 | Planner가 지도 그래프와 Odometry를 받은 뒤 `/int39/mission_planner/state`에 `UNSET`을 발행하고, Selector가 이를 받아 `/int39/route_selector/main/state`를 갱신한다. |
| operation mode, reroute availability, modified goal | Planner의 private `input/*`에 둔다. 참고 소스에서 초기화는 지도와 Odometry로 이루어진다. 재경로에는 실제 operation mode가 필요하고 자율 모드 재경로에는 reroute availability 및 안전 조건도 적용된다. |
| 경로·서비스 | 내부 Planner의 `/int39/mission_planner/{route,state,clear_route,set_lanelet_route,set_waypoint_route}`와 Selector의 `/int39/route_selector/{main,mrm}/...`를 사용한다. 초기화 확인 때 route 서비스는 조회만 한다. |

직접 두 실행 파일을 시작하고, global parameter loader는 실행하지 않는다. 검증된 vehicle 키는 Mission Planner에 직접 전달한다. TF 입력도 `/int39/tf*`로 격리한다. 같은 `map` 프레임의 지도와 Odometry 연결이 이번 범위다. `status`와 시작 후 자체 점검은 Planner/Selector 두 노드의 토픽·서비스·클라이언트와 타입을 조회하고, 두 상태 토픽의 `UNSET`을 확인한다. `UNSET`은 입력 초기화 관측값이다. [Universe 초기화와 재경로 처리](https://raw.githubusercontent.com/autowarefoundation/autoware_universe/0.53.1/planning/autoware_mission_planner_universe/src/mission_planner/mission_planner.cpp), [Route Selector 상태 전달](https://raw.githubusercontent.com/autowarefoundation/autoware_universe/main/planning/autoware_mission_planner_universe/src/mission_planner/route_selector.cpp)

## 일반 터미널에서 실행하는 순서

`autoware-morai` 안에서 ROS Humble과 Autoware setup을 읽고 나서 `rmw_cyclonedds_cpp`, domain `0`, `ROS_LOCALHOST_ONLY=0`, `ENABLE_AGNOCAST=0`을 적용하고 `CYCLONEDDS_URI`를 해제한다. 그래프 CLI는 daemon 없이 직접 조회한다.

```bash
cd /home/a/kcity-team-integration
bash integration_adapter/int39/run.sh check
```

위 명령은 설치된 실행 파일과 입력만 검사한다. 차량 YAML이 **확인된 뒤** 다음처럼 컨테이너에서 읽을 수 있는 실제 절대 경로를 입력한다. 시작 전 지도와 Odometry의 `map` 헤더를 확인한다.

```bash
read -r -p '검증된 ERP42 YAML의 컨테이너 절대 경로: ' ERP42_VEHICLE_YAML
bash integration_adapter/int39/run.sh start "$ERP42_VEHICLE_YAML"
```

별도 터미널에서 입력, 격리 및 `UNSET`을 다시 확인한다. 종료는 `start`를 실행한 터미널에서 **Ctrl+C**이며 이번에 생성한 두 프로세스에만 적용된다.

```bash
cd /home/a/kcity-team-integration
bash integration_adapter/int39/run.sh status
```

## 5043853 → 3006472 연결성 재검증

현재 출발 차로 `5043853`과 목적지 `3006472`는 팀 OSM에서 차량 허용 차로 **80개**, 중심선 기준 **3,983.60 m**로 연결된다. 아래는 실제 요청을 만들지 않는 검증 명령이다. INT-33의 추적 좌표에서 재현한 뒤, 새 Odometry 스냅샷을 검사할 때만 `--start`에 읽은 XY를 적용한다. 결과에서 시작·끝 lanelet과 OSM 해시를 대조한다. 이후 `status`의 `UNSET`을 확인하는 데까지가 이번 실행 절차다. 팀의 실제 승인 목적지 pose와 과거 `main_route_ids`, 설치 Planner의 경로 수락 여부는 미검증이다. [INT-33 전체 차로 ID 및 근거](int33_evidence.json)

```bash
cd /home/a/kcity-team-integration
/usr/bin/python3 -B integration_adapter/int33_route_audit.py --start -14.0868883 -224.0942841
```

## 검증 결과

차량 키·샘플 거부, 설치 launch 계약 검사, 모의 그래프의 `UNSET`과 외부 경로 엔드포인트 거부를 시험했다. 모의 컨테이너 실행에서는 `check`가 노드를 시작하지 않는지, 차량 파일 누락이 실행을 막는지, setup 이후 DDS 값이 두 자식 프로세스에 전달되는지 확인했다. 로컬 ROS 2 Humble에서는 private 이름과 명시적 절대 경로 remap을 별도 테스트 도메인에서 확인했다. 이 세션에서는 Docker 소켓 접근이 거부되었고 검증된 ERP42 YAML이 없어 실제 컨테이너의 독립 실행은 미검증이다. 기존 map·ego·localization 프로세스는 유지했다.
