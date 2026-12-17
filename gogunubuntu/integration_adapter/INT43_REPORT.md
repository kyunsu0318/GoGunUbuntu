# INT-43 · ERP42 차량 파라미터 추적 및 검증

**CONTROL_BLOCKED · DRIVING_PERMITTED=false**

로컬 **MORAI H2 `v.R1.260527.H2`의 ERP42 prefab**을 읽기 전용으로 검사해 [별도 차량 YAML](erp42_h2_vehicle_info.param.yaml)을 작성했다. Mission Planner가 사용하는 차량 키 10개를 기존 INT-39 검사기와 ROS 2 Humble 파라미터 파서로 검증했다. 이 YAML의 범위는 **해당 prefab의 정적 시뮬레이션 제원**이다. 과거 CITY30 실행의 유효 `vehicle_model`과 YAML 경로, 현재 장면의 런타임 오버라이드는 미확정이다.

## 팀 소스와 백업의 근거

| 자료 | 확인 결과 |
|---|---|
| `latest/hyojun` `f5adf68` 및 `latest/hyojun-int7` `0d43e06` | CITY30 system/control·planning launch의 `vehicle_model` 기본값은 `sample_vehicle`다. planning launch는 해당 인자를 `autoware_global_parameter_loader`로 전달한다. 복구 코드와 팀 README에는 launch 원래 위치가 있으나 유효 모델 인자를 기록한 실행 스냅샷이 번들에 없다. [hyojun 계획 launch](../latest/hyojun/ERP42_CITY30/04_map_planning/erp42_planning_group.launch.xml#L5), [int7 인자 전달](../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION/05_launch/erp42_planning_group.launch.xml#L54), [복구 체크포인트](../latest/hyojun-int7/ERP42_CITY30/12_recovery/city30_restart.py#L9) |
| 양쪽의 `13_development/vehicle.yaml` | 두 복제본의 내용이 같으며 속도·조향 토픽을 감시하는 `units` 진단 설정이다. README가 기록한 위치는 `morai_ws/config/diagnostics_morai/vehicle.yaml`이다. [팀 README](../latest/hyojun-int7/ERP42_CITY30/README.md#L387), [진단 YAML](../latest/hyojun-int7/ERP42_CITY30/13_development/vehicle.yaml#L1) |
| 노트북의 2026-11-10 로컬 Autoware 백업 | Universe `mission_planner`의 실제 argv에서 `/opt/autoware/autoware_sample_vehicle_description/share/autoware_sample_vehicle_description/config/vehicle_info.param.yaml`을 확인했다. 별도의 로컬 계획 실행 이력이다. [프로세스 백업](/home/a/morai_project_backup/20261110/runtime/docker_processes.txt:15), [백업 launch](/home/a/morai_project_backup/20261110/docker_tmp/kcity_full/mission_planner_with_vehicle.launch.xml:14) |
| 노트북의 2026-12-14 로컬 백업 | 로컬 시험의 샘플 파일 경로로 `/opt/autoware/sample_vehicle_description/share/sample_vehicle_description/config/vehicle_info.param.yaml`도 확인했다. 두 패키지 경로는 보관된 기록에서 SHA-256 `7f3d7661c23a976819d5dd52cb9a71e2e65b1dfb7140f4c37bae6e1686bf616d`가 같았다. [로컬 시험 파라미터 경로](/home/a/kcity_resume_backup_20261214_184429/kcity-step47-191.VOSJQtsG/trial-ogpb5wmk/report.json:66), [로컬 조회본](/home/a/kcity_resume_backup_20261214_184429/kcity-step41.0MdVzZwF/preflight-waOJQcWL.log:89) |

CITY30 당시의 값을 확정하려면 팀의 `~/city30_checkpoints/20261214_060243_579490/evidence/processes.json`, `RESTART_COMMANDS.txt` 또는 `restart_plan_v1.json`과 그 argv가 참조한 차량 YAML 원본 또는 파라미터 덤프가 필요하다. 이 파일은 조회한 팀 자료와 로컬 경로에서 발견되지 않았다. 위 샘플 이력은 ERP42 제원에 사용하지 않았다.

## H2 prefab 제원과 근거

MORAI의 [ERP42 Size 매뉴얼](https://morai-sim-for-wego-help.scrollhelp.site/user-manual/erp42-size)은 축거 **0.78 m**, 전후 윤거 **0.98 m**를 제시한다. 아래 YAML은 매뉴얼의 반올림 수치와 혼합하지 않고, 로컬 H2 번들 내부의 축 배치와 형상을 일관되게 사용했다. 해당 빌드의 로그에는 `erp42.vehicle` 번들 이름이 나온다. 같은 로그에서 여러 에셋을 로드하므로 이 메시지만으로 현재 Ego 인스턴스의 런타임 오버라이드를 판정할 수는 없다. [H2 에셋 로드 로그](../crash_logs/Player_20261216_003528.log#L1786), [번들 원본](/home/a/Downloads/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/Bundle/v.R1.260527.H2/erp42.vehicle)

| Universe 차량 키 | 값 | 근거 |
|---|---:|---|
| `wheel_base` | 0.782000 m | Vehicle Physics Pro가 참조하는 앞·뒤 wheel collider 중심의 로컬 Z 차이 `+0.386 − (−0.396)`. |
| `wheel_tread` | 0.972000 m | 전후축 모두 wheel collider 중심의 로컬 X 차이 `+0.486 − (−0.486)`. |
| `wheel_radius` | 0.200000 m | 네 물리 바퀴 컴포넌트의 동일한 `radius` 필드. |
| `wheel_width` | 0.165567 m | 네 시각 바퀴 메시의 X 방향 AABB 폭 중 최댓값. 정적 시뮬레이터 형상 기준이다. |
| `front_overhang` | 0.447079 m | `BoxCollTrigger`의 +Z 끝에서 앞차축 Z를 뺀 값. |
| `rear_overhang` | 0.408935 m | 뒤차축 Z에서 `BoxCollTrigger`의 −Z 끝을 뺀 값. |
| `left_overhang` | 0.082959 m | 왼쪽 바퀴 중심 X에서 `BoxCollTrigger`의 −X 끝을 뺀 값. |
| `right_overhang` | 0.083286 m | `BoxCollTrigger`의 +X 끝에서 오른쪽 바퀴 중심 X를 뺀 값. |
| `vehicle_height` | 0.623291 m | `BoxCollTrigger`의 Y 방향 높이. |
| `max_steer_angle` | 0.610865238 rad | 물리 설정 `maxSteerAngle=35°`를 rad로 변환. [Vehicle Physics Pro 각도 단위](https://vehiclephysics.com/blocks/steering/) |

UnityFS의 직렬화 TypeTree에서 prefab 루트, 축의 collider 참조, 단위 스케일·회전 없는 물리 중심 변환, 바퀴 메시 AABB와 `BoxCollTrigger` 경계를 확인했다. 전장·전폭은 각각 **1.638014 m**, **1.138245 m**이고 오버행 산식과 일치한다. 치수는 prefab의 명목 경계 기준이므로 조향 중 타이어의 swept envelope, 장착물 추가, 런타임 피벗 또는 실제 타이어 실측값은 별도 자료가 필요하다. [오브젝트 ID·원시 치수·에셋 SHA-256](int43_erp42_evidence.json)

## Mission Planner Universe 0.53.0와 오프라인 검증

INT-40에서 사용자가 확인한 설치 버전은 **0.53.0**이다. 해당 upstream 태그의 Mission Planner 생성자는 차량 형상을 `VehicleInfoUtils`에서 읽어 기본 Lanelet2 planner에 전달한다. 위 표의 10개 키는 이 유틸리티가 선언하는 차량 파라미터다. 설치 환경에서 이 유틸리티 패키지 버전과 헤더를 확인할 수 있다. [Universe 0.53.0 소스](https://raw.githubusercontent.com/autowarefoundation/autoware_universe/0.53.0/planning/autoware_mission_planner_universe/src/mission_planner/mission_planner.cpp#L77), [VehicleInfoUtils 파라미터 정의](https://raw.githubusercontent.com/autowarefoundation/autoware_core/1.10.0/common/autoware_vehicle_info_utils/include/autoware/vehicle_info_utils/vehicle_info_utils.hpp#L32)

기존 INT-39 검사기로 유효 키와 차체 치수를 확인했고 ROS 2 Humble 파라미터 파서에서 10개 모두 `double`로 읽혔다. YAML 값은 증거 JSON과 반올림 오차 내에서 일치한다. Mission Planner와 Route Selector는 실행하지 않았다.

```bash
cd /home/a/kcity-team-integration
/usr/bin/python3 -B integration_adapter/int39/verify.py vehicle \
  "$PWD/integration_adapter/erp42_h2_vehicle_info.param.yaml"
```

## 일반 터미널에서 설치 경로 조회

현재 셸은 Docker 소켓 접근이 거부됐다. 아래 명령은 기존 컨테이너 안에서 패키지 정보, 설정 파일과 현재 살아 있는 프로세스의 실행 인자만 읽는다. 현재 실행 기록을 찾더라도 과거 팀 실행과 구분해 기록한다.

```bash
docker exec -it autoware-morai bash --noprofile --norc
```

```bash
source /opt/ros/humble/setup.bash
source /opt/autoware/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 ENABLE_AGNOCAST=0
unset CYCLONEDDS_URI

for pkg in autoware_mission_planner_universe autoware_vehicle_info_utils \
           autoware_global_parameter_loader sample_vehicle_description \
           autoware_sample_vehicle_description; do
  share=$(ros2 pkg prefix --share "$pkg" 2>/dev/null) || continue
  printf '%s\n' "$share"
  grep -n '<version>' "$share/package.xml"
  find "$share" -type f \( -iname '*vehicle_info*.yaml' -o -iname '*global*params*.py' \) -print
done

find /opt/autoware -iname '*porter*' -prune -o -type f \
  \( -iname '*vehicle_info*.yaml' -o -iname '*erp42*.yaml' -o -iname '*wego*.yaml' \) -print
ros2 pkg list | grep -Ei 'erp42|wego|vehicle_description' | grep -Eiv 'porter'
ps -eo pid,args | awk '$0 !~ /awk/ && ($0 ~ /vehicle_model:=/ || $0 ~ /\/mission_planner( |$)/)'
```

확인한 실제 파일의 경로를 입력해 해시와 규격 키만 표시할 수 있다. `--params-file`가 임시 YAML을 가리키면 파일이 아직 있을 때 같은 방식으로 확인한다.

```bash
read -r -p '확인한 차량 YAML 경로: ' VEHICLE_INFO
sha256sum -- "$VEHICLE_INFO"
grep -nE '^[[:space:]]*(wheel_radius|wheel_width|wheel_base|wheel_tread|front_overhang|rear_overhang|left_overhang|right_overhang|vehicle_height|max_steer_angle):' \
  -- "$VEHICLE_INFO"
```

기존 INT-39의 읽기 전용 설치·입력 검사만 다시 필요할 경우 호스트에서 `bash integration_adapter/int39/run.sh check`를 실행한다. 이번 단계에서는 기존 프로젝트, 프로세스와 MORAI 설정을 그대로 두었으며, YAML은 작업 공간에만 작성했다.
