# INT92Q

**PARTIAL.** INT92P의 저장된 최종 경로에서 일반 정차 차량 앞 정지 지점을 확인했다. 시험 지도의 실제 경계 안에서는 기존 분류 기준을 충족하는 주차 차량 위치를 확보하지 못했다. 현재 세션의 Docker 소켓 접근이 거부돼 신규 ROS 시험은 미실행이다.

## 분류와 RTC

INT92P의 장애물은 `CAR` 확률 1.0이며 모듈이 정지 약 8.9 s, 횡방향 오프셋 **0.586 m**, 주차 판단 비율 **0.45**를 기록했다. 설치 설정의 주차 조건은 횡 오프셋 **1.0 m 이상**과 비율 **0.8 초과**다. 디버그 마커는 `AMBIGUOUS_STOPPED_VEHICLE(WAIT AND SEE)`, `SHOULD AVOID?`, 운영자 지원 요청을 기록했다. 활성 정책은 `manual`이다. 계획 모듈의 209개 판정에서 `SAFE:true`, `COMFORTABLE:true`, `VALID:true`와 함께 `READY:false`, `NEED APPROVAL:true`였고, 객체의 `allow_avoidance=false` 및 오른쪽 RTC 후보의 `requested=true`, `safe=false`가 관측됐다. 이 기록은 정적 회피 후보의 충돌 검사 통과와 별개로 운영자 승인 여부가 최종 채택을 막았음을 설명한다. [INT92P RTC 기록](../int92p.VNiLwyw7/run.PG7SzX1r/rtc_report.json), [Autoware 승인 조건](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/include/autoware/behavior_path_static_obstacle_avoidance_module/helper.hpp#L337-L373)

## 일반 정차 차량

저장된 최종 CDR을 디코딩한 결과, ego 기준 **26.426 m** 전방의 **(−8.548, 154.760) m**에 **0.000 m/s** 경로점이 있었다. 정지 planning factor의 위치와 일치하며, factor 종방향 거리는 **26.421 m**다. 정상 경로의 같은 위치와 최종 경로의 직전 저장점 속도는 **8.333 m/s**다. 이 속도는 행동 플래너 경로 필드에서 읽은 값이다. 최초 정지점까지 **141개** 발자국의 장애물 최소 간격은 **7.615 m**였고 출발 차선 경계 침범은 0개였다. 전체 최종 경로에는 정지점 이후의 형상도 담겨 있어 그 형상을 시간·속도 조건 없이 채점하면 장애물 교차 표본 47개가 나온다. 이번 검증은 계획상 정지점까지의 구간을 채점했다. [INT92P 형상 기록](../int92p.VNiLwyw7/run.PG7SzX1r/geometry_report.json), [PlanningFactor 메시지](https://github.com/autowarefoundation/autoware_internal_msgs/blob/main/autoware_internal_planning_msgs/msg/PlanningFactor.msg#L1-L19)

## 주차 차량

같은 **4.0×1.8 m CAR**의 박스에 기존 **0.1 m** 외곽 여유를 적용했다. 검증된 차선의 바깥 경계는 MGeo `B2256W000136` 실선이며, 차선 외측에 확인된 주차 공간이나 연결 갓길이 없다. 기존 유효 탐지 범위의 **66개** 단면을 검사한 결과, 실선 안쪽 최대 중심 오프셋은 **0.765 m**, 주차 분류상 필요한 오프셋은 최소 **1.057 m**, 최대 주차 분류 비율은 **0.560**이었다. 같은 단면에서 가능한 오프셋과 분류 기준 사이의 최소 간극은 **0.327 m**였다. 실행기는 설치된 파라미터로 이 검사를 다시 수행하며, 경계 안에 유효한 주차 위치가 있을 때만 주차 객체를 발행한다. 현재 검증 지도에서는 주차 차량의 최종 회피·충돌·경계·복귀 시험이 차단됐다. INT92P의 2.066 m 이동 후보는 최소 간격 0.724 m, 충돌과 경계 침범 표본 각각 0이었으나, 후보 CDR 마지막까지 약 2.0 m 옆에 있어 복귀는 통과하지 못했다. [Autoware 주차 비율 산식](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/src/utils.cpp#L402-L456), [주차 분류 기준](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/src/utils.cpp#L610-L635)

## AvoidanceByLaneChange

INT92P의 모듈 후보 수신 86개 전부에 유효 경로가 없었다. 해당 모듈의 준비 거리 로그와 대상 탈락 근거는 미기록이며, `Insufficient data for lane change decision`은 별도 `lane_change_right` 모듈이 발행한 마커다. 기존 공유 점선과 양방향 라우팅은 확인된 상태다. 실행기는 두 모듈 로그를 구분해 대상 부족·준비 거리·경로 거절을 수집한다. 현재 기록만으로 AvoidanceByLaneChange의 개별 제외 조건을 확정할 수 없다. [차선 변경 회피의 별도 활성 조건](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_avoidance_by_lane_change_module/src/scene.cpp#L84-L120)

PCD 등록과 실제 ERP42 제원은 미검증이다. [추출 결과](analysis.json), [Docker 접근 결과](preflight.json)

```bash
bash ~/kcity-team-integration/integration_adapter/int92q.Q6wO8Li6/run.sh
```

`CONTROL_BLOCKED`  
`DRIVING_PERMITTED=false`
