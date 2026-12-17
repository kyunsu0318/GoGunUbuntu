# INT92S

**PARTIAL.** 일반 우측 차선 변경은 INT92R 결과를 재사용했다. 주차 차량 옆 최종 경로의 측면 이동과 복귀를 확인했다. 충돌 회피를 검증할 정상 경로의 충돌 조건은 충족하지 않았다. 두 신규 시나리오는 Docker 소켓 접근 거부로 미실행이다.

## 일반 차선 변경

최종 우측 변위 **3.50 m**, 인접 차선 발자국 완전 진입 X **43.197 m**, 경계 침범 **0개**였다. 우측 모듈 마커는 **Normal : SafeToLaneChange**였고, RTC에는 안전한 실행 상태와 승인 요청 해제가 기록됐다. 후보 토픽 99개 모두 경로점이 비었다. 업스트림 LaneChangeInterface의 실행 분기는 후보 저장을 초기화하고 최종 경로를 출력하며, 승인 대기 분기는 후보를 별도로 기록한다. 관측 결과는 실행 상태의 출력 방식과 일치한다. [INT92R 차선 변경 증거](../int92r.woIi7bNw/run.TYerv1bU/normal_lane_change/result.json), [차선 변경 실행과 승인 대기 구현](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_lane_change_module/src/interface.cpp#L123-L194)

## 주차 회피 판정

원래 식은 최종 경로 존재, 정상 경로 장애물 교차 표본 수가 0 초과, 유효 발자국 존재, 최종 변위 **0.09 m** 이상, 충돌과 경계 침범 각각 0, 장애물 이후 **8 m** 이상 진행, 출발 차선 발자국 복귀, 종점 편차 **0.2 m** 이하를 요구했다. 저장된 결과에서 실패한 항은 **정상 경로 교차 표본 수가 0개**인 조건뿐이다. 정상 최소 간격 **0.172 m**에 대해 최종 최소 간격은 **0.773 m**였고, 변위 **0.618 m**, 충돌과 경계 침범 **0개**, 복귀 오차 **0 m**였다. 정적 회피의 우측 이동과 좌측 복귀 planning factor도 남아 있다. 여유 확보와 복귀 기능이 관측됐으며, 충돌 기준 경로를 요구하는 검증에는 장면이 부적합했다. [원래 판정식](../int92r.woIi7bNw/behavior.py#L316), [저장 기록의 조건별 재판정](analysis.json)

재시험의 CAR 중심은 같은 갓길 안인 **X=55.00 m, Y=1.80 m**다. 기존 정상 경로 발자국과 대조한 교차 표본은 **44개**였다. 실행기는 새로 받은 정상 경로에서 교차 조건을 다시 확인하고 원래 안전·최종 판정 기준을 적용한다.

## AvoidanceByLaneChange

INT92R에서 수신한 83개 후보는 모두 비어 있었다. 해당 모듈의 거리 및 제외 조건 로그는 미기록이며, Insufficient data 마커의 발행 모듈은 일반 우측 차선 변경이었다. 보관 슬롯 설정상 AvoidanceByLaneChange는 정적 회피와 일반 차선 변경보다 앞에 있다. 라이브 파라미터에서 해당 모듈의 후보·승인 동시 실행 플래그는 모두 false다. 우선순위는 실행을 요청한 모듈 사이의 순서이며, 요청 자체는 주행 차로의 대상, 횡 위치·회피 필요성, 변경 가능 인접 차로와 충분한 거리 및 안전성에 의존한다. 설치 종방향 여유 파라미터 **80 m**는 릴리스에 따라 적용 여부가 달라 기존 무후보의 직접 원인으로 확정할 수 없다. [보관 슬롯 설정](../int92b.fEtaX3gF/scene_module_manager.txt), [후보 우선순위와 동시 실행](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_planner/src/planner_manager.cpp#L629-L669), [ABL 활성 조건](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_avoidance_by_lane_change_module/src/scene.cpp#L84-L120), [80 m 파라미터의 릴리스별 설명](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_avoidance_by_lane_change_module/)

별도 합성 장면에서는 정지 CAR 두 대를 기본 **90 m·110 m 전방**에 둔다. 출발 차로는 계속 선호 차로이고 인접 점선 차로는 경로에서 이용할 수 있다. 기본 첫 차량의 가까운 외곽은 설치 여유 **80 m**보다 앞에 있으며, 두 차량은 정지 ego의 검증된 정적 회피 범위 **50 m** 밖이다. 라이브 거리 또는 객체 수가 추가로 필요하면 합성 도로 안에서 배치를 계산한다. 해당 모듈의 후보와 실행 상태를 캡처하고 각 장애물과의 충돌, 경계 침범, 인접 차로 진입을 검사한다.

실행기는 합성 지도·라우팅 PASS와 일반 차선 변경 PASS를 재사용하고, 주차 충돌 대비 및 ABL 시나리오만 domain 97 localhost에서 실행한다. 실제 K-City 회피, PCD 정합과 ERP42 제원은 미검증이다. [실행 전 상태](preflight.json)

```bash
bash ~/kcity-team-integration/integration_adapter/int92s.mcYZyf17/run.sh
```

`CONTROL_BLOCKED`  
`DRIVING_PERMITTED=false`
