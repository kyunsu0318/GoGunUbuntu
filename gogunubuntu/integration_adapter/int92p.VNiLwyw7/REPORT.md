# INT92P

**PARTIAL.** 이 세션에서 Docker 소켓 접근이 거부돼 Autoware 회피 시험은 실행하지 못했다. 기존 INT92N 지도·라우팅 PASS와 OSM, 프로젝터 설정의 해시를 재사용한다. 실행기는 지도 입력에 필요한 노드와 행동 플래너만 domain 97의 localhost에서 시작한다.

정적 검사에서는 INT92B 탐지 설정 사본과 공개 차선 변경 예제값을 사용했다. 정지 ego 탐지거리 **50.00 m**, 차선 변경 준비 거리 추정 **3.86 m**, 준비·변경·완료 여유 합계 추정 **22.81 m**에서, 공유 점선 way **5111389** 구간의 **40.00 m** 전방 배치가 적합했다. 객체 외곽은 ego 전방 **37.84~42.13 m**였다. 실제 배치는 실행 시 컨테이너에서 읽은 라이브 파라미터로 다시 계산한다. 라이브 모듈의 차선 변경 조건 로그와 탐지 영역 마커가 발행되면 함께 보관한다. 마커 범위와 내부 필터의 유효 거리는 각각 기록한다. [정적 배치 검사](placement_smoke.json), [탐지거리 계산](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/include/autoware/behavior_path_static_obstacle_avoidance_module/helper.hpp#L217), [차선 변경 준비 거리](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_lane_change_module/#prepare-phase)

합성 장애물은 `CAR.probability=1.0`으로 발행한다. 판정기는 `avoidance.avoidance.lateral.th_avoid_execution`을 정확한 키로 읽고 경로점이 2개 미만인 후보를 유효 수에서 제외한다. 후보·최종 경로의 측면 변위, 충돌, 경계 침범, 복귀와 RTC는 실행 결과에 기록한다. PCD 등록과 실제 ERP42 제원은 미검증이다.

일반 터미널 실행 명령

```bash
bash ~/kcity-team-integration/integration_adapter/int92p.VNiLwyw7/run.sh
```

`CONTROL_BLOCKED`  
`DRIVING_PERMITTED=false`
