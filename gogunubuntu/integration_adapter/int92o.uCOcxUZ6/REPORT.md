# INT92O 원인 분석

**확정된 직접 원인은 정적 회피 모듈의 종방향 거리 필터다.** 장애물 단계에서 정적 회피 디버그 메시지 101개가 수신됐고, 보관된 마지막 5개 모두 같은 객체에 `FURTHER_THAN_THRESHOLD`를 기록했다. 차량은 전방에 있었으므로 이 기록은 앞쪽 유효 탐지거리 초과와 일치한다. 업스트림 구현은 클래스·이동 여부를 검사한 뒤 객체 외곽의 가장 가까운 점을 기준 경로에 투영해 종방향 범위를 검사한다. 유효 범위 밖에서 탈락하므로 후속 회피 필요성 및 후보 생성에 사용되지 않았다. [실행 디버그](../int92n.u4DG1kK5/run.pypaDQ2Q/avoidance_debug.json), [Autoware 공통 객체 필터](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/src/utils.cpp#L912)

## 증거와 범위

| 확인 항목 | 관측·판정 |
|---|---|
| 거리와 속도 | INT92B의 합성 배치 기준 **25 m**를 INT92N에서 **60 m**로 변경했다. 실제 배치 로그는 **61.995 m** 전방이다. OSM 기준 중심점은 ego에서 **62.98 m**, 원시 객체 박스의 가까운 꼭짓점은 약 **60.94 m** 전방이다. 시험은 ego pose를 고정하고 odometry longitudinal twist를 기본값 **0 m/s**로 발행했다. **4 m/s**는 별도 속도 제한 메시지 값이다. |
| 설치 설정 근거 | INT92N은 INT92B의 설정 로딩 코드를 재사용해 컨테이너의 계획 설정 패키지에서 파라미터 파일을 읽었다. 보관된 INT92B 설치 설정은 동적 거리 모드(`static=false`), 전방 **50~150 m**, 후방 **10 m**였다. 이 사본과 업스트림 수식에서 미이동·정지 ego의 탐지 상한은 약 **50 m**로 재구성된다. INT92N의 실시간 유효 거리, 모듈 내부의 객체 종방향 투영값 및 전체 설치 파라미터는 저장되지 않았다. 현재 세션 Docker 소켓 접근도 거부되어 설치 파일의 동일 버전을 재확인하지 못했다. 50 m는 재구성값이다. |
| 분류·정지 | 시험 입력은 `CAR` 라벨, 존재 확률 1.0, 고정 UUID, 4.0×1.8×1.5 m 박스와 정지 예측을 사용했다. 클래스별 `probability`는 생략되어 기본값 0이다. 업스트림 최대 확률 선택 함수라면 실제 유효 클래스는 `UNKNOWN`이다. INT92B 설정은 CAR와 UNKNOWN을 모두 허용하며, 이번 탈락 마커에 클래스나 이동 거부가 기록되지 않았다. 실제 클래스 값은 미캡처다. 마지막 5개 디버그에서 움직임 0.00 s, 정지 9.40~9.80 s가 확인된다. 3 s는 보관 설정의 모호한 차량 판단 조건이며, 거리 필터 뒤에 평가된다. |
| 위치와 회피 필요성 | 객체 중심은 `map`의 **(−34.071, 180.327, 29.217) m**, OSM 중심선에서 **좌측 약 0.599 m**다. 객체 박스는 출발 차선 다각형 안에 있다. 탈락 마커의 `lateral:0.00`, `necessity:false`, `stop_factor:inf`는 이 객체가 후속 회피 평가에 도달하지 않은 기록이다. 기하 검사에서는 정상·장애물 경로 모두 표본 발자국 **47개**가 박스와 교차했다. 실제 충돌 횟수가 아닌 정적 참조 경로의 겹침 표본 수다. |
| 가용 공간 | 장애물 단면에서 출발 차선 **3.48 m**, 인접 차선 **3.47 m**, 두 차선 합계 **6.95 m**다. 저장된 여유를 적용한 단면 추정에서 우측 이동 필요량은 **2.05 m**, 출발 차선 안 가용량은 **0.50 m**, 인접 차선 포함 가용량은 **3.96 m**였다. 단면상 공간은 있으나, 이 실행에서 실제 플래너의 가용 폭이나 안전성 통과를 검증하지 못했다. |
| 인접 차선·활성화 | Autoware RouteHandler는 공유 점선 way `5111389`·`5111979`, 우측 변경·복귀, 실선·역방향 차단을 확인했다. 행동 플래너가 받은 기본 경로는 출발 차선 두 구간만 사용한다. 두 회피 플러그인은 로드됐다. 정적 회피는 거리 단계에서 탈락했고, 차선 변경 회피는 자체 대상·회피 필요성·변경 완료 거리·안전 조건을 사용하므로 그 모듈의 직접 제외 사유를 같은 마커에서 확정할 수 없다. 차선 변경 회피 전용 RTC 토픽은 발견되지 않았고, 저장된 기록에는 해당 플러그인의 대상 필터 디버그가 없다. |
| 최종 경로·RTC | 새 최종 경로 21개가 수신됐다. 정상/장애물 CDR은 헤더 타임스탬프 뒤가 바이트 단위로 같다. 측면 변위 **0 m**, 유효 후보 **0개**다. `candidate_counts=99`씩은 빈 메시지를 포함한 수신량이다. `is_auto_mode=true`, `statuses=[]`, 두 회피 모듈의 `enable_rtc=false`, 승인 요청 0건이다. 자동 모드 표시와 빈 상태 배열은 승인 대기나 거절의 근거가 아니다. |

[시험 코드 비교](../int92n.u4DG1kK5/behavior.py), [INT92B 설치 설정 사본](../int92b.fEtaX3gF/static_avoidance_params.txt), [동적 탐지거리 구현](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/include/autoware/behavior_path_static_obstacle_avoidance_module/helper.hpp#L217-L239), [Autoware 분류 선택](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_planner_common/src/utils/utils.cpp#L1149-L1159), [차선 변경 회피 활성 조건](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_avoidance_by_lane_change_module/src/scene.cpp#L84-L120), [라우팅 결과](../int92n.u4DG1kK5/run.pypaDQ2Q/route_report.json), [RTC 기록](../int92n.u4DG1kK5/run.pypaDQ2Q/rtc_report.json)

## 최소 수정 방향

1. 이후 오프라인 시험용 입력에서만 장애물 거리를 고정 60 m 대신 **확인한 유효 탐지거리 안쪽이면서 기존 준비·변경 거리 조건을 충족하는 위치**로 지정한다. 정지 ego에서 유효 거리가 50 m로 확인될 경우 장애물 중심 약 **40 m 전방**을 첫 진단 위치로 사용할 수 있다. 의도한 합성 분류는 `CAR.probability=1.0`으로 명시한다. 지도·검출 설정·안전 여유·RTC 조건은 변경하지 않는다.
2. 결과 판정기는 실행에서 읽은 **`avoidance.avoidance.lateral.th_avoid_execution=0.09`**를 정확한 키로 사용한다. 기존 코드는 이름에 `static_obstacle_avoidance`가 포함된 키만 찾기 때문에 `shift_threshold_m=null`이 된다. 이는 별도의 결과 판정 결함이며 이번 거리 필터를 일으키지 않았다. 후보 수는 원시 수신량과 점 2개 이상인 유효 경로 수를 따로 기록한다.
3. 차선 변경 회피의 미확정 사유는 모듈별 대상 수, 실제 분류, ego 속도, 유효 탐지거리, 객체 외곽의 종방향 투영값, 통과에 필요한 최소 변경 거리와 최종 거절 사유를 한 프레임에 보관해 진단한다. 이번 단계에서는 시험이나 기존 PASS 항목을 재실행하지 않았다.

[정렬한 마커·기하 재계산·CDR 비교](evidence.json)

`CONTROL_BLOCKED`  
`DRIVING_PERMITTED=false`
