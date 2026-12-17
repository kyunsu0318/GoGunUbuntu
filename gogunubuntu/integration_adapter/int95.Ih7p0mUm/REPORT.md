# INT95

**PARTIAL · CONTROL_BLOCKED · DRIVING_PERMITTED=false**

- H3 ERP42 번들의 SHA-256이 분석된 INT43 H2 번들과 완전히 일치한다. 차체 전장 1.638014 m, 전폭 1.138245 m, 높이 0.623291 m, 축거 0.782 m. Prefab 루트 기준 후축은 전방 축으로 −0.396 m다. INT93 소스에서 map → base_link는 Native Ego 자세를 오프셋 없이 복사한다. 실제 Native Ego 피벗과 H3 prefab 루트 또는 후축의 물리적 관계는 런타임에서 미확정이다.
- 현재 저장된 H3 프로필에서 Native LiDAR ID 4, /lidar/points, Lidar3D-4, 장착 위치 (0.425, 0.021, 0.600) m, 회전 0°를 확인했다. INT94 로그에는 base_link 조회의 약 0.10 s 미래 외삽과 map → LiDAR TF 경로 단절이 각각 관측됐다. INT95는 원본 시각으로 대기·재조회하고, 연결된 동일 시각 TF를 얻지 못한 프레임을 만료로 기록한다. --preview-cloud는 기존 정적 TF와 저장 장착값이 수치상 일치하고 두 조회가 성공한 경우에만 /int95/lidar/time_ready에 원본을 전달한다. 해당 토픽은 진단용이다.
- 기존 PCD의 남쪽 경계와 현재 Ego 사이 Y 간격은 124.60 m다. Ego Z는 PCD 최고 높이보다 15.95 m 높다. 이는 좌표계 불일치 비교량이며 수직 보정값으로 사용할 수 없다. 최신 INT94에서 raw LiDAR는 있지만 지면 제거 연결·검출·추적·예측 데이터는 미관측이고 플래너 PredictedObjects 발행자는 0이다. /planning/trajectory의 유효 샘플도 없다. 지도 파일·경로·객체를 합성하거나 보정하지 않았다.
- 인지 연결 계약은 [perception_contract.json](perception_contract.json)에 기록했다. 실행기는 기존 그래프의 설치된 launch 파일, 개별 단계와 최종 /planning/trajectory를 조회한다. 현 상태에서 검증된 팀 그래프와 등록된 PCD가 확보되기 전에는 인지 모듈을 새로 활성화하지 않는다.
- 팀 컨버터와 Guard 함수의 격리 계산 검증에서 정지 변환, 기본 저속 상한, 입력 미수신·만료, MRM·독립 안전 체인 누락 차단을 확인했다. 팀 parked producer가 가져오는 build_morai_command는 보관본 morai_command_converter_copy2.py에 있다. 실제 컨트롤러, Guard와 릴레이 노드를 실행하지 않았다. 출발 전에 설치 컨버터와 단일 발행자 안전 체인의 실동작을 다시 대조해야 한다.
- 신호등 1/11 범위를 재사용했다. 정책 시험에서 만료한 초록 신호를 거부했다. 특수 그룹 5111225는 만료 또는 미승인 경로에서 RED, 다른 그룹 미수신은 UNKNOWN을 반환했다. UNKNOWN에 대한 플래너 실제 정지 trajectory는 별도 현장 검증이 필요하다.

일반 Ubuntu 터미널에서 run.sh를 실행한다. 기존 ROS2 노드와 Docker 및 MORAI를 유지한다. INT95에서 Docker 접근이 거부되어 실시간 확인은 미완료다.
