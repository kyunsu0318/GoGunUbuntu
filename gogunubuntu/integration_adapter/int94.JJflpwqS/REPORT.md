# INT94

**PARTIAL · CONTROL_BLOCKED · DRIVING_PERMITTED=false**

## 차량 및 LiDAR 기준

| 확인한 근거 | 값 및 적용 범위 |
|---|---|
| INT43의 H2 v.R1.260527.H2 ERP42 prefab | 전장 1.638014 m, 전폭 1.138245 m, 높이 0.623291 m. 축거 0.782000 m, 윤거 0.972000 m, 최대 조향각 0.610865 rad. BoxCollTrigger 및 휠 collider의 정적 시뮬레이터 값이다. |
| H2 prefab 루트와 차축 | Unity 로컬 +Z가 전방이다. 루트 기준 전축 +0.386 m, 후축 −0.396 m. 차체 끝은 +0.833079 m, −0.804935 m. Autoware의 후축 기준 형상 YAML과 MORAI가 송신하는 활성 base_link 피벗이 일치하는지는 별도 확인이 필요하다. |
| hyojun 01_map 및 05_launch | INT76 K-City 벡터 지도와 동일한 원본을 INT93에서 사용했다. 팀 플래닝 launch 기본 모델은 sample_vehicle이다. 활성 노드가 쓰는 모델과 파라미터는 summary.json에서 읽기 전용으로 비교한다. |
| hyojun 02_sensor_config/SensorInfo_WeGo_ERP42.json | Ego ID 0, LiDAR ID 4. 저장 장착 위치 (0.425, 0.021, 0.600) m, RPY (0, 0, 0)°. Native ROS2 /lidar/points, Lidar3D-4. 저장된 장착 위치의 부모 피벗은 JSON만으로 확정되지 않는다. |
| hyojun 04_communication/NetworkInfo_WeGo_ERP42.json | Native TF 계약은 /map → /base_link다. 프레임 이름으로 피벗 간 수치 변환을 확정할 수 없다. Probe는 실제 클라우드 시각의 base_link ← LiDAR, map ← LiDAR TF를 읽고 기록한다. TF·차량 파라미터는 쓰지 않는다. |

정적 에셋의 참조는 [에셋 증거](../int43_erp42_evidence.json), 파라미터 산식은 [INT43 보고서](../INT43_REPORT.md)에 있다. 기존 INT93 Ego의 지도 비교는 lanelet 5043853, 중심선까지 XY 0.02652 m, Z 잔차 −0.00108 m, 방향차 1.6377°였다. 이 측정은 단일 정차 자세에 해당한다.

## 남은 라이브 확인

- 기존 RANSAC은 사용자 확인 8.56–9.65 Hz를 재사용한다. Probe는 동일 원본 시각과 활성 ROS 토픽 연결을 확인해 raw/filter 점 수, 제거율, 프레임, Z 분포, TF를 기록한다. 같은 장면의 지면·장애물 정답이 있어야 분류 정확도와 오검출을 판정할 수 있다.
- 이전 planner probe의 객체 입력은 /perception/object_recognition/objects의 autoware_perception_msgs/msg/PredictedObjects이며 발행자가 없었다. 군집, DetectedObjects, TrackedObjects는 원래 타입을 유지한다. 이미 유효한 대상 토픽 발행자가 있으면 재사용한다. 그렇지 않으면 실제 트래커와 map_based_prediction 출처, 단일 발행, 플래너 타입과 QoS, 유효 객체·궤적, 지도 프레임과 시각이 확인된 데이터만 세션 동안 그대로 전달한다.
- INT93 run.UP0YSK56에는 지도 1건, 진단 1건, 동적 프레임 9건이 있고, 마지막 프레임 이후 별도 planner probe가 성공했다. 현재 컨테이너 stdout과 observer 로그는 Docker 접근 차단으로 읽지 못했다. INT94는 같은 DDS에서 별도 프레임 기록을 수집하며 observer PID·stdout 링크·wait channel·진단 파일 갱신 시각을 함께 남긴다.
- --rviz는 기존 RViz2 그래프에 /int94/live_markers를 추가한다. RViz2의 MarkerArray 표시에서 이 토픽을 선택한다. 실제 TF가 있는 객체만 지도 오버레이에 표시하고 Ego 위치는 화살표로 표시한다.
- 첫 주행 시험 전 미충족 항목은 활성 ERP42 피벗·제원·LiDAR TF 확인, 실제 장애물의 검출·추적·예측 및 정지 경로 확인, 신호등 11개 중 1개만 수신된 경로의 신호 범위 및 정지·재출발 검증, PCD 정합, 저속 시험 구간·승인과 팀 안전 체인 정지·고장 검증이다.

## 기존 제어기 재사용 기준

hyojun의 승인된 CITY30 체크포인트에서 Autoware 제어 출력, morai_vehicle_interface_v5_city30_parked_producer.py의 격리 검증 출력, 안전 Supervisor와 독립 Guard, 단일 최종 릴레이의 노드·토픽 소유권을 먼저 대조한다. Parked producer는 /morai/city30/validated_final_cmd를 쓰고, 팀의 final 계열 또는 독립 Guard의 일부 경로는 직접 /ctrl_cmd를 발행할 수 있다. INT94 통합 스크립트는 이 제어 노드를 실행하지 않는다. 별도 주행 승인 이후에도 팀 체크포인트의 원래 제한·타임아웃·실패 시 정지·독점 발행 조건을 유지한다.
