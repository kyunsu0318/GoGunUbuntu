# 실제 연동 계약 (아직 ROS 2 브리지 미구현)
GOGUN_API 환경 변수에 외부 FastAPI 주소를 지정하면 앱은 아래 REST 계약을 사용합니다. 기본 실행은 네트워크 서버가 필요 없습니다.
- GET /map → {"stops":[{"x":80.0,"y":60.0}]} : 실제 K-City map 프레임에서 검증한 정차 후보. 예시 숫자는 실제 지도 좌표가 아님.
- POST /jobs ← {"x":80,"y":60,"limit":80,"frame_id":"map","request_id":"UUID"} → {"id":"job-id"}. 서버에서 지도 범위, 정차 후보, 방향, 차량 가용성, 중복 요청 검증.
- GET /jobs/{id} → model.py snapshot과 같은 필드. phase: idle/dispatch/driving/charging/payment/returning/done/failed. x,y: map m, speed: km/h, soc: %, progress: 0~1, kwh: kWh, amount: KRW, power: kW, lane/signal/obstacle: 문자열, paid: bool. 실제 값은 ROS 2/충전기에서 수집. 결측값 처리 정책과 인증 필요.
- POST /jobs/{id}/payment : 모의 결제 승인, 멱등 처리. 실제 결제는 PG 승인 확인 후 별도 처리.

ROS 2 연동 계획: K-City Lanelet2 및 지도 투영 설정을 확인하고 정차 후보와 yaw를 구축. Autoware AD API 경로 설정 서비스와 운행 모드 확인. 차량 위치는 localization 및 TF map 기준으로 변환. 신호등/차선/장애물 상태는 실제 설치된 토픽과 메시지 타입 확인 후 변환. MORAI 제어 브리지 및 센서 설정은 별도 구현/검증. 충전 완료는 실제 충전기 상태로 확인. 결제 후 복귀 요청은 안전 조건 확인 후 수행. 앱에서 직접 차량 제어 명령을 발행하지 않음.

랜덤 고객 생성: model.generate_customer(trigger, points) 호출마다 새 UUID, 초기 SOC 0~40%, 후보 좌표를 생성. POST /jobs에 initial_soc 정수 필드를 추가했으므로 서버도 해당 필드를 검증하고 저장해야 함. CLI generate_request.py는 JSON 출력만 수행하며 앱 세션이나 ROS에 직접 전송하지 않음. 실제 지도에서는 검증된 정차 후보를 공급해야 함.

K-City demo uses raw CSV XY; `frame_id=map` is provisional, not a verified ROS frame. Do not dispatch real vehicles using demo stops. Validate coordinate transform, heading, route and safe stops on server. CSV signal locations do not provide live signal state.
