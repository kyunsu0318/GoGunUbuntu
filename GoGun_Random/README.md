# GoGun Mobility 통합 데모
Ubuntu: python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python -m streamlit run app.py

목적지 지도에서 정차 후보를 클릭하거나 목록에서 선택 후 확정. 충전 서비스에서 목표량 설정 및 호출. 약 40초 후 모의 결제, 승인 후 12초 복귀. 관제 메뉴에서 모의 신호등 정지 및 장애물 상태 확인. 지도는 오프라인 가상 격자이며 실제 K-City가 아니다. 차량 이동은 직선 보간이며 장애물 회피 경로는 구현하지 않았다. 60kWh 고객 배터리, 320원/kWh 예시 단가, 충전 시간 압축. 실제 결제 없음. 외부 연동 계약은 integration_contract.md 참조. 실제 ROS 2 브리지 및 FastAPI 서버는 포함되지 않음. 브라우저 테스트 미수행.

## Porter 통합 화면
충전 서비스와 목적지 지도는 한 페이지에 표시됩니다. 목표 SOC는 50~100% 정수 직접 입력입니다. 지도 후보를 클릭하거나 선택 상자로 확정한 후 호출하세요. vehicle.png는 포터 기반 탑차의 자체 제작 개념 일러스트입니다. porter.svg는 편집 가능한 원본입니다. 실제 K-City 지도 및 ROS 2 브리지는 별도 필요합니다.

## 랜덤 고객 요청
상단 입력값을 입력하고 새 고객 생성 버튼을 누르면 좌표와 초기 SOC가 새로 추첨됩니다. 동일 입력도 새 추첨이며 결과가 우연히 같을 수 있습니다. 운행 중 생성 불가. 완료 후 새 고객을 생성하세요. 목표 충전량은 직접 입력합니다.
외부 테스트: `python generate_request.py TEST-01` (JSON 출력만). `--stops stops.json`으로 실제 검증된 후보 목록 사용 가능. API 서버는 initial_soc 필드 지원 필요.
