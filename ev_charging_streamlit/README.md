# 이동식 EV 충전 서비스 Streamlit 데모

ROS 2, MORAI, Autoware 연결 전에 UI를 검증하기 위한 독립형 웹앱입니다.

## Ubuntu 실행

```bash
cd ev_charging_streamlit
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
streamlit run app.py
```

## 사용 방법
1. 지도에서 위치를 클릭합니다.
2. 초기 SOC와 목표 SOC를 설정합니다.
3. **충전 차량 호출**을 누릅니다.
4. 약 12초 후 차량이 도착합니다(실제 주행 아님).
5. **충전 시작**을 누르면 가상 SOC가 1초당 1%p씩 증가합니다.
6. 목표 SOC 도달 시 완료 메시지와 알림이 표시됩니다.

## 참고
- 좌표는 WGS84 위도·경도이며 실제 Autoware 지도 좌표로의 변환은 아직 없습니다.
- 차량 이동, 충전 상태, 알림은 앱 세션 내부에서 시뮬레이션합니다.
- 알림은 웹앱을 열어 둔 상태에서만 표시됩니다. 브라우저가 닫힌 경우 푸시 알림은 지원하지 않습니다.
- 개발 데모이므로 영구 데이터 저장이나 사용자 인증은 구현되지 않았습니다.
