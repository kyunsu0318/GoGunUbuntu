# GoGun Mobility HMI
기존 Streamlit app.py를 백업한 후 이 파일로 교체합니다.

```bash
pip install -r requirements.txt
streamlit run app.py
```
기존 FastAPI 서버를 127.0.0.1:8000에서 실행해야 호출할 수 있습니다. GOGUN_API_URL 환경변수로 변경 가능합니다.
지도는 인터넷 연결이 필요합니다. 차량 그림은 SVG이며 실제 차량 데이터가 아닙니다. 배터리/속도/충전률은 실제 데이터 연결 전까지 미표시합니다. 기존 API의 dispatched는 목적지 전달이지 주행 성공이 아닙니다. ROS 2 및 MORAI 코드는 변경하지 않습니다. 상태는 새로고침 버튼으로 조회합니다. 단일 요청 UI이며 기존 서버에는 인증 및 배차 잠금이 필요합니다.
