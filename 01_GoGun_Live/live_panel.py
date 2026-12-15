import os, math
import requests
import streamlit as st
import plotly.graph_objects as go
from kcity import PATH, STOPS, INDEX
from model import generate_customer
BASE='http://127.0.0.1:8765'
def live_panel():
    st.title('⚡ GoGun | LIVE 충전 관제')
    st.caption('실제 ROS 2 수신 데이터 · CSV 배경은 참고용 · 시뮬레이터 전용')
    try: d=requests.get(BASE+'/telemetry',timeout=1).json()
    except requests.RequestException: st.error('ROS 2 브리지 미연결'); return
    fresh=d.get('fresh') and d.get('frame')=='map'
    st.write('● 위치 수신 정상' if fresh else '○ 위치 미수신 / 좌표계 불일치')
    a,b=st.columns([1,1.5]); s=st.session_state
    with a:
        with st.container(border=True):
            st.subheader('고객 충전 요청')
            trigger=st.text_input('시나리오 입력','1')
            if st.button('랜덤 고객 생성'):
                try: s.live_customer=generate_customer(trigger,STOPS)
                except ValueError as e: st.error(str(e))
            goal=st.selectbox('목적지 후보',STOPS,index=None,format_func=lambda p:f'{p[0]:.2f}, {p[1]:.2f}')
            if st.button('직접 선택 확정',disabled=goal is None): s.live_customer=generate_customer('manual',[goal])
            c=s.get('live_customer'); limit=st.number_input('목표 충전량 (%)',50,100,80)
            if c:
                st.metric('고객 배터리',f"{c['initial_soc']} %"); st.progress(c['initial_soc']/100); st.metric('예상 요금',f"{round(60*(limit-c['initial_soc'])/100*320):,} 원")
                xy=(c['x'],c['y']); i=INDEX[xy]; p=PATH[min(i+1,len(PATH)-1)]; yaw=math.atan2(p[1]-xy[1],p[0]-xy[0]); st.write(f'목적지 {xy}'); confirmed=st.checkbox('CSV 좌표계 및 안전 정차 위치를 RViz2에서 검증함')
                for label,dispatch in [('RViz2 목적지 표시',False),('Autoware 목적지 전송',True)]:
                    if st.button(label,disabled=dispatch and not (confirmed and fresh and d.get('enabled')),type='primary' if dispatch else 'secondary'):
                        try:
                            r=requests.post(BASE+'/goal',json=dict(x=xy[0],y=xy[1],yaw=yaw,frame_id='map',dispatch=dispatch),timeout=2); r.raise_for_status(); st.success('전송 대기열 등록 (경로 승인/주행 시작 확인 아님)')
                        except requests.RequestException as e: st.error(str(e))
            st.caption('LIVE 충전·결제는 실제 도착/충전 상태 인터페이스 연결 전 비활성화. DEMO에서 기존 기능 사용 가능.')
        with st.container(border=True):
            st.subheader('차량 관제'); st.metric('현재 속도',f"{d.get('speed',0):.1f} km/h" if fresh else '—')
            for k,label in [('lane','차선'),('signal','신호등'),('obstacle','장애물')]: st.metric(label,d.get('perception',{}).get(k,'미수신') if d.get('perception_fresh') else '미수신')
    with b:
        fig=go.Figure(go.Scatter(x=[p[0] for p in PATH],y=[p[1] for p in PATH],mode='lines',name='CSV 참고 경로'))
        if fresh: fig.add_scatter(x=[d['x']],y=[d['y']],mode='markers',marker=dict(size=16,color='lime'),name='ROS 차량')
        if s.get('live_customer'): c=s.live_customer; fig.add_scatter(x=[c['x']],y=[c['y']],mode='markers',marker=dict(size=16,color='orange'),name='고객 목적지')
        if d.get('route_fresh') and d.get('route'): pts=d['route']; fig.add_scatter(x=[p[0] for p in pts],y=[p[1] for p in pts],mode='lines',name='ROS 경로')
        fig.update_layout(template='plotly_dark',height=480,yaxis=dict(scaleanchor='x'),uirevision='live'); st.plotly_chart(fig,use_container_width=True)
        for name in ('RViz2','MORAI'):
            url=os.getenv('GOGUN_'+name.upper()+'_STREAM',''); st.subheader(name+' 화면'); st.image(url) if url else st.info('화면 송출 URL 미설정 (별도 MJPEG/HTTP 이미지 송출 필요)')
