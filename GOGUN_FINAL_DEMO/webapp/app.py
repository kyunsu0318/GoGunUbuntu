import os, time, uuid
from pathlib import Path
import streamlit as st
import requests
import plotly.graph_objects as go
from model import Demo, generate_customer
from kcity import PATH, LIGHTS, HOME, STOPS, INDEX

st.set_page_config(page_title='GoGun | 이동식 충전소', layout='wide')
st.html('''<style>.stApp{background:#15191d}.block-container{max-width:1500px;padding:2rem 2rem 1rem}.brand{font-size:26px;font-weight:800;letter-spacing:2px}.muted{color:#a7b3bd;font-size:14px}.soc{font-size:64px;font-weight:700;color:#e9fff4;line-height:1.1}[data-testid=stMetric]{background:#222a30;padding:12px;border-radius:8px}.stButton button{min-height:44px}</style>''')
if st.sidebar.radio('운영 모드',['DEMO','LIVE']) == 'LIVE':
    from live_panel import live_panel
    # ERP42_LIVE_MAP_STABLE_V1
    auto_refresh = st.sidebar.checkbox("LIVE 화면 자동 갱신 (1초)", value=False,
                                       key="erp42_live_auto_refresh_v1")
    st.sidebar.button("현재 위치 및 지도 새로고침", key="erp42_live_manual_refresh_v1")
    if auto_refresh:
        st.sidebar.caption("자동 갱신 중 · 목적지 선택 시 끄세요.")
        st.fragment(run_every=1)(live_panel)()
    else:
        st.sidebar.caption("지도 고정 · 마지막 조회 화면입니다. 최신 위치는 새로고침하세요.")
        live_panel()
    st.stop()
s=st.session_state
for k,v in dict(demo=Demo(),goal=None,limit=80,job=None,prompted=False,show_payment=False,customer=None).items():
    if k not in s: s[k]=v
API=os.getenv('GOGUN_API','').rstrip('/')

# Optional fixed initial SOC for the offline presentation; LIVE and external API
# modes retain their existing behaviour.
def new_demo_customer(trigger, points):
    customer = generate_customer(trigger, points)
    fixed = os.getenv("GOGUN_DEMO_FIXED_SOC")
    if not API and fixed is not None:
        soc = int(fixed)
        if not 0 <= soc <= 40:
            raise ValueError("DEMO 초기 SOC는 0~40% 범위여야 합니다.")
        customer["initial_soc"] = soc
    return customer

labels=dict(idle='충전 대기',dispatch='배차 중',driving='자율주행 중',charging='충전 중',payment='결제 대기',returning='차고지 복귀',done='서비스 완료',failed='서비스 오류')
def api(method,path,**kw):
    r=requests.request(method,API+path,timeout=3,**kw); r.raise_for_status(); return r.json()
def snapshot():
    return (api('GET','/jobs/'+s.job) if s.job else Demo().snapshot(0)) if API else s.demo.snapshot(time.monotonic())
@st.dialog('충전 완료 · 결제 요청')
def payment(d):
    st.metric('총 결제 금액',f"{d['amount']:,} 원")
    st.write(f"충전량 {d['kwh']:.2f} kWh")
    st.warning('모의 결제입니다. 실제 금전 거래는 없습니다.')
    if st.button('모의 결제 완료',type='primary',use_container_width=True):
        try:
            if API: api('POST','/jobs/'+s.job+'/payment')
            else: s.demo.paid=True; s.demo.paid_at=time.monotonic()
            st.rerun()
        except requests.RequestException as e: st.error(str(e))
    if st.button('나중에 결제'): st.rerun()

st.html('<div class="brand">GOGUN <span style="color:#73e1ad">⚡</span> MOBILITY</div><div class="muted">이동식 전기차 충전소 · '+('외부 연동 모드' if API else '독립 시뮬레이션 / DEMO')+'</div>')
@st.fragment(run_every=1)
def screen():
    try:
        d=snapshot()
        points=[(p['x'],p['y']) for p in api('GET','/map')['stops']] if API else STOPS
    except (requests.RequestException,KeyError,ValueError) as e: st.error(f'연동 서버 오류: {e}'); return
    phase=d['phase']; busy=phase not in ('idle','done','failed')
    with st.container(border=True):
        st.subheader('랜덤 고객 요청 생성')
        with st.form('customer_generator'):
            trigger=st.text_input('시나리오 입력값 (예: 1, TEST-02)',value='1',disabled=busy)
            generate=st.form_submit_button('새 고객 생성',disabled=busy or not points)
        if generate:
            try:
                customer=new_demo_customer(trigger,points)
                s.customer=customer
                s.goal=(customer['x'],customer['y'])
                s.demo=Demo(initial_soc=customer['initial_soc'])
                s.job=None; s.prompted=False; s.show_payment=False
                s.last_map_selection=[]
                st.rerun()
            except ValueError as e: st.error(str(e))
        if s.customer:
            st.caption(f"요청 {s.customer['request_id'][:8]} · 입력 {s.customer['trigger']} · 초기 배터리 {s.customer['initial_soc']}%")
    if s.customer and not s.job and phase=='idle':
        d=s.demo.snapshot(0)
    st.caption('● '+labels.get(phase,phase)+'  |  '+('외부 서버 데이터' if API else '모의 데이터'))
    left,right=st.columns([1,1.25],gap='large')
    with left:
        st.subheader('충전 서비스')
        st.image(str(Path(__file__).with_name('vehicle.png')),use_container_width=True)
        st.caption('GOGUN EV-01 · 포터 기반 이동식 충전 탑차 (개념 일러스트)')
        st.html(f'<div class="muted">고객 차량 배터리</div><div class="soc">{str(d["soc"])+"%" if s.customer else "—"}</div>')
        st.progress(d['soc']/100)
        if 'limit_input' not in s: s.limit_input=s.limit
        def update(): s.limit=int(s.limit_input)
        st.number_input('목표 충전량 (%) · 직접 입력',min_value=50,max_value=100,step=1,key='limit_input',on_change=update,disabled=busy)
        if not API:
            kwh=60*(s.limit-s.demo.initial_soc)/100
            st.caption(f'예상 충전량 {kwh:.2f} kWh · 예상 요금 {round(kwh*320):,}원 (데모 단가 320원/kWh)')
        a,b,c=st.columns(3); a.metric('충전 전력',f"{d['power']} kW"); b.metric('충전량',f"{d['kwh']:.2f} kWh"); c.metric('누적 요금',f"{d['amount']:,}원")
        st.caption('충전 진행률'); st.progress(d['progress'])
        if s.goal is None: st.info('상단에서 새 고객을 생성하세요.')
        else: st.write(f'목적지 X {s.goal[0]:.1f} / Y {s.goal[1]:.1f} m')
        if st.button('충전 차량 호출',type='primary',use_container_width=True,disabled=busy or s.goal not in points or s.customer is None or phase != "idle"):
            try:
                if API: s.job=api('POST','/jobs',json=dict(x=s.goal[0],y=s.goal[1],limit=s.limit,frame_id='map',request_id=str(uuid.uuid4()),initial_soc=s.customer["initial_soc"] if s.customer else s.demo.initial_soc))['id']
                else: s.demo=Demo(goal=s.goal,limit=s.limit,initial_soc=s.demo.initial_soc,start=time.monotonic(),running=True)
                s.prompted=False; st.rerun()
            except requests.RequestException as e: st.error(str(e))
        if phase=='payment' and st.button('결제 창 열기'): s.show_payment=True; st.rerun()
        if d['paid']: st.success(f"모의 결제 영수증 · {d['amount']:,}원")
        if not API and st.button('데모 초기화'): s.demo=Demo(); s.customer=None; s.goal=None; s.prompted=False; st.rerun()
    with right:
        st.subheader('목적지 지도')
        st.caption('K-City 정차 후보 / map 좌표 (m)' if API else 'K-City CSV 주행 경로 · 원본 XY 좌표 / 모의 정차 후보')
        fig=go.Figure()
        if not API:
            fig.add_trace(go.Scatter(x=[p[0] for p in PATH],y=[p[1] for p in PATH],mode='lines',line=dict(width=5,color='#637786'),name='K-City 주행 경로'))
            fig.add_trace(go.Scatter(x=[float(p['x']) for p in LIGHTS],y=[float(p['y']) for p in LIGHTS],text=[p['name'] for p in LIGHTS],mode='markers',marker=dict(size=9,color='#ffb454',symbol='diamond'),name='신호등 위치'))
            fig.add_trace(go.Scatter(x=[HOME[0]],y=[HOME[1]],mode='markers',marker=dict(size=13,color='#ffffff'),name='가상 차고지'))
            if s.goal in INDEX:
                route=PATH[:INDEX[s.goal]+1]
                fig.add_trace(go.Scatter(x=[p[0] for p in route],y=[p[1] for p in route],mode='lines',line=dict(width=4,color='#73e1ad'),name='선택 경로'))
        candidate_trace=len(fig.data)
        fig.add_trace(go.Scatter(x=[p[0] for p in points],y=[p[1] for p in points],mode='markers',marker=dict(size=15,color='#a1b5c4'),name='정차 후보'))
        if s.goal is not None: fig.add_trace(go.Scatter(x=[s.goal[0]],y=[s.goal[1]],mode='markers',marker=dict(size=21,color='#ffd37a',symbol='circle-open'),name='선택 위치'))
        fig.add_trace(go.Scatter(x=[d['x']],y=[d['y']],mode='markers',marker=dict(size=16,color='#73e1ad'),name='충전 차량'))
        fig.update_layout(template='plotly_dark',height=560,margin=dict(l=15,r=15,t=15,b=15),yaxis=dict(scaleanchor='x'),uirevision='map',clickmode='event+select',legend=dict(orientation='h',y=-.15))
        event=st.plotly_chart(fig,use_container_width=True,key='map_plot',on_select='rerun',selection_mode='points')
        selected=list(event.selection.points)
        if selected != s.get('last_map_selection',[]):
            s.last_map_selection=selected
            if not busy and selected :
                p=selected[0]; xy=(p.get('x'),p.get('y'))
                if p.get('curve_number')==candidate_trace and xy in points: s.goal=xy; s.customer = s.customer or new_demo_customer("manual",[xy]); s.customer.update(x=xy[0],y=xy[1]); s.demo=Demo(initial_soc=s.customer["initial_soc"]); s.job=None; st.rerun()
        chosen=st.selectbox('정차 위치 직접 선택',points,index=None,format_func=lambda p:f'X {p[0]} / Y {p[1]}',disabled=busy,key='stop_choice')
        if st.button('선택 위치 확정',disabled=busy or chosen is None): s.goal=tuple(chosen); s.customer=s.customer or new_demo_customer("manual",[s.goal]); s.customer.update(x=s.goal[0],y=s.goal[1]); s.demo=Demo(initial_soc=s.customer["initial_soc"]); s.job=None; st.rerun()
        st.subheader('자율주행 관제')
        a,b,c=st.columns(3); a.metric('차선 검출',d['lane']); b.metric('신호등',d['signal']); c.metric('장애물',d['obstacle'])
        st.metric('모의 차량 속도',f"{d['speed']} km/h")
        st.caption(f"현재 좌표 X {d['x']:.2f} / Y {d['y']:.2f} m")
        if not API: st.caption('CSV 경로 추종 시각화 및 시간 기반 모의 인지입니다. 복귀는 역방향 재생이며 실제 주행 제어가 아닙니다. 정차 후보는 안전 검증되지 않았습니다.')
    if phase=='payment' and not s.prompted:
        s.prompted=True; s.show_payment=True; st.rerun()
screen()
if s.pop('show_payment',False):
    try: payment(snapshot())
    except requests.RequestException as e: st.error(str(e))
