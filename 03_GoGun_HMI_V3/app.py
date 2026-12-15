import time
from pathlib import Path
import textwrap
from datetime import datetime
import streamlit as st
import folium
from streamlit_folium import st_folium
def render_html(content):
    st.html(textwrap.dedent(content).strip())

st.set_page_config(page_title='GoGun • 차량 제어',layout='wide',initial_sidebar_state='collapsed')
render_html('''<style>
.stApp{background:#222120;color:#eeeae6} [data-testid=stHeader],#MainMenu,footer{display:none} .block-container{max-width:1700px;padding:12px 20px 10px} [data-testid=stHorizontalBlock]{gap:18px} [data-testid=stVerticalBlock]{gap:9px} h1,h2,h3,p{letter-spacing:-.025em} .top{display:flex;justify-content:space-between;background:#161616;padding:12px 18px;font-size:13px;border-bottom:1px solid #393735} .vehicle{background:radial-gradient(ellipse at 48% 60%,#393534,#18191b 66%);min-height:0;padding:20px 18px 12px} .small{font-size:12px;color:#aaa6a2} .big{font-size:46px;font-weight:500;line-height:1.1} .green{color:#8cc879} .panel{background:#393532;padding:16px;border-radius:5px} .line{display:flex;justify-content:space-between;border-bottom:1px solid #4a4642;padding:9px 0;font-size:13px} .stButton button{border:0;border-radius:4px;background:#494541;color:#f2eeea;min-height:39px} .stButton button[kind=primary]{background:#a18c79;color:#fff} [data-testid=stRadio] label{padding:7px 4px;font-size:14px} [data-testid=stRadio] [role=radiogroup]{gap:2px} .stProgress>div>div>div>div{background:#79b961} iframe{border-radius:4px} .dock{background:#141414;padding:17px;display:flex;justify-content:space-around;font-size:15px;color:#ddd} .search{background:#302e2c;padding:10px;color:#aaa;font-size:13px} </style>''')
HOME=[36.63,127.49]
for k,v in dict(location=None,target=None,started=None,limit=80).items():
    if k not in st.session_state: st.session_state[k]=v
@st.fragment(run_every=1)
def screen():
    s=st.session_state
    # Keep application state separate from conditional widget state.
    for k,v in dict(location=None,target=None,started=None,limit=80,job_limit=80).items():
        if k not in s: s[k]=v
    t=time.monotonic()-s.started if s.started is not None else 0
    active=s.started is not None and t<40
    status='대기 중' if s.started is None else '배차 중' if t<2 else '자율주행 중' if t<14 else '충전 중' if t<28 else '차고지 복귀 중' if t<40 else '서비스 완료'
    f=0 if t<2 else min(1,(t-2)/12) if t<28 else max(0,1-(t-28)/12)
    charge=min(1,max(0,(t-14)/14)); battery=92-int(charge*22)-int(min(1,max(0,(t-2)/12))*3)-int(min(1,max(0,(t-28)/12))*3); speed=32 if status in ('자율주행 중','차고지 복귀 중') else 0
    pos=[a+(b-a)*f for a,b in zip(HOME,s.target or HOME)]
    render_html(f'<div class="top"><span>GOGUN &nbsp; / &nbsp; MOBILITY</span><span>{battery}% ▰ &nbsp; 🔒 &nbsp; {datetime.now():%H:%M} &nbsp; · &nbsp; DEMO</span><span>● 가상 차량 연결 &nbsp; | &nbsp; 운전자</span></div>')
    left,menu,right=st.columns([4,1.65,4.35])
    with left:
        render_html(f'<div class="vehicle"><span class="green">ϟ</span><div style="font-size:20px">{status}</div><div class="small">충전 차량 잔량 {battery}%<br>GOGUN EV-01 · P / D</div><div style="margin-top:22px" class="big">{speed}<span class="small"> km/h</span></div></div>',)
        st.image(str(Path(__file__).parent / "vehicle.png"), use_container_width=True)
        render_html(f'<div class="line"><span>자율주행</span><span class="green">DEMO</span></div><div class="line"><span>차량 상태</span><span>{status}</span></div>')
        render_html('<div class="panel"><b>GoGun EV-01</b><br><span class="small">이동식 무인 충전 차량 · 시뮬레이션</span></div>')
    with menu:
        render_html('<div class="search">⌕ &nbsp; 차량 설정</div>')
        page=st.radio('메뉴',['⚡  충전','⌖  내비게이션','◈  차량 정보','⚙  시스템'],label_visibility='collapsed',key='page')
        st.caption('GOGUN OS / DEMO')
    with right:
        if page=='⚡  충전':
            soc=round(43+((s.job_limit if s.started is not None else s.limit)-43)*charge)
            render_html(f'<div class="small">고객 차량 배터리</div><div class="big">{soc}%</div><div class="panel"><b>{status}</b><div class="small">충전 한도 {s.job_limit if active else s.limit}% · 가상 충전 서비스</div></div>')
            st.progress(soc/100)
            if '_limit_widget' not in s: s['_limit_widget']=s.limit
            st.slider('충전 한도 (%)',50,100,key='_limit_widget',disabled=active,on_change=lambda: s.update(limit=s['_limit_widget']))
            st.caption(f'충전 진행률 {charge*100:.0f}%')
            st.progress(charge)
            st.markdown('**충전 위치**')
            st.caption(f'{s.location[0]:.6f}, {s.location[1]:.6f}' if s.location else '내비게이션 메뉴에서 목적지를 선택하세요.')
            if st.button('충전 차량 호출',type='primary',use_container_width=True,disabled=active or not s.location):
                s.target=list(s.location);s.job_limit=s.limit;s.started=time.monotonic();st.rerun()
            if st.button('데모 초기화',use_container_width=True):
                s.started=None;s.target=None;st.rerun()
            render_html('<div class="panel"><span class="small">충전 안내</span><br>배차 → 자율주행 → 충전 → 복귀</div>')
        elif page=='⌖  내비게이션':
            st.subheader('충전 목적지')
            m=folium.Map(location=HOME,zoom_start=14,tiles='CartoDB dark_matter')
            folium.Marker(HOME,tooltip='차고지').add_to(m)
            if s.location: folium.Marker(s.location,tooltip='충전 위치',icon=folium.Icon(color='green')).add_to(m)
            if s.target: folium.PolyLine([HOME,s.target],color='#8cc879',dash_array='6 6').add_to(m)
            folium.CircleMarker(pos,radius=8,color='#eee',fill=True,fill_color='#8cc879',fill_opacity=1).add_to(m)
            data=st_folium(m,height=390,use_container_width=True,key='map',returned_objects=['last_clicked'])
            if not active and data and data.get('last_clicked'):
                p=data['last_clicked']; loc=[p['lat'],p['lng']]
                if loc!=s.location: s.location=loc;st.rerun()
            st.caption('지도 클릭 후 충전 메뉴에서 호출하세요. 이동 경로는 데모용 직선입니다.')
        elif page=='◈  차량 정보':
            st.subheader('차량 정보');st.write('GOGUN EV-01');st.metric('충전 차량 배터리',f'{battery}%');st.metric('속도',f'{speed} km/h');st.write(status)
        else:
            st.subheader('시스템 설정');st.write('독립 실행 모드');st.info('ROS 2 / MORAI / Autoware / FastAPI 연결 없음. 모든 차량 수치는 가상 데이터입니다.')
    render_html('<div class="dock"><span>◈ &nbsp; 차량</span><span>23°</span><span>⌖ &nbsp; 내비게이션</span><span class="green">ϟ &nbsp; 충전</span><span>♫</span><span>⚙</span></div>')
    st.caption('하단 바는 디자인 요소입니다. 실제 메뉴는 중앙에서 선택하세요. · SIMULATION ONLY')
screen()
