import os, math
import streamlit as st
import folium
from streamlit_folium import st_folium
import requests

st.set_page_config(page_title='GoGun | Mobility', page_icon='⚡', layout='wide')
API = os.getenv('GOGUN_API_URL','http://127.0.0.1:8000')
st.markdown('''<style>
.stApp {background:#101216;color:#eef1f5} [data-testid="stHeader"]{background:transparent} .block-container{max-width:1600px;padding:2rem 2rem 1rem} h1,h2,h3{letter-spacing:-.04em} [data-testid="stVerticalBlockBorderWrapper"]{background:#1a1e25;border-radius:20px;border-color:#303640} [data-testid="stMetric"]{background:#20252d;border-radius:14px;padding:15px} .stButton button{border-radius:12px;min-height:48px;font-weight:700} .stButton button[kind="primary"]{background:#b6f36b;color:#101610;border:0} iframe{border-radius:16px} .eyebrow{font-size:12px;letter-spacing:.18em;color:#99a5b6} .muted{color:#99a5b6;font-size:13px} .brand{font-size:29px;font-weight:800;letter-spacing:.12em} .green{color:#b6f36b} .car{background:radial-gradient(ellipse at center,#39424c 0%,#1a1e25 68%);border-radius:18px;padding:8px} </style>''',unsafe_allow_html=True)
for k,v in {'location':None,'request_id':None,'job':None}.items():
    if k not in st.session_state: st.session_state[k]=v

def get(path):
    r=requests.get(API+path,timeout=2);r.raise_for_status();return r.json()

try: online=get('/health').get('status')=='ok'
except (requests.RequestException,ValueError): online=False
if st.session_state.request_id and online:
    try: st.session_state.job=get('/charging/'+st.session_state.request_id)
    except (requests.RequestException,ValueError): pass
job=st.session_state.job or {}
status=job.get('status','idle')
labels={'idle':'호출 대기','pending':'배차 대기','dispatched':'목적지 전달','rejected':'요청 거절','arrived':'도착','failed':'실패','driving':'자율주행 중','charging':'충전 중','completed':'충전 완료','returning':'복귀 중'}
head,conn=st.columns([4,1]);head.markdown('<div class="brand">GOGUN<span class="green"> / </span>MOBILITY</div><div class="eyebrow">AUTONOMOUS CHARGING SYSTEM</div>',unsafe_allow_html=True);conn.caption('SYSTEM CONNECTION');conn.write('🟢 API 연결' if online else '⚪ API 오프라인')
left,mid,right=st.columns([1,2.05,1.1],gap='medium')
with left:
    with st.container(border=True):
        st.caption('01 / VEHICLE')
        st.subheader('GOGUN EV-01')
        st.markdown('''<div class="car"><svg viewBox="0 0 240 300" width="100%" xmlns="http://www.w3.org/2000/svg"><defs><linearGradient id="body"><stop stop-color="#657582"/><stop offset=".48" stop-color="#e3e9ef"/><stop offset="1" stop-color="#697984"/></linearGradient></defs><ellipse cx="120" cy="150" rx="83" ry="132" fill="#11151a" opacity=".6"/><g fill="#101318"><rect x="45" y="55" width="25" height="57" rx="9"/><rect x="170" y="55" width="25" height="57" rx="9"/><rect x="45" y="199" width="25" height="57" rx="9"/><rect x="170" y="199" width="25" height="57" rx="9"/></g><rect x="61" y="18" width="118" height="265" rx="42" fill="url(#body)" stroke="#9ba9b5"/><path d="M77 82 Q120 55 163 82 L154 121 H86Z" fill="#202d3b"/><rect x="77" y="132" width="86" height="109" rx="12" fill="#303b45" stroke="#81909b"/><rect x="85" y="140" width="70" height="93" rx="8" fill="#202830"/><path d="M125 153 L105 189 H122 L115 218 L139 179 H122Z" fill="#b6f36b"/><path d="M73 49 L99 40 M141 40 L167 49" stroke="#d6f6ff" stroke-width="6" stroke-linecap="round"/><path d="M75 262 H99 M141 262 H165" stroke="#ef6565" stroke-width="5" stroke-linecap="round"/></svg></div>''',unsafe_allow_html=True)
        st.caption('차량 모델 시각화 · 예시')
        st.metric('차량 배터리','— %');st.metric('현재 속도','— km/h');st.write('서비스 상태 · '+labels.get(status,status));st.caption('차량 텔레메트리 미연동')
with mid:
    with st.container(border=True):
        st.caption('02 / NAVIGATION');st.subheader('충전 목적지 설정')
        m=folium.Map(location=[36.63,127.49],zoom_start=14,tiles='CartoDB dark_matter')
        if st.session_state.location: folium.Marker(st.session_state.location,tooltip='선택한 충전 위치',icon=folium.Icon(color='green',icon='bolt',prefix='fa')).add_to(m)
        data=st_folium(m,height=480,use_container_width=True,key='map',returned_objects=['last_clicked'])
        if data and data.get('last_clicked'):
            p=data['last_clicked'];loc=[p['lat'],p['lng']]
            if loc!=st.session_state.location: st.session_state.location=loc;st.rerun()
        loc=st.session_state.location
        st.caption(f'선택 좌표  {loc[0]:.6f}° N / {loc[1]:.6f}° E' if loc else '지도에서 충전받을 위치를 선택하세요.')
        st.caption('일반 지도 표시 · MORAI 지도 좌표 및 실제 주행 경로는 미연동')
with right:
    with st.container(border=True):
        st.caption('03 / CHARGING');st.subheader('충전 서비스')
        st.metric('충전 진행률','— %');st.caption('충전 데이터 미수신')
        st.divider();st.write('**서비스 요청**');st.write(labels.get(status,status))
        active=status not in ('idle','rejected','failed','completed')
        if st.button('⚡ 충전 차량 호출',type='primary',use_container_width=True,disabled=not online or not loc or active):
            try:
                r=requests.post(API+'/charging/request',json={'latitude':loc[0],'longitude':loc[1]},timeout=5);r.raise_for_status();st.session_state.job=r.json();st.session_state.request_id=r.json()['request_id'];st.rerun()
            except (requests.RequestException,ValueError,KeyError) as e: st.error(f'요청 실패: {e}')
        if st.button('상태 새로고침',use_container_width=True): st.rerun()
        if st.session_state.request_id: st.caption('REQUEST / '+st.session_state.request_id[:8])
        if status=='rejected': st.warning('목적지 요청이 거절되었습니다. 지도 좌표 변환 설정을 확인하세요.')
        st.divider();st.caption('SERVICE FLOW')
        for title,states in [('01  요청 접수',('pending',)),('02  목적지 전달',('dispatched','driving')),('03  차량 도착',('arrived',)),('04  충전 서비스',('charging','completed')),('05  차량 복귀',('returning',))]: st.write(('🟢 ' if status in states else '⚪ ')+title)
st.divider();st.caption('GOGUN  /  AUTONOMOUS MOBILITY     •     STREAMLIT HMI     •     ROS 2 / AUTOWARE / MORAI integration pending verification')
