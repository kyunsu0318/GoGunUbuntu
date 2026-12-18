import json, math
from pathlib import Path

def eligible_ids(data):
    x=json.loads((Path(__file__).parent/'erp42_stop_goal_rules.json').read_text())
    if x['fingerprint']!=data.get('fingerprint'):raise ValueError('Stop candidate catalogue changed; regenerate filter')
    allowed=set(x['allowed_lanes'])
    return {p['id'] for p in data['points'] if p['lanelet_id'] in allowed}

def trial_ids(data,telemetry):
    x=json.loads((Path(__file__).parent/'erp42_trial_candidates.json').read_text())
    if x['fingerprint']!=data.get('fingerprint'):raise ValueError('목적지 데이터 변경: 주행 후보 다시 계산')
    if not telemetry.get('localization_fresh') or telemetry.get('frame')!='map':raise ValueError('현재 위치 미수신')
    if math.hypot(float(telemetry['x'])-x['xy'][0],float(telemetry['y'])-x['xy'][1])>.5:raise ValueError('차량 위치 변경: 주행 후보 다시 계산')
    return {int(i) for i in x['candidates']}
