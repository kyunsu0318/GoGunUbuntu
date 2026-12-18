import math
MAP_SHA='0cf4e2ec99237a365bc28bc657fafd1abb5bae59ada2d78ddc528b8cc737e492'
def verdict(c,a,catalog,stamp):
    r=a.get('result',{}); target=a.get('target_id'); q=c.get('candidates',{}).get(str(target)); actual=r.get('actual_route_ids'); expected=q.get('route_ids') if q else None
    errors=[]
    if c.get('map_sha256')!=MAP_SHA or c.get('drive_authorized') is not False or c.get('fingerprint')!=catalog.get('fingerprint'):errors.append('후보 지도 정보 불일치 — 후보 다시 계산')
    if not q:errors.append('선택 ID가 주행 시험 후보에 없음')
    if not isinstance(a.get('requested_at'),(float,int)) or not a['requested_at']>=stamp:errors.append('후보 계산 이후 새 경로 요청 필요')
    if a.get('reverse') is not False or r.get('success') is not True or r.get('code')!=0 or r.get('live_route_matched') is not True or r.get('auto_departure') is not False:errors.append('정차 상태 실제 경로 생성 미확인')
    if not expected or actual!=expected or actual[0]!=c.get('start_lanelet'):errors.append('실제 경로와 시험 후보 경로 불일치')
    try:
        p=r['start_xyz']; xy=c['xy']; d=float(r['remaining_distance_m']); g=r['goal']; points=catalog['points']; item=points[target]
        if type(target) is not int or target<0 or item['id']!=target or g!=item or g['lanelet_id']!=q['lanelet_id']:errors.append('목적지 데이터 불일치')
        if not all(math.isfinite(float(v)) for v in [p[0],p[1],xy[0],xy[1],d]) or math.hypot(p[0]-xy[0],p[1]-xy[1])>.5 or not 0<d<=170:errors.append('출발 위치 또는 경로 거리 불일치')
    except (KeyError,TypeError,ValueError,IndexError):errors.append('경로 좌표/거리 데이터 부족')
    return errors, actual, expected
