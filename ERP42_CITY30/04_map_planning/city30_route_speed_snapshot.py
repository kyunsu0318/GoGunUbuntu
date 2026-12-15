#!/usr/bin/env python3
"""Read-only MORAI/Autoware trajectory speed snapshot. No commands or services."""
import argparse, bisect, json, math, time
from pathlib import Path

def profile(points, xy):
    if len(points)<2 or not all(math.isfinite(v) for p in points for v in p):
        raise ValueError('invalid trajectory')
    arc=[0.0]; best=(math.inf,0.0,0)
    for i,(a,b) in enumerate(zip(points,points[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1]; length=math.hypot(dx,dy)
        t=max(0.,min(1.,((xy[0]-a[0])*dx+(xy[1]-a[1])*dy)/length**2)) if length>0 else 0.
        error=math.hypot(xy[0]-a[0]-t*dx,xy[1]-a[1]-t*dy)
        if error<best[0]:best=(error,arc[-1]+t*length,i)
        arc.append(arc[-1]+length)
    error,origin,i=best; remaining=arc[-1]-origin
    def velocity(s):
        j=min(len(arc)-2,max(0,bisect.bisect_right(arc,s)-1)); a,b=arc[j:j+2]
        t=(s-a)/(b-a) if b>a else 0.
        return 3.6*((1-t)*points[j][2]+t*points[j+1][2])
    def vmax(d):
        end=min(arc[-1],origin+d)
        return round(max([velocity(origin),velocity(end)]+[3.6*p[2] for p,s in zip(points,arc) if origin<=s<=end]),3)
    def first_threshold(kmh, beyond):
        return next((round(s-origin,3) for p,s in zip(points,arc) if s-origin>=beyond and 0<=p[2]*3.6<=kmh),None)
    return {'path_error_m':round(error,3),'remaining_local_trajectory_m':round(remaining,3),
            'max_forward_kmh':{str(d):vmax(d) for d in (10,20,50,100)},
            'first_near_zero_point_after_3m':first_threshold(.18,3.),
            'sample_kmh_by_forward_m':{str(d):round(velocity(origin+d),3) for d in (0,5,10,15,20,30,40,50,70,100) if d<=remaining},
            'end_speed_kmh':round(points[-1][2]*3.6,3),'point_count':len(points)}

CORE={'plan':'/planning/trajectory','odom':'/localization/kinematic_state','limit':'/planning/scenario_planning/current_max_velocity','route':'/planning/mission_planning/route','cmd':'/control/command/control_cmd','ego':'/ego_vehicle_status'}

def run():
    import rclpy
    from rclpy.qos import QoSProfile
    from rosidl_runtime_py.utilities import get_message
    from rosidl_runtime_py.convert import message_to_ordereddict
    rclpy.init(); n=rclpy.create_node('city30_readonly_speed_snapshot'); data={}; subs={}; notes={}; gids={}; start=time.monotonic(); topics=dict(CORE)
    try:
        while time.monotonic()-start<8.:
            known=dict(n.get_topic_names_and_types())
            # Discover actual planning trajectory and velocity-factor streams, not guessed types.
            for t,types in sorted(known.items()):
                if t in topics.values() or len(types)!=1:continue
                low=t.lower(); typ=types[0].lower()
                if (t.startswith('/planning/') and typ.endswith('/trajectory') and len([k for k in topics if k.startswith('upstream:')])<6):topics['upstream:'+t]=t
                elif ('velocity_factor' in low or 'stop_reason' in low) and len([k for k in topics if k.startswith('factor:')])<4:topics['factor:'+t]=t
            for k,t in list(topics.items()):
                if k in subs:continue
                eps=n.get_publishers_info_by_topic(t); types=known.get(t,[])
                if len(eps)!=1 or len(types)!=1:
                    notes[k]={'publisher_count':len(eps),'types':types};continue
                try:
                    q=eps[0].qos_profile;gids[k]=tuple(eps[0].endpoint_gid)
                    subs[k]=n.create_subscription(get_message(types[0]),t,lambda m,k=k:data.update({k:(time.monotonic(),m)}),QoSProfile(depth=5,reliability=q.reliability,durability=q.durability))
                    notes.pop(k,None)
                except Exception as e:notes[k]=repr(e)
            rclpy.spin_once(n,timeout_sec=.08)
        now=time.monotonic(); out={'scope':'read only; parked snapshot, not driving evidence','sample_age_s':{},'missing':{},'profiles':{}}
        for k,t in topics.items():
            eps=n.get_publishers_info_by_topic(t)
            if k not in data or len(eps)!=1 or tuple(eps[0].endpoint_gid)!=gids.get(k):
                out['missing'][k]=notes.get(k,'no message or endpoint changed'); data.pop(k,None)
            else:out['sample_age_s'][k]=round(now-data[k][0],3)
        m=lambda k:data[k][1] if k in data else None
        od=m('odom'); route=m('route'); lim=m('limit'); cmd=m('cmd'); ego=m('ego')
        if lim is not None:out['effective_limit_kmh']=float(lim.max_velocity)*3.6
        if ego is not None:out['ego_speed_kmh']=math.hypot(ego.velocity.x,ego.velocity.y,ego.velocity.z)*3.6;out['ego_brake']=float(ego.brake)
        if cmd is not None:out['parked_gate_command']={'velocity_kmh':float(cmd.longitudinal.velocity)*3.6,'acceleration_ms2':float(cmd.longitudinal.acceleration)}
        if od is not None:
            pos=od.pose.pose.position; xy=(float(pos.x),float(pos.y)); out['ego_map_xy']=xy;out['odom_frame']=od.header.frame_id
            if route is not None:
                try:
                    goal=route.goal_pose.position;out['route_goal_xy']=[float(goal.x),float(goal.y)];out['route_frame']=route.header.frame_id
                    if od.header.frame_id==route.header.frame_id:out['goal_straight_line_distance_m']=round(math.hypot(xy[0]-goal.x,xy[1]-goal.y),3)
                    ids=[int(s.preferred_primitive.id) for s in route.segments];out['route_segments']=len(ids)
                    p=Path.home()/'morai_ws/tools/kcity_city/city30_final_review_1797142625121323453/city30_release_1797146685363937348.json'
                    if p.is_file():out['original_main_route_matches']=ids==json.loads(p.read_text())['main_route_ids']
                except Exception as e:out['route_detail_error']=repr(e)
            for k in data:
                if k!='plan' and not k.startswith('upstream:'):continue
                try:
                    tr=m(k)
                    if not od.header.frame_id or tr.header.frame_id!=od.header.frame_id:raise ValueError('frame mismatch')
                    pts=[(float(p.pose.position.x),float(p.pose.position.y),float(p.longitudinal_velocity_mps)) for p in tr.points]
                    out['profiles'][topics[k]]=profile(pts,xy)
                except Exception as e:out['profiles'][topics[k]]={'error':repr(e)}
        for k in data:
            if k.startswith('factor:'):
                value=json.dumps(message_to_ordereddict(m(k)),ensure_ascii=False,default=str)
                out.setdefault('velocity_factors',{})[topics[k]]=value[:1800]+(' ... truncated' if len(value)>1800 else '')
        print(json.dumps(out,indent=2,ensure_ascii=False,allow_nan=False))
        print('READ ONLY COMPLETE | NO VEHICLE COMMAND SENT')
    finally:
        n.destroy_node();rclpy.shutdown()

def selftest():
    p=[(0.,0.,0.),(10.,0.,5.),(20.,0.,8.),(30.,0.,0.)]
    r=profile(p,(5.,1.)); assert r['path_error_m']==1. and r['remaining_local_trajectory_m']==25.
    assert r['sample_kmh_by_forward_m']['0']==9. and r['max_forward_kmh']['20']==28.8
    assert r['first_near_zero_point_after_3m']==25.
    assert profile([(0.,0.,0.),(0.,0.,0.),(10.,0.,2.)],(0.,0.))['max_forward_kmh']['10']==7.2
    try:profile([(0.,0.,float('nan')),(1.,0.,0.)],(0.,0.))
    except ValueError:pass
    else:raise AssertionError('non-finite trajectory accepted')
    print('PASS: synthetic profile projection, speed interpolation, stop point, duplicate point, invalid input')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--self-test',action='store_true');a=p.parse_args()
    if a.self_test:selftest()
    else:run()
