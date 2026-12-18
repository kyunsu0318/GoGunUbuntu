#!/usr/bin/env python3
"""Bounded Autoware path-following commissioning candidate, MORAI SIM ONLY.
Uses official Autoware operation/motion services, a private trial actuator topic,
and existing V4 parked handoff. Does not grant production release or clear latch.
Requires a reviewed simulation-only test scope; no physical vehicle connection.
"""
import argparse, hashlib, importlib.util, json, math, multiprocessing as mp
import os, signal, subprocess, sys, time
from pathlib import Path

H=Path.home(); TOOLS=H/'morai_ws/tools'; DOWNLOADS=H/'Downloads'
V4=DOWNLOADS/'city30_commissioning_handoff_v4.py'
V4_SHA='f9d545875c5d7dcc0307d1c15aedc18b241520348bab258342f62ede392f5edc'
CONVERTER_SHA='0b12fea83a2335f597a68b0dd0fffa147bcd03fe3e1681033c73727af015af89'
OLD=TOOLS/'morai_vehicle_interface_v5_city30_parked_producer.py'
EXPECTED=TOOLS/'kcity_city/city30_final_review_1797142625121323453/city30_release_1797146685363937348.json'
CMD='/city30_commissioning/ctrl_cmd'; NAME='morai_vehicle_interface_v5'
# 30 km/h simulation-only bounded stage, derived from the successful 20 km/h trial.
# The 30 km/h envelope is not a full-route release.
CAP=30.; COMMAND_CAP=27.5; MAX=30.; MOTION_SEC=1800.; MAX_TRAVEL=4200.; HEARTBEAT=.6
MAX_TOTAL_DISPLACEMENT=4400.; MIN_PEAK=27. # historical speed-stage reference only
PRIOR=H/'city30_autoware_commissioning_1797188735642546897.json'
DESTINATION=(-33.519830207891076,-252.32047135890633)
DYNAMIC_GOAL=None
LONG_TARGET=6395
LONG_ROUTE=[5053619,5041215,5051082,5100756,5030321]
LONG_START=(41.30714797973633,-184.07662963867188)
LONG_GROUP=5111264
LONG_REVIEW_NAME='gogun_v4_dynamic_trial_review.json'
V4_MAP_SHA='0cf4e2ec99237a365bc28bc657fafd1abb5bae59ada2d78ddc528b8cc737e492'
V4_READY=DOWNLOADS/'erp42_v4_domain0_switch_1797476893822558088/domain0_map_ready.json'
ORIGINAL_MAP_SHA='1f5a782f54297aafae5c06b6a6e3efde894bfba8eca85af89df91e64cb40a3ba'
REQUIRED_GROUPS=(LONG_GROUP,)
LIVE_SCOPE=None 
DYNAMIC_APP=H/"gogun_live_test/GoGunUbuntu/06_GoGun_Live"
ARRIVAL_RADIUS=1.0
CLEAR_SCOPE_M=4500.
MAX_INITIAL_REMAINING_M=4020.
TRACE_INTERVAL_S=3.
TRACE_LIMIT=620
START_WAIT_SEC=90.
SIGNAL_WAIT_SEC=90.
SIGNAL_STOP_RADIUS_M=1.0
SIGNAL_VERIFY_SEC=4.0
SIGNAL_VERIFY_DWELL_SEC=.3
# Stationary, simulator-only steering preparation. No ungated actuator commands.
STEER_LIMIT_RAD=math.radians(15.)
STEER_RATE_RAD_S=.25
STEER_CONVERGED_RAD=.1
STEER_GATE_AGREEMENT_RAD=.05
STEER_PREP_TIMEOUT_S=12.
STEER_PREP_MAX_DISPLACEMENT_M=.10

def prior_trial_ok(r):
    m=r.get('measurements',{})
    return (r.get('version')=='6-20kmh-speed-margin' and
            r.get('target_kmh')==20. and r.get('command_cap_kmh')==18.5 and r.get('speed_abort_kmh')==20.5 and
            r.get('motion_time_limit_s')==10. and r.get('minimum_peak_kmh')==18. and
            r.get('drive_displacement_trigger_m')==30. and r.get('total_displacement_abort_m')==45. and
            all(r.get(k) is True for k in ('trial_pass','parked_restored','hold_confirmed','official_stop_restored','pause_ack','producer_restored','original_latch_preserved')) and
            r.get('writer_exitcode')==0 and r.get('production_drive_authorized') is False and
            r.get('relay_death_brake_verified') is False and m.get('state')=='STOPPED' and m.get('reason')=='ok' and
            18.<=float(m.get('peak',0))<=20.5 and float(m.get('travel',0))>=.5 and
            .5<=float(m.get('total_displacement_m',math.inf))<=45. and
            int(m.get('drive_count',0))>0 and m.get('speed_fault_detail') is None and
            0<=float(m.get('speed',math.inf))<.05 and .9<=float(m.get('brake',-1))<=1. and
            0<=float(m.get('max_path_error_m',math.inf))<=1.)

def segment_ok(m):
    try:
        vals=[float(m[k]) for k in ('peak','travel','total_displacement_m','path_length_m','max_path_error_m','speed','brake')]
        peak,travel,disp,length,error,speed_kmh,brake=vals
        return (all(map(math.isfinite,vals)) and m['state']=='STOPPED' and m['reason']=='ok'
                and m['stop_trigger'] in ('TIME_LIMIT','DISTANCE_LIMIT','GOAL_ARRIVED','SIGNAL_WAIT_LIMIT') and 0<=peak<=MAX
                and (m['stop_trigger']!='GOAL_ARRIVED' or m.get('arrival_confirmed') is True)
                and .5<=travel<=disp<=MAX_TOTAL_DISPLACEMENT and .5<=length<=MAX_TOTAL_DISPLACEMENT
                and int(m['drive_count'])>0 and 0<=error<=1.0 and 0<=speed_kmh<.05 and .9<=brake<=1.
                and m.get('speed_fault_detail') is None)
    except (KeyError,TypeError,ValueError,OverflowError):return False

def goal_matches(mp):
    try:
        xy_ok=(mp['frame']=='map' and len(mp['goal_xy'])==2 and all(map(math.isfinite,mp['goal_xy'])) and math.dist(mp['goal_xy'],DESTINATION)<=.05)
        if not xy_ok or DYNAMIC_GOAL is None:return xy_ok
        z=float(mp['goal_z']);yaw=float(mp['goal_yaw'])
        return (math.isfinite(z) and math.isfinite(yaw) and abs(z-DYNAMIC_GOAL['z'])<=.1 and abs(math.atan2(math.sin(yaw-DYNAMIC_GOAL['yaw']),math.cos(yaw-DYNAMIC_GOAL['yaw'])))<=math.radians(1.))
    except (TypeError,KeyError,ValueError,OverflowError):return False

def route_state_name(m):
    if m is None:return 'MISSING'
    for k in ('SET','ARRIVED','UNSET','UNKNOWN','CHANGING'):
        if hasattr(m,k) and m.state==getattr(m,k):return k
    return 'INVALID'

def arrival_location_ok(mp):
    return bool(goal_matches(mp) and len(mp.get('xy',[]))==2 and all(map(math.isfinite,mp['xy'])) and math.dist(mp['xy'],DESTINATION)<=ARRIVAL_RADIUS)

def arrival_confirmed(mp, routing, stopped):
    return bool(routing=='ARRIVED' and stopped and arrival_location_ok(mp))

def prior_segment_ok(r):
    try:
        m=r['measurements']
        return (r.get('version')=='8-route-progress-segment' and r.get('target_kmh')==30. and r.get('command_cap_kmh')==27.5 and r.get('speed_abort_kmh')==30. and r.get('motion_time_limit_s')==45. and r.get('drive_displacement_trigger_m')==55. and r.get('total_displacement_abort_m')==75. and r.get('segment_pass') is True
            and all(r.get(k) is True for k in ('trial_pass','parked_restored','hold_confirmed','official_stop_restored','pause_ack','producer_restored','original_latch_preserved'))
            and r.get('writer_exitcode')==0 and r.get('production_drive_authorized') is False and r.get('relay_death_brake_verified') is False
            and segment_ok(m) and m['stop_trigger']=='DISTANCE_LIMIT' and 55.<=float(m['path_length_m'])<=75. and float(m['total_displacement_m'])<=75. and goal_matches(m['map_end']))
    except (KeyError,TypeError,ValueError,OverflowError):return False

def verified_signal_report(r):
    try:
        m=r['measurements']; events=m['signal_events']
        return bool(r['version']=='13-brake-first-signal-verification' and r['target_kmh']==30. and r['command_cap_kmh']==27.5 and r['speed_abort_kmh']==30. and r['motion_time_limit_s']==120. and r['drive_displacement_trigger_m']==180. and r['total_displacement_abort_m']==220.
            and all(r.get(k) is True for k in ('trial_pass','segment_pass','parked_restored','hold_confirmed','official_stop_restored','pause_ack','producer_restored','original_latch_preserved'))
            and not r.get('fault') and r['writer_exitcode']==0 and r['production_drive_authorized'] is False and r['relay_death_brake_verified'] is False
            and segment_ok(m) and m['stop_trigger']=='DISTANCE_LIMIT' and 180.<=float(m['path_length_m'])<=220. and float(m['total_displacement_m'])<=220.
            and goal_matches(m['map_end']) and int(m['signal_stops'])>=1 and int(m['signal_resumes'])>=1
            and any(e.get('event')=='SIGNAL_WAIT' and e.get('verification',{}).get('decision')=='CONFIRMED' for e in events)
            and any(e.get('event')=='OFFICIAL_RESTART' for e in events))
    except (KeyError,TypeError,ValueError,OverflowError,AttributeError):return False

def previous_signal_report():
    # Require real, already saved local run evidence; never manufacture a report.
    paths=sorted(H.glob('city30_autoware_commissioning_*.json'),key=lambda p:p.name,reverse=True)
    for path in paths:
        try:
            if path.is_symlink() or path.stat().st_size>10_000_000:continue
            r=json.loads(path.read_text())
            if verified_signal_report(r):return path
        except (OSError,ValueError):continue
    raise RuntimeError('successful V5 signal stop/restart and restore report missing; no handoff attempted')

def remaining_snapshot(inputs):
    m=inputs.get('remaining',2.)
    if m is None:return None
    try:
        d=float(m.remaining_distance);t=float(m.remaining_time)
        if math.isfinite(d) and math.isfinite(t) and d>=0 and t>=0:return dict(distance_m=d,time_s=t)
    except (TypeError,ValueError,AttributeError):pass
    return None

def map_position_and_goal(inputs):
    od=inputs.get('odom',.5); route=inputs.get('route')
    if od is None or route is None or not od.header.frame_id or od.header.frame_id!=route.header.frame_id:return None
    p=od.pose.pose.position;g=route.goal_pose.position
    xy=[float(p.x),float(p.y)];goal=[float(g.x),float(g.y)]
    if not all(map(math.isfinite,xy+goal)):return None
    q=route.goal_pose.orientation
    vals=[float(q.x),float(q.y),float(q.z),float(q.w)]
    norm=math.sqrt(sum(v*v for v in vals)); z=float(g.z)
    if not all(map(math.isfinite,vals+[norm,z])) or norm<1e-6:return None
    a,b,c,d=(v/norm for v in vals)
    yaw=math.atan2(2*(d*c+a*b),1-2*(b*b+c*c))
    return dict(xy=xy,goal_xy=goal,straight_line_to_goal_m=math.dist(xy,goal),frame=od.header.frame_id,goal_z=z,goal_yaw=yaw)

def traffic_factors(inputs):
    m=inputs.get('velocity_factors',.8)
    if m is None:return None
    out=[]
    for f in getattr(m,'factors',[]):
        if str(getattr(f,'behavior',''))!='traffic-signal':continue
        try:
            d=float(f.distance)
            if math.isfinite(d):out.append(dict(distance_m=round(d,3),status=int(f.status)))
        except (TypeError,ValueError,AttributeError):continue
    return out[:8]

def modes_intact(snapshot):
    return all(snapshot.get(k,{}).get('valid') is True and
               snapshot[k].get('mode')==2 and snapshot[k].get('enabled') is True and
               snapshot[k].get('transition') is False for k in ('op','gate'))

def near_stopped_signal(factors):
    # A fresh, explicitly STOPPED traffic factor at the vehicle, not merely a
    # distant upcoming signal. None means missing or stale, never permission.
    return factors is not None and any(f.get('status')==2 and
        math.isfinite(f.get('distance_m',math.inf)) and
        abs(f['distance_m'])<=SIGNAL_STOP_RADIUS_M for f in factors)

def signal_stop_evidence(snapshot, *, safe, approved, stopped, factors, cmd):
    p=snapshot.get('pause',{})
    try:
        v=float(cmd['velocity_kmh']); a=float(cmd['acceleration_ms2'])
        return bool(safe and approved and stopped and modes_intact(snapshot) and
            p.get('valid') is True and p.get('paused') is True and
            near_stopped_signal(factors) and math.isfinite(v) and math.isfinite(a) and
            0<=v<=.05 and a<=0.)
    except (TypeError,ValueError,KeyError):return False

def signal_verify_decision(snapshot, *, safe, approved, route_set, stopped, factors, cmd, elapsed, dwell):
    """A brake-only verification window is never permission to drive."""
    p=snapshot.get('pause',{})
    try:
        v=float(cmd['velocity_kmh']);a=float(cmd['acceleration_ms2'])
        valid=(safe and approved and route_set and modes_intact(snapshot) and
               p.get('valid') is True and p.get('paused') is True and
               math.isfinite(v) and math.isfinite(a) and v>=0. and
               math.isfinite(elapsed) and 0<=elapsed<SIGNAL_VERIFY_SEC)
        if not valid:return 'FAULT'
        if signal_stop_evidence(snapshot,safe=safe,approved=approved,stopped=stopped,factors=factors,cmd=cmd) and dwell>=SIGNAL_VERIFY_DWELL_SEC:return 'CONFIRMED'
        return 'BRAKE_ONLY'
    except (TypeError,ValueError,KeyError):return 'FAULT'


def gated_longitudinal(inputs):
    c=inputs.get('cmd',.5)
    if c is None:return None
    return {'velocity_kmh':float(c.longitudinal.velocity)*3.6,
            'acceleration_ms2':float(c.longitudinal.acceleration)}

def arrival_stop_candidate(snapshot, safe, approved, stopped, near_goal, cmd):
    op = snapshot.get('op', {})
    gate = snapshot.get('gate', {})
    p = snapshot.get('pause', {})
    return bool(
        safe and approved and stopped and near_goal
        and op.get('valid') is True
        and op.get('mode') == 1
        and op.get('enabled') is True
        and op.get('transition') is True
        and 0 <= op.get('age_s', 999) <= .5
        and gate.get('valid') is True
        and gate.get('mode') == 2
        and gate.get('enabled') is True
        and gate.get('transition') is False
        and p.get('valid') is True
        and p.get('after_arm') is True
        and p.get('paused') is False
        and cmd is not None
        and abs(cmd['velocity_kmh']) < .05
        and math.isfinite(cmd['acceleration_ms2'])
        and cmd['acceleration_ms2'] <= 0
    )

def target_limit_ok(v):
    # A nominal CITY30 limit can be encoded as 8.333 m/s (29.9988 km/h).
    # Permit only a small DOWNWARD rounding difference. Do not raise the
    # in-motion ceiling or the 27.5 km/h command cap.
    return math.isfinite(v) and (CAP-.01)/3.6 <= v <= CAP/3.6+1e-5

TOPICS={'cmd':'/control/command/control_cmd','ego':'/ego_vehicle_status',
 'gear':'/vehicle/status/gear_status','pause':'/control/vehicle_cmd_gate/is_paused',
 'op':'/system/operation_mode/state','gate':'/control/vehicle_cmd_gate/operation_mode',
 'mrm':'/system/fail_safe/mrm_state','emergency':'/control/command/emergency_cmd',
 'holding':'/system/emergency_holding','plan':'/planning/trajectory',
 'route':'/planning/mission_planning/route','limit':'/planning/scenario_planning/current_max_velocity',
 'motion':'/api/motion/state','odom':'/localization/kinematic_state',
 'api_mode':'/api/operation_mode/state','availability':'/system/operation_mode/availability',
 'transition_debug':'/control/autoware_operation_mode_transition_manager/debug_info',
 'velocity_factors':'/api/planning/velocity_factors','routing_state':'/api/routing/state',
 'start_requested':'/control/vehicle_cmd_gate/is_start_requested',
 'raw_control':'/control/trajectory_follower/control_cmd',
 'steer_feedback':'/vehicle/status/steering_status',
 'remaining':'/planning/mission_remaining_distance_time',
 'signal':'/perception/traffic_light_recognition/traffic_signals',
 'map_hash':'/api/autoware/get/map/info/hash'}

def require(x,msg):
    if not x: raise RuntimeError(msg)

def module_v4():
    require(V4.is_file() and hashlib.sha256(V4.read_bytes()).hexdigest()==V4_SHA,'V4 source missing/changed')
    spec=importlib.util.spec_from_file_location('city30_v4_dependency',V4)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod);return mod

def verify_converter():
    f=TOOLS/'morai_command_converter.py'
    require(f.is_file() and hashlib.sha256(f.read_text().rstrip('\n').encode()).hexdigest()==CONVERTER_SHA,'actual V5 converter differs from reviewed source')

def finite_command(v,a,s,converter):
    require(all(map(math.isfinite,(v,a,s))) and v>=0 and abs(s)<=math.radians(35),'invalid Autoware command')
    # Preserve the existing project's converter, including conservative brake on deceleration.
    d=converter(velocity_ms=v,acceleration_ms2=a,steering_rad=s,max_steering_rad=math.radians(35),max_speed_kmh=COMMAND_CAP)
    fields=('velocity','accel','brake','front_steer','rear_steer')
    require(all(math.isfinite(float(d[k])) for k in fields),'invalid converted fields')
    require((d['longl_cmd_type']==1 and tuple(d[k] for k in fields)==(0.,0.,1.,0.,0.)) or
            (d['longl_cmd_type']==2 and 0<d['velocity']<=COMMAND_CAP and d['accel']==d['brake']==d['rear_steer']==0. and abs(d['front_steer'])<=1.),'invalid converted contract')
    return d

def speed(m):return math.hypot(float(m.velocity.x),float(m.velocity.y),float(m.velocity.z))*3.6

def speed_fault(v):
    if not math.isfinite(v) or v<0: return 'invalid speed feedback'
    if v>MAX: return 'trial overspeed: %.6f km/h > %.2f km/h'%(v,MAX)
    return None

def position(m):return tuple(float(getattr(m.position,k)) for k in ('x','y','z'))

def stationary(m):return m is not None and math.isfinite(speed(m)) and speed(m)<.05 and .9<=float(m.brake)<=1.

def path_error(odom,plan):
    require(odom.header.frame_id and odom.header.frame_id==plan.header.frame_id,'odometry/trajectory frame mismatch')
    p=odom.pose.pose.position;xy=(float(p.x),float(p.y))
    pts=[(float(q.pose.position.x),float(q.pose.position.y)) for q in plan.points]
    require(len(pts)>5 and all(math.isfinite(x) for q in [xy,*pts] for x in q),'invalid path geometry')
    best=math.inf
    for a,b in zip(pts,pts[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1];norm=dx*dx+dy*dy
        t=max(0.,min(1.,((xy[0]-a[0])*dx+(xy[1]-a[1])*dy)/norm)) if norm>0 else 0.
        best=min(best,math.hypot(xy[0]-a[0]-t*dx,xy[1]-a[1]-t*dy))
    return best

def endpoint_names(n,t,sub=False):
    f=n.get_subscriptions_info_by_topic if sub else n.get_publishers_info_by_topic
    return [(e.node_namespace,e.node_name.lower()) for e in f(t)]

def trial_graph(n,owner=True):
    sim=('/', 'moraisimnode'); old=('/', 'city30_parked_single_writer')
    return (endpoint_names(n,CMD)==([('/',NAME)] if owner else []) and
            endpoint_names(n,CMD,True)==[sim] and
            sim not in endpoint_names(n,'/ctrl_cmd',True) and
            endpoint_names(n,'/ctrl_cmd')==[old] and endpoint_names(n,TOPICS['ego'])==[sim])

def pause_client():
    sys.path.insert(0,str(H/'morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto'))
    import grpc
    from morai.common import enum_pb2,type_pb2,result_pb2
    channel=grpc.insecure_channel('127.0.0.1:7789')
    grpc.channel_ready_future(channel).result(timeout=2)
    rpc=channel.unary_unary('/morai_sim_api.simulation.Simulation/Pause',request_serializer=type_pb2.Empty.SerializeToString,response_deserializer=result_pb2.Result.FromString)
    return channel,lambda:rpc(type_pb2.Empty(),timeout=1.5).status==enum_pb2.STATUS_CODE_SUCCESS

SERVICE = "/control/control_mode_request"
V5_TOPICS = ("/vehicle/status/control_mode", "/morai/city30/validated_final_cmd", "/morai/v5/candidate_ctrl_cmd")

def v5_graph(n, probe):
    nodes = sorted(n.get_node_names_and_namespaces())
    pubs = {t: endpoint_names(n,t) for t in V5_TOPICS}
    services = dict(n.get_service_names_and_types())
    servers = []
    errors = []
    # The global list also contains client-only service names in Humble.
    # Per-node SERVER enumeration and actual server availability are independent
    # checks; the probe never makes a service request.
    for name, ns in sorted(set(nodes)):
        try:
            by_node = dict(n.get_service_names_and_types_by_node(name, ns))
            if SERVICE in by_node:
                servers.append([ns, name, sorted(by_node[SERVICE])])
        except Exception as exc:
            errors.append([ns, name, type(exc).__name__])
    return {'pubs': pubs, 'v5_nodes': nodes.count((NAME,'/')),
            'mode_name_listed': SERVICE in services,
            'mode_servers': servers, 'mode_server_ready': bool(probe.service_is_ready()),
            'graph_errors': errors}


def v5_graph_empty(g):
    return (not any(g['pubs'].values()) and g['v5_nodes'] == 0
            and not g['mode_servers'] and g['mode_server_ready'] is False
            and not g['graph_errors'])


def v5_graph_expected(g):
    return (g['v5_nodes'] == 1 and g['mode_server_ready'] is True
            and g['mode_servers'] == [['/',NAME,['autoware_vehicle_msgs/srv/ControlModeCommand']]]
            and not g['graph_errors']
            and all(x == [('/',NAME)] for x in g['pubs'].values()))



def wait_v5(h, probe, producer, expected, seconds=35.):
    end=time.monotonic()+seconds; stable=None; last=None
    while time.monotonic()<end:
        h.rclpy.spin_once(h.n,timeout_sec=.05)
        g=v5_graph(h.n,probe); matches=producer.find()
        require(len(matches)<=1,'multiple parked V5 processes')
        if g!=last:
            print('V5 GRAPH:',json.dumps(g),'parked_processes:',len(matches),flush=True);last=g
        ok=(len(matches)==1 and v5_graph_expected(g)) if expected else (not matches and v5_graph_empty(g))
        if ok:
            stable=time.monotonic() if stable is None else stable
            if time.monotonic()-stable>=1.:return
        else:stable=None
    raise RuntimeError(('original V5 graph not confirmed' if expected else 'actual V5 endpoints/server not retired')+'; no duplicate producer; last='+repr(last))


class Inputs:
    def __init__(self,n,keys):
        self.n=n;self.keys=keys;self.data={};self.subs={};self.gids={}
    def discover(self):
        from rosidl_runtime_py.utilities import get_message
        from rclpy.qos import QoSProfile
        types=dict(self.n.get_topic_names_and_types())
        for k in self.keys:
            if k in self.subs:continue
            topic=TOPICS[k];eps=self.n.get_publishers_info_by_topic(topic)
            if len(eps)!=1 or len(types.get(topic,[]))!=1:continue
            q=eps[0].qos_profile;self.gids[k]=tuple(eps[0].endpoint_gid)
            self.subs[k]=self.n.create_subscription(get_message(types[topic][0]),topic,
                lambda m,k=k:self.data.update({k:(time.monotonic(),m)}),
                QoSProfile(depth=5,reliability=q.reliability,durability=q.durability))
    def get(self,k,ttl=None):
        if k not in self.data:return None
        t,m=self.data[k];eps=self.n.get_publishers_info_by_topic(TOPICS[k])
        if len(eps)!=1 or tuple(eps[0].endpoint_gid)!=self.gids[k]:return None
        return m if ttl is None or 0<=time.monotonic()-t<ttl else None
    def mode(self,mode,enabled):
        for k,ttl in [('op',None),('gate',.5)]:
            m=self.get(k,ttl)
            if m is None or m.mode!=mode or bool(m.is_autoware_control_enabled)!=enabled or m.is_in_transition:return False
        return True
    def safe(self,route_ids):
        # State-change-only pause/op/route/limit are tied to the original live endpoint;
        # periodically published safety/command/ego/plan/gear must be fresh.
        ages={'cmd':.5,'ego':.5,'gear':1.,'pause':None,'op':None,'gate':.5,'mrm':.5,'emergency':.5,'holding':.5,'plan':1.,'odom':.5,'route':None,'limit':None}
        d={k:self.get(k,ttl) for k,ttl in ages.items()}
        missing=[k for k,m in d.items() if m is None]
        if not signal_known(self.get('signal',.5)):return False,'required traffic signal missing, stale or unknown'
        if LIVE_SCOPE is not None and not live_scope_matches(self):return False,'V4 map or route identity changed'
        if missing:return False,'missing/stale/replaced:'+','.join(missing)
        try:
            from autoware_vehicle_msgs.msg import GearReport
            m=d['mrm'];e=d['ego'];l=float(d['limit'].max_velocity)
            # Same thresholds, evaluated individually to preserve the first failed condition.
            v=speed(e);err=path_error(d['odom'],d['plan']); actual=[int(s.preferred_primitive.id) for s in d['route'].segments]
            checks={'mrm_normal':m.state==m.NORMAL and m.behavior==m.NONE,
                    'emergency_clear':not d['emergency'].emergency,
                    'holding_clear':not d['holding'].is_holding,
                    'gear_drive':d['gear'].report==GearReport.DRIVE,
                    'speed':math.isfinite(v) and v<=MAX,
                    'ego_position':all(map(math.isfinite,position(e))),
                    'ego_brake':math.isfinite(float(e.brake)) and 0<=e.brake<=1,
                    'path_error':err<=1.0,'limit':0<=l<=CAP/3.6+1e-5,
                    'route':actual==route_ids,'goal':goal_matches(map_position_and_goal(self))}
            if all(checks.values()):return True,'ok'
            return False,'SAFETY PREDICATE FAILED: '+repr(dict(failed=[k for k,v in checks.items() if not v],path_error_m=err,speed_kmh=v,limit_kmh=l*3.6,mrm_state=int(m.state),mrm_behavior=int(m.behavior),emergency=bool(d['emergency'].emergency),holding=bool(d['holding'].is_holding),gear=int(d['gear'].report),route_ids=actual))
        except (ValueError,TypeError,AttributeError,OverflowError) as exc:return False,repr(exc)

def drive_gate_snapshot(inputs, armed_at=None):
    """Read only; never changes the Gate or an approval."""
    out={}
    for k,ttl in [('op',None),('gate',.5),('pause',None)]:
        m=inputs.get(k,ttl); record=inputs.data.get(k)
        age=None if record is None else round(time.monotonic()-record[0],4)
        out[k]={'valid':m is not None,'age_s':age}
        if m is not None:
            if k=='pause':out[k].update(paused=bool(m.data),after_arm=armed_at is not None and record[0]>=armed_at)
            else:out[k].update(mode=int(m.mode),enabled=bool(m.is_autoware_control_enabled),transition=bool(m.is_in_transition))
    return out


def drive_gate_clear(snapshot):
    for k in ('op','gate'):
        m=snapshot.get(k,{})
        if not (m.get('valid') is True and m.get('mode')==2 and m.get('enabled') is True and m.get('transition') is False):return False
    p=snapshot.get('pause',{})
    return p.get('valid') is True and p.get('paused') is False and p.get('after_arm') is True


def pre_go_ready(snapshot, *, approved, safe, stopped, armed):
    return bool(approved and safe and stopped and armed and drive_gate_clear(snapshot))


def steering_observation(inputs):
    """The raw follower is diagnostic only. All actuator steering comes from Gate."""
    raw=inputs.get('raw_control',.5);gated=inputs.get('cmd',.5);fb=inputs.get('steer_feedback',.5)
    def angle(m, lateral=False):
        try:
            x=float(m.lateral.steering_tire_angle if lateral else m.steering_tire_angle)
            return x if math.isfinite(x) else None
        except (AttributeError,TypeError,ValueError):return None
    a,b,c=angle(raw,True),angle(gated,True),angle(fb)
    valid=all(x is not None and abs(x)<=math.radians(35.) for x in (a,b,c))
    return dict(raw_rad=a,gate_rad=b,actual_rad=c,valid=valid,
                error_rad=abs(a-c) if valid else None,
                gate_error_rad=abs(a-b) if valid else None)


def steer_preparation(obs, *, permitted, previous_rad, dt):
    """Return a bounded Gate-derived angle; never copy ungated lateral or longitudinal commands."""
    if not permitted or not obs.get('valid'):
        return 0.,'not_permitted_or_missing'
    if obs['gate_error_rad']>STEER_GATE_AGREEMENT_RAD:
        return 0.,'gate_steering_differs_from_follower'
    target=obs['gate_rad']
    if abs(target)>STEER_LIMIT_RAD or abs(obs['actual_rad'])>STEER_LIMIT_RAD:
        return 0.,'stationary_steer_limit'
    step=STEER_RATE_RAD_S*max(0.,min(.1,dt))
    return max(-STEER_LIMIT_RAD,min(STEER_LIMIT_RAD,previous_rad+max(-step,min(step,target-previous_rad)))),'gate_steering_only'


def steering_ready(obs):
    return bool(obs.get('valid') and obs['error_rad']<STEER_CONVERGED_RAD and obs['gate_error_rad']<=STEER_GATE_AGREEMENT_RAD
                and abs(obs['gate_rad'])<=STEER_LIMIT_RAD and abs(obs['actual_rad'])<=STEER_LIMIT_RAD)


def trial_writer(pipe,route_ids,dynamic_goal):
    configure_dynamic_scope(dynamic_goal)
    n=pub=None; ros=None; channel=None; pause=None; state='BOOT'; last_parent=time.monotonic()
    fault=None; approved=False; armed=False; go=False; peak=0.; drive_count=0; max_path_error=0.; origin=None; start=None; stop_since=None; stop_samples=0; last_stop_rx=None; last_beat=0.; last_pub=0.; travelled=0.
    armed_at=None; clear_since=None; hold_ack=0; fault_gate=None; total_displacement=0.; speed_fault_detail=None; last_command=None
    prep_origin=None;prep_since=None;prep_bad_since=None;prep_rad=0.;prep_last=time.monotonic();prep_status={};prep_displacement=0.
    path_length=0.; last_pos=None; last_pos_rx=None; stop_trigger=None; trace=[]; trace_at=-math.inf; map_start=None; map_end=None; brake_count=0
    resume_pending=False; signal_wait_at=None; signal_stops=0; signal_resumes=0; signal_events=[]
    arrival_stop_pending=None
    verify_at=None; verify_since=None; verify_rx=None; verify_detail=None
    try:
        pipe.send(dict(state='BOOT'));v4=module_v4(); latch,original=v4.check_environment();channel,pause=pause_client()
        verify_converter();sys.path.insert(0,str(TOOLS));from morai_command_converter import build_morai_command
        import rclpy as ros
        from rclpy.node import Node
        from morai_ros2_msgs.msg import CtrlCmd
        from autoware_vehicle_msgs.msg import ControlModeReport
        from autoware_vehicle_msgs.srv import ControlModeCommand
        ros.init(args=[]);n=Node(NAME);inputs=Inputs(n,[k for k in TOPICS if k not in ('api_mode','availability','transition_debug','remaining')])
        mode_pub=n.create_publisher(ControlModeReport,'/vehicle/status/control_mode',10)
        def mode_request(req,res):
            nonlocal approved,fault
            res.success=False
            if req.mode==ControlModeCommand.Request.MANUAL:
                approved=False
                res.success=stationary(inputs.get('ego',.5));return res
            if req.mode==ControlModeCommand.Request.AUTONOMOUS:
                ok,_=inputs.safe(route_ids);p=inputs.get('pause')
                approved=bool(armed and not fault and not go and ok and p is not None and p.data and stationary(inputs.get('ego',.5)) and trial_graph(n) and time.monotonic()-last_parent<HEARTBEAT)
                res.success=approved
            return res
        srv=n.create_service(ControlModeCommand,'/control/control_mode_request',mode_request)
        deadline=time.monotonic()+12
        while time.monotonic()<deadline:
            ros.spin_once(n,timeout_sec=.03);inputs.discover()
            if time.monotonic()-last_beat>=.2:pipe.send(dict(state='DISCOVERY'));last_beat=time.monotonic()
            if trial_graph(n,False) and inputs.get('ego',.5) is not None:break
            if pipe.poll():
                msg=pipe.recv();last_parent=time.monotonic();require(msg=='HEARTBEAT','unexpected setup input')
        else:raise RuntimeError('test graph not exclusive or ego missing')
        pub=n.create_publisher(CtrlCmd,CMD,10)
        def brake(steer_rad=0.):
            require(math.isfinite(steer_rad) and abs(steer_rad)<=STEER_LIMIT_RAD,'invalid stationary steering')
            m=CtrlCmd();m.header.stamp=n.get_clock().now().to_msg();m.longl_cmd_type=1
            m.accel=0.;m.acceleration=0.;m.velocity=0.;m.brake=1.;m.rear_steer=0.
            # Same verified sign/35-degree normalization as the existing converter.
            m.front_steer=-steer_rad/math.radians(35.);pub.publish(m)
        deadline=time.monotonic()+3
        while not trial_graph(n) and time.monotonic()<deadline:
            ros.spin_once(n,timeout_sec=.03)
            if time.monotonic()-last_beat>=.2:pipe.send(dict(state='DISCOVERY'));last_beat=time.monotonic()
            if pipe.poll():
                msg=pipe.recv();last_parent=time.monotonic();require(msg=='HEARTBEAT','unexpected setup input')
        require(trial_graph(n),'test graph discovery failed')
        state='PARKED';ready_since=None
        while True:
            ros.spin_once(n,timeout_sec=.01);now=time.monotonic();inputs.discover()
            while pipe.poll():
                msg=pipe.recv();last_parent=now
                if msg=='ARM':
                    require(state=='READY' and not fault,'ARM before ready');armed=True;state='ARMED';armed_at=now;clear_since=None;prep_origin=position(inputs.get('ego',.5));prep_since=None;prep_bad_since=None;prep_rad=0.
                elif msg=='GO':
                    snapshot=drive_gate_snapshot(inputs,armed_at);safe_now,_=inputs.safe(route_ids)
                    require(not fault and not go and state=='ARMED' and clear_since is not None and now-clear_since>=.2 and prep_status.get('permitted') is True and steering_ready(steering_observation(inputs)) and pre_go_ready(snapshot,approved=approved,safe=safe_now,stopped=stationary(inputs.get('ego',.5)),armed=armed),'GO denied: writer has no stable independent mode/Gate confirmation: '+repr(snapshot))
                    require(route_state_name(inputs.get('routing_state'))=='SET' and goal_matches(map_position_and_goal(inputs)),'route invalid at GO')
                    if resume_pending:
                        require(start is not None and now-start<MOTION_SEC and path_length<MAX_TRAVEL and travelled<MAX_TRAVEL,'segment budget exhausted before restart')
                        require(inputs.get('velocity_factors',.8) is not None and not near_stopped_signal(traffic_factors(inputs)),'signal stop still active or factor missing')
                        signal_resumes+=1;signal_events.append({'event':'OFFICIAL_RESTART','elapsed_s':round(now-start,3),'path_length_m':path_length})
                    else:
                        require(origin is None,'duplicate initial GO');start=now;origin=position(inputs.get('ego',.5));last_pos=origin;last_pos_rx=inputs.data['ego'][0];map_start=map_position_and_goal(inputs)
                    go=True;resume_pending=False;signal_wait_at=None;state='DRIVE'
                elif msg=='END_SIGNAL_WAIT':
                    safe_now,_=inputs.safe(route_ids)
                    require(state=='ARMED' and signal_stop_evidence(drive_gate_snapshot(inputs,armed_at),safe=safe_now,approved=approved,stopped=stationary(inputs.get('ego',.5)),factors=traffic_factors(inputs),cmd=gated_longitudinal(inputs)),'normal signal wait not independently confirmed')
                    stop_trigger='SIGNAL_WAIT_LIMIT';armed=False;go=False;approved=False;state='STOPPING';stop_since=None;stop_samples=0;last_stop_rx=None
                    signal_events.append({'event':'SIGNAL_WAIT_LIMIT','path_length_m':path_length})
                elif msg=='HOLD':
                    armed=False;go=False;approved=False;state='STOPPING';stop_since=None;stop_samples=0;last_stop_rx=None;hold_ack+=1;clear_since=None
                elif msg=='EXIT':
                    require(state=='STOPPED','EXIT without stop');return
                elif msg!='HEARTBEAT':raise RuntimeError('unknown parent instruction')
            ok,reason=inputs.safe(route_ids);ego=inputs.get('ego',.5)
            if now-last_parent>=HEARTBEAT:raise RuntimeError('parent heartbeat lost')
            require(latch.read_bytes()==original,'project latch changed')
            require(trial_graph(n),'trial actuator graph changed')
            # A speed-envelope fault revokes motion immediately, but retains the
            # sole publisher to brake and confirm a stop before normal teardown.
            if ego is not None:
                measured=speed(ego)
                if math.isfinite(measured):peak=max(peak,measured)
                problem=speed_fault(measured)
                if problem:
                    if speed_fault_detail is None:
                        speed_fault_detail={'reason':problem,'speed_kmh':measured if math.isfinite(measured) else None,'last_command':last_command,'state':state}
                        print('SPEED SAFETY STOP:',json.dumps(speed_fault_detail),flush=True)
                    fault=fault or problem
                    armed=False;go=False;approved=False
                    if state!='STOPPING':
                        state='STOPPING';stop_since=None;stop_samples=0;last_stop_rx=None
                    brake()
                    if not math.isfinite(measured) or measured<0:
                        raise RuntimeError(problem)
            if state=='PARKED':
                if stationary(ego):
                    ready_since=now if ready_since is None else ready_since
                    if now-ready_since>=.5:state='BRAKE_READY'
                else:ready_since=None
            if state=='BRAKE_READY' and ok and inputs.mode(1,False) and bool(inputs.get('pause').data):state='READY'
            if state=='READY' and not ok:state='BRAKE_READY'
            if state in ('BRAKE_READY','READY','ARMED') and not stationary(ego):
                fault='movement or brake loss before GO';armed=False;approved=False;go=False;state='STOPPING'
            if state in ('ARMED','DRIVE','SIGNAL_VERIFY') and not ok:
                fault=reason;print('MOTION SAFETY STOP:',reason,flush=True);armed=False;approved=False;go=False;state='STOPPING'
            snapshot=drive_gate_snapshot(inputs,armed_at)
            if state=='ARMED' and resume_pending and (not approved or not modes_intact(snapshot) or route_state_name(inputs.get('routing_state'))!='SET'):
                fault='official mode or route lost during signal wait';armed=False;approved=False;go=False;state='STOPPING'
            obs=steering_observation(inputs) if state=='ARMED' else {}
            if state=='ARMED' and ego is not None and prep_origin is not None:
                prep_displacement=max(prep_displacement,math.dist(prep_origin,position(ego)))
                if prep_displacement>STEER_PREP_MAX_DISPLACEMENT_M:
                    fault='movement during stationary steering preparation';armed=False;approved=False;go=False;state='STOPPING'
            permitted=(state=='ARMED' and armed and approved and not fault and ok and stationary(ego)
                       and inputs.mode(2,True) and route_state_name(inputs.get('routing_state'))=='SET'
                       and prep_displacement<=STEER_PREP_MAX_DISPLACEMENT_M
                       and ego is not None and math.isfinite(float(ego.accel)) and abs(float(ego.accel))<=.01)
            if state=='ARMED' and approved:
                prep_rad,prep_reason=steer_preparation(obs,permitted=permitted,previous_rad=prep_rad,dt=now-prep_last)
                prep_status={**obs,'reason':prep_reason,'permitted':permitted,'command_rad':prep_rad,'displacement_m':prep_displacement,'converged':steering_ready(obs)}
                if not steering_ready(obs):
                    prep_bad_since=now if prep_bad_since is None else prep_bad_since
                    if now-prep_bad_since>=STEER_PREP_TIMEOUT_S:
                        fault='stationary steering did not converge: '+repr(prep_status);armed=False;approved=False;go=False;state='STOPPING';prep_rad=0.
                else:prep_bad_since=None
            else:prep_rad=0.
            prep_last=now
            if state=='ARMED' and not fault and permitted and steering_ready(obs) and pre_go_ready(snapshot,approved=approved,safe=ok,stopped=stationary(ego),armed=armed):
                if clear_since is None:clear_since=now
            else:clear_since=None
            if origin is not None and ego is not None:
                total_displacement=max(total_displacement,math.dist(origin,position(ego)))
                rx=inputs.data['ego'][0]
                if rx!=last_pos_rx:
                    pos=position(ego);path_length+=math.dist(last_pos,pos);last_pos=pos;last_pos_rx=rx
                peak=max(peak,speed(ego))
                require(total_displacement<=MAX_TOTAL_DISPLACEMENT and path_length<=MAX_TOTAL_DISPLACEMENT,'total movement envelope exceeded')
                mp_now=map_position_and_goal(inputs)
                if mp_now is not None:map_end=mp_now
                if now-trace_at>=TRACE_INTERVAL_S and len(trace)<TRACE_LIMIT:
                    trace_at=now
                    trace.append(dict(t_s=round(now-start,2),state=state,speed_kmh=round(speed(ego),4),path_length_m=round(path_length,3),map=mp_now,last_command=last_command,traffic_factors=traffic_factors(inputs),routing_state=route_state_name(inputs.get('routing_state'))))
            if state=='DRIVE':
                require(ego is not None,'ego lost')
                travelled=max(travelled,math.dist(origin,position(ego)));peak=max(peak,speed(ego));max_path_error=max(max_path_error,path_error(inputs.get('odom',.5),inputs.get('plan',1.)))
                p=inputs.get('pause')
                routing=route_state_name(inputs.get('routing_state'))
                if routing=='ARRIVED' and arrival_location_ok(map_position_and_goal(inputs)):
                    stop_trigger='GOAL_ARRIVED';go=False;armed=False;approved=False;state='STOPPING'
                elif routing!='SET':
                    fault='route state invalid or arrival outside goal zone: '+routing;go=False;armed=False;approved=False;state='STOPPING'
                elif not drive_gate_clear(snapshot) or not approved:
                    # Gate pause and physical stop/velocity-factor callbacks are asynchronous.
                    # Immediately remove longitudinal drive; do not classify on one sample.
                    decision=signal_verify_decision(snapshot,safe=ok,approved=approved,route_set=routing=='SET',stopped=stationary(ego),factors=traffic_factors(inputs),cmd=gated_longitudinal(inputs),elapsed=0.,dwell=0.)
                    if decision=='BRAKE_ONLY':
                        go=False;armed=False;state='SIGNAL_VERIFY';clear_since=None
                        verify_at=now;verify_since=None;verify_rx=None;verify_detail=None
                        brake();last_pub=now
                        signal_events.append({'event':'SIGNAL_VERIFY_BEGIN','elapsed_s':round(now-start,3),'path_length_m':path_length,'speed_kmh':speed(ego),'brake':float(ego.brake),'factors':traffic_factors(inputs),'cmd':gated_longitudinal(inputs)})
                        print('SIGNAL VERIFY | FULL BRAKE | NO DRIVE',flush=True)
                    else:
                        fault_gate=snapshot
                        if arrival_stop_candidate(
                            snapshot, ok, approved, stationary(ego),
                            arrival_location_ok(map_position_and_goal(inputs)),
                            gated_longitudinal(inputs)
                        ) and inputs.get('routing_state') is not None:
                            arrival_stop_pending=(
                                now, inputs.data['routing_state'][0]
                            )
                            print('ARRIVAL STOP VERIFY | FULL BRAKE',flush=True)
                        else:
                            fault='official drive mode/gate lost'
                        go=False;armed=False;approved=False;state='STOPPING'
                        brake();last_pub=now
                elif now-start>=MOTION_SEC or travelled>=MAX_TRAVEL or path_length>=MAX_TRAVEL:
                    stop_trigger='DISTANCE_LIMIT' if max(travelled,path_length)>=MAX_TRAVEL else 'TIME_LIMIT'
                    go=False;armed=False;approved=False;state='STOPPING'
            if state=='SIGNAL_VERIFY':
                # No GO accepted in this state, no acceleration, full brake only.
                if ego is not None:
                    travelled=max(travelled,math.dist(origin,position(ego)))
                factors=traffic_factors(inputs);cmd=gated_longitudinal(inputs)
                stopped=stationary(ego)
                evidence=signal_stop_evidence(snapshot,safe=ok,approved=approved,stopped=stopped,factors=factors,cmd=cmd)
                if evidence:
                    rx=inputs.data['ego'][0]
                    if rx!=verify_rx:
                        verify_since=rx if verify_since is None else verify_since
                        verify_rx=rx
                else:verify_since=None;verify_rx=None
                dwell=0. if verify_since is None else max(0.,verify_rx-verify_since)
                decision=signal_verify_decision(snapshot,safe=ok,approved=approved,route_set=route_state_name(inputs.get('routing_state'))=='SET',stopped=stopped,factors=factors,cmd=cmd,elapsed=now-verify_at,dwell=dwell)
                verify_detail={'elapsed_s':round(now-verify_at,3),'decision':decision,'stationary':stopped,'dwell_s':round(dwell,3),'speed_kmh':None if ego is None else speed(ego),'brake':None if ego is None else float(ego.brake),'factors':factors,'cmd':cmd,'gate':snapshot}
                if decision=='CONFIRMED':
                    state='ARMED';armed=True;armed_at=now;clear_since=None
                    prep_origin=position(ego);prep_displacement=0.;prep_bad_since=None;prep_rad=0.;prep_last=now
                    resume_pending=True;signal_wait_at=verify_at;signal_stops+=1
                    signal_events.append({'event':'SIGNAL_WAIT','elapsed_s':round(now-start,3),'path_length_m':path_length,'verification':verify_detail})
                    print('NORMAL SIGNAL WAIT CONFIRMED | SIMULATION NOT PAUSED',flush=True)
                elif decision=='FAULT':
                    fault_gate=snapshot;fault='signal stop not confirmed or safety/mode lost';go=False;armed=False;approved=False;state='STOPPING'
                    signal_events.append({'event':'SIGNAL_VERIFY_FAILED','verification':verify_detail})
            if state=='ARMED' and resume_pending and (now-start>=MOTION_SEC or now-signal_wait_at>=SIGNAL_WAIT_SEC or path_length>=MAX_TRAVEL or travelled>=MAX_TRAVEL):
                stop_trigger='SIGNAL_WAIT_LIMIT' if signal_stop_evidence(snapshot,safe=ok,approved=approved,stopped=stationary(ego),factors=traffic_factors(inputs),cmd=gated_longitudinal(inputs)) else ('DISTANCE_LIMIT' if max(path_length,travelled)>=MAX_TRAVEL else 'TIME_LIMIT')
                armed=False;approved=False;go=False;state='STOPPING';stop_since=None;stop_samples=0;last_stop_rx=None
            if state=='STOPPING':
                if arrival_stop_pending is not None:
                    verify_start, previous_rx = arrival_stop_pending
                    route_msg = inputs.get('routing_state')
                    op = snapshot.get('op',{})
                    gate = snapshot.get('gate',{})
                    pause_state = snapshot.get('pause',{})
                    consistent = (
                        ok and not fault and stationary(ego)
                        and arrival_location_ok(map_position_and_goal(inputs))
                        and op.get('valid') is True
                        and op.get('mode') == 1
                        and gate.get('valid') is True
                        and gate.get('mode') in (1,2)
                        and pause_state.get('valid') is True
                        and route_msg is not None
                    )

                    if not consistent or now-verify_start > 2.0:
                        fault='arrival STOP transition not verified'
                        arrival_stop_pending=None
                    elif (
                        route_state_name(route_msg)=='ARRIVED'
                        and inputs.data['routing_state'][0] > previous_rx
                    ):
                        stop_trigger='GOAL_ARRIVED'
                        arrival_stop_pending=None
                        print('ARRIVAL STOP TRANSITION VERIFIED',flush=True)

                if stationary(ego):
                    rx=inputs.data['ego'][0]
                    if rx!=last_stop_rx:
                        last_stop_rx=rx;stop_samples+=1;stop_since=rx if stop_since is None else stop_since
                    if stop_samples>=3 and rx-stop_since>=.5 and arrival_stop_pending is None:state='STOPPED'
                else:stop_since=None;stop_samples=0;last_stop_rx=None
            if now-last_pub>=.04:
                if state=='DRIVE' and go and approved:
                    c=inputs.get('cmd',.5);require(c is not None,'gated command missing')
                    d=finite_command(float(c.longitudinal.velocity),float(c.longitudinal.acceleration),float(c.lateral.steering_tire_angle),build_morai_command)
                    m=CtrlCmd();m.header.stamp=n.get_clock().now().to_msg()
                    for k,v in d.items():setattr(m,k,v)
                    pub.publish(m)
                    last_command={'type':int(d['longl_cmd_type']),'velocity_kmh':float(d['velocity']),'autoware_velocity_ms':float(c.longitudinal.velocity),'autoware_acceleration_ms2':float(c.longitudinal.acceleration)}
                    if d['longl_cmd_type']==2:drive_count+=1
                    else:brake_count+=1
                else:brake(prep_rad if permitted and state=='ARMED' and not fault else 0.)
                m=ControlModeReport();m.stamp=n.get_clock().now().to_msg();m.mode=ControlModeReport.AUTONOMOUS if approved else (ControlModeReport.MANUAL if stationary(ego) else ControlModeReport.NOT_READY);mode_pub.publish(m);last_pub=now
            if now-last_beat>=.1:
                pipe.send(dict(state=state,reason=fault or reason,peak=peak,travel=travelled,total_displacement_m=total_displacement,drive_count=drive_count,max_path_error_m=max_path_error,speed=None if ego is None else speed(ego),brake=None if ego is None else float(ego.brake),approved=approved,writer_go_ready=state=='ARMED' and clear_since is not None and now-clear_since>=.2,gate_snapshot=snapshot,fault_gate_snapshot=fault_gate,hold_ack=hold_ack,steering_preparation=prep_status,speed_fault_detail=speed_fault_detail,last_command=last_command,path_length_m=path_length,stop_trigger=stop_trigger,brake_command_count=brake_count,map_start=map_start,map_end=map_end,routing_state=route_state_name(inputs.get('routing_state')),arrival_confirmed=arrival_confirmed(map_position_and_goal(inputs),route_state_name(inputs.get('routing_state')),stationary(ego)),resume_pending=resume_pending,signal_wait_at=signal_wait_at,signal_stops=signal_stops,signal_resumes=signal_resumes,signal_events=signal_events,signal_verification=verify_detail,trace=trace if state=='STOPPED' else []));last_beat=now
    except BaseException as exc:
        fault=repr(exc)
        try:pipe.send(dict(state='FAULT',reason=fault,peak=peak,travel=travelled,drive_count=drive_count,fault_gate_snapshot=fault_gate,speed_fault_detail=speed_fault_detail,last_command=last_command))
        except Exception:pass
        # Keep existing single test publisher braking before Pause where possible.
        if n is not None and pub is not None:
            try:
                until=time.monotonic()+1.5
                while time.monotonic()<until and trial_graph(n):
                    brake();ros.spin_once(n,timeout_sec=.02)
                    if stationary(inputs.get('ego',.5)):break
            except Exception:pass
        if pause is not None:
            try:pause()
            except Exception:pass
        raise
    finally:
        if n is not None:n.destroy_node()
        if ros is not None:ros.try_shutdown()
        if channel is not None:channel.close()
        pipe.close()

class Producer:
    def __init__(self,v4):self.v4=v4;self.saved=None;self.retired=False
    def find(self):
        out=[]
        for p in Path('/proc').iterdir():
            if not p.name.isdigit():continue
            try:
                if p.stat().st_uid!=os.getuid():continue
                a=[os.fsdecode(x) for x in (p/'cmdline').read_bytes().split(b'\0') if x]
                if a and str(OLD) in a[1:] and Path(a[0]).name.startswith('python'):out.append((p,a))
            except OSError:pass
        return out
    def retire(self):
        matches=self.find();require(len(matches)==1,'original producer not unique')
        p,a=matches[0];pid=int(p.name);token=self.v4.Handoff.token(pid)
        require(token is not None,'original producer absent')
        env=dict(os.fsdecode(x).split('=',1) for x in (p/'environ').read_bytes().split(b'\0') if b'=' in x)
        self.saved=(pid,token,a,env,os.readlink(p/'cwd'))
        require(self.v4.Handoff.token(pid)==token,'producer identity changed')
        os.kill(pid,signal.SIGINT);self.retired=True
        deadline=time.monotonic()+8
        while self.v4.Handoff.token(pid)==token and time.monotonic()<deadline:time.sleep(.05)
        require(self.v4.Handoff.token(pid)!=token,'original producer did not exit; do not start duplicate')
    def restore(self):
        if not self.retired:return True
        if self.find():return len(self.find())==1
        pid,token,a,env,cwd=self.saved
        require(self.v4.Handoff.token(pid)!=token,'original producer still alive')
        log=H/'morai_ws/state/city30_autoware_commissioning_restore.log'
        with log.open('a') as f:p=subprocess.Popen(a,env=env,cwd=cwd,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        time.sleep(.5);return p.poll() is None

class Supervisor:
    def __init__(self,h,pipe,proc):
        self.h=h;self.n=h.n;self.pipe=pipe;self.proc=proc;self.last=None;self.hb=time.monotonic();self.sent=0.;self.inputs=Inputs(self.n,['op','gate','pause','motion','ego','api_mode','availability','transition_debug','start_requested','cmd','velocity_factors','remaining']);self.active=True;self.cleanup=False
    def poll(self):
        self.h.rclpy.spin_once(self.n,timeout_sec=.01);self.inputs.discover();now=time.monotonic()
        while self.pipe.poll():
            self.last=self.pipe.recv();self.hb=now
            if self.last.get('state')=='FAULT':raise RuntimeError(self.last['reason'])
        require(self.proc.is_alive() and now-self.hb<(3. if self.last is None or self.last.get('state') in ('BOOT','DISCOVERY') else .6),'test writer heartbeat/process lost')
        if now-self.sent>=.08:self.pipe.send('HEARTBEAT');self.sent=now
    def wait(self,fn,seconds,label):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            self.poll()
            if fn():return
            if not self.cleanup and self.last is not None and self.last.get('state')=='STOPPED' and self.last.get('reason') not in (None,'ok'):
                raise RuntimeError(label+': '+str(self.last.get('reason')))
        raise RuntimeError(label+' timed out; last='+repr(self.last))
    def service(self,name,seconds=5.):
        from rosidl_runtime_py.utilities import get_service
        types=dict(self.n.get_service_names_and_types());require(len(types.get(name,[]))==1,'missing/ambiguous service '+name)
        cls=get_service(types[name][0]);c=self.n.create_client(cls,name)
        try:
            self.wait(c.service_is_ready,3.,name+' ready');future=c.call_async(cls.Request());self.wait(future.done,seconds,name)
            r=future.result();require(r is not None,'service no response '+name)
            if hasattr(r,'status'):require(r.status.success,name+' rejected: '+str(r.status))
            if hasattr(r,'success'):require(r.success,name+' rejected')
            print('OFFICIAL SERVICE PASS:',name,flush=True)
        finally:self.n.destroy_client(c)
    def state(self,s):return self.last is not None and self.last.get('state')==s
    def mode(self,mode,enabled):
        api=self.inputs.get('api_mode');return self.inputs.mode(mode,enabled) and api is not None and api.mode==mode and bool(api.is_autoware_control_enabled)==enabled and not api.is_in_transition
    def ready(self,mode):
        p=self.inputs.get('pause');a=self.inputs.get('availability',1.);d=self.inputs.get('transition_debug',1.)
        return self.mode(mode,False) and p is not None and p.data and stationary(self.inputs.get('ego',.5)) and a is not None and a.autonomous and d is not None and d.is_all_ok and all(self.inputs.get(k) is not None and self.inputs.get(k).is_autonomous_mode_available for k in ('op','gate','api_mode'))

def official_start_ready(m, p, stopped, armed, mode_ok, approved):
    # Never synthesize STARTING, unpause the Gate, or accept a stop-state request.
    return bool(m is not None and m.state==m.STARTING and p is not None and p.data
                and stopped and armed and mode_ok and approved)


def fresh_start_request(epoch, motion_rx, request_rx, requested, factors):
    return bool(motion_rx>=epoch and request_rx>=epoch and requested is True and
                factors is not None and not near_stopped_signal(factors))


def start_wait_snapshot(inputs):
    m=inputs.get('motion');p=inputs.get('pause');r=inputs.get('start_requested');c=inputs.get('cmd',.5)
    motion='MISSING_OR_ENDPOINT_CHANGED'
    if m is not None:
        motion=next((k for k in ('UNKNOWN','STOPPED','STARTING','MOVING') if hasattr(m,k) and m.state==getattr(m,k)),str(m.state))
    requested=None if r is None or not hasattr(r,'data') else bool(r.data)
    cmd=None
    if c is not None:
        v=float(c.longitudinal.velocity)*3.6;a=float(c.longitudinal.acceleration)
        if math.isfinite(v) and math.isfinite(a):cmd={'velocity_kmh':round(v,3),'acceleration_ms2':round(a,3)}
    return {'motion_state':motion,'gate_paused':None if p is None else bool(p.data),
            'start_requested':requested,'gated_command':cmd,'traffic_factors':traffic_factors(inputs)}


def ensure_original_stop(h):
    """Stop-only official requests while original parked writer is still connected."""
    from rosidl_runtime_py.utilities import get_service
    inputs=Inputs(h.n,['op','gate','pause','api_mode'])
    def spin():
        h.rclpy.spin_once(h.n,timeout_sec=.05);inputs.discover()
    def wait(fn,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            spin()
            if fn():return True
        return False
    def stopped_mode():
        api=inputs.get('api_mode');p=inputs.get('pause')
        return (inputs.mode(1,False) and api is not None and api.mode==1 and not api.is_autoware_control_enabled and not api.is_in_transition and p is not None and bool(p.data))
    if not wait(stopped_mode,3.):
        print('RESTORING OFFICIAL STOP BEFORE HANDOFF',flush=True)
        for name in ('/control/vehicle_cmd_gate/set_pause','/api/operation_mode/disable_autoware_control','/api/operation_mode/change_to_stop'):
            types=dict(h.n.get_service_names_and_types());require(len(types.get(name,[]))==1,'missing/ambiguous stop service '+name)
            cls=get_service(types[name][0]);client=h.n.create_client(cls,name)
            try:
                require(wait(client.service_is_ready,3.),'stop service unavailable '+name)
                req=cls.Request()
                if name.endswith('/set_pause'):
                    key=next(k for k in ('pause','data') if k in req.get_fields_and_field_types());setattr(req,key,True)
                future=client.call_async(req);require(wait(future.done,5.),'stop service timeout '+name)
                r=future.result();require(r is not None,'stop response missing '+name)
                if hasattr(r,'status'):require(r.status.success,'stop request rejected '+name)
                if hasattr(r,'success'):require(r.success,'stop request rejected '+name)
            finally:h.n.destroy_client(client)
        require(wait(stopped_mode,6.),'official stop not confirmed; no handoff')
    require(h.wait_parked(3),'original parked feedback not confirmed after stop request')
    for sub in inputs.subs.values():h.n.destroy_subscription(sub)
    print('ORIGINAL OFFICIAL STOP CONFIRMED',flush=True)

def validate_dynamic_review(review, attempt, release):
    require(review.get('review_only') is True and review.get('approved_for_motion') is False and review.get('production_drive_authorized') is False,'expected read-only review, not a drive approval')
    require(all(review.get(k) is True for k in ('manual_route_review_required','within_original_scope','contiguous_original_segment','goal_matched','gate_paused','vehicle_stationary')) and review.get('route_state')=='SET','route review conditions incomplete')
    result=attempt['result'];goal=result['goal'];ids=review['actual_route_ids'];approved=release['main_route_ids']
    require(result.get('success') is True and result.get('code')==0 and result.get('auto_departure') is False,'web route was not accepted in parked mode')
    require(attempt.get('target_id')==review.get('web_target_id')==goal.get('id') and goal==review.get('web_goal'),'web request changed; repeat read-only route review')
    require(goal.get('frame_id')=='map' and all(math.isfinite(float(goal[k])) for k in ('x','y','z','yaw')),'invalid map goal')
    require(isinstance(ids,list) and ids and all(type(i) is int for i in ids) and review.get('new_route_count')==len(ids) and not review.get('outside_original_scope'),'invalid reviewed route IDs')
    require(isinstance(approved,list) and any(approved[i:i+len(ids)]==ids for i in range(len(approved))),'route not a contiguous subset of original reviewed route')
    require(ids[-1]==goal.get('lanelet_id'),'goal lanelet mismatch')
    remaining=float(review['remaining']['distance_m'])
    require(math.isfinite(remaining) and 0<remaining<=170.,'this staged trial requires remaining route <=170 m')
    return dict(goal),list(ids)


def configure_dynamic_scope(goal):
    global DESTINATION,DYNAMIC_GOAL,MAX_INITIAL_REMAINING_M,MAX_TRAVEL,MAX_TOTAL_DISPLACEMENT,MOTION_SEC,REQUIRED_GROUPS,LIVE_SCOPE
    LIVE_SCOPE=goal.get("_v4_scope")
    REQUIRED_GROUPS=tuple(LIVE_SCOPE["groups"]) if LIVE_SCOPE is not None else (LONG_GROUP,)
    DYNAMIC_GOAL={k:float(goal[k]) for k in ('x','y','z','yaw')}
    DESTINATION=(DYNAMIC_GOAL['x'],DYNAMIC_GOAL['y'])
    MAX_INITIAL_REMAINING_M=170.
    MAX_TRAVEL=180.
    MAX_TOTAL_DISPLACEMENT=220.
    MOTION_SEC=180.


def signal_known(msg):
    if not REQUIRED_GROUPS:return True
    if msg is None:return False
    try:
        for gid in REQUIRED_GROUPS:
            groups=[g for g in msg.traffic_light_groups if int(g.traffic_light_group_id)==gid]
            if len(groups)!=1 or not groups[0].elements or not all(
                e.color!=e.UNKNOWN and e.shape!=e.UNKNOWN and e.status!=e.UNKNOWN and
                math.isfinite(float(e.confidence)) and 0<float(e.confidence)<=1
                for e in groups[0].elements):return False
        return True
    except (AttributeError,TypeError,ValueError):return False


def route_identity(route):
    return [str(getattr(route,'uuid',None)),str(route.header.frame_id),
            [[int(seg.preferred_primitive.id),[int(p.id) for p in seg.primitives]] for seg in route.segments]]


def live_scope_matches(inputs):
    if LIVE_SCOPE is None:return False
    try:
        h=inputs.get('map_hash');route=inputs.get('route')
        return (h is not None and str(h.lanelet)==V4_MAP_SHA and route is not None and
                route_identity(route)==LIVE_SCOPE['route_identity'] and
                goal_matches(map_position_and_goal(inputs)))
    except (AttributeError,TypeError,ValueError,KeyError):return False


def strict_long_request(attempt,release,target):
    result=attempt['result'];goal=result['goal']
    require(attempt.get('target_id')==LONG_TARGET and attempt.get('reverse') is False and goal==target,'select target 6395 in original webapp, forward direction')
    require(result.get('success') is True and result.get('code')==0 and result.get('auto_departure') is False and result.get('live_route_matched') is True,'fresh accepted web route required')
    require(result.get('actual_route_ids')==LONG_ROUTE,'route not in first long-distance test scope')
    require(any(release['main_route_ids'][i:i+len(LONG_ROUTE)]==LONG_ROUTE for i in range(len(release['main_route_ids']))),'historical route scope mismatch')
    d=float(result['remaining_distance_m']);require(math.isfinite(d) and 60<d<=170,'first long-distance route must be >60 and <=170m')
    return goal


def file_sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate_v4_scope(ids,goal,release,rels,native,mapping,bridge):
    approved=release['main_route_ids']
    require(ids and len(set(ids))==len(ids) and any(approved[j:j+len(ids)]==ids for j in range(len(approved))),
            'Selected route includes newly enabled/unreviewed lanes or is not an original contiguous corridor; select another normal road. V4 expansion motion not yet released.')
    require(ids[-1]==goal['lanelet_id'],'Goal lanelet differs')
    def tags(e):return {t.get('k'):t.get('v') for t in e.findall('tag')}
    groups=set();movements=[]
    for j,lid in enumerate(ids):
        e=rels[lid];t=tags(e)
        require(t.get('participant:vehicle')=='yes' and t.get('speed_limit')=='30 km/h','Route outside CITY30 scope')
        for m in e.findall('member'):
            if m.get('role')!='regulatory_element':continue
            gid=int(m.get('ref'));kind=tags(rels[gid]).get('subtype')
            require(kind=='traffic_light' and gid in bridge and gid!=5111225 and gid in mapping,'Unsupported/scope-sensitive regulation: '+str(gid))
            require(j+1<len(ids),'Stopping on a regulated approach is excluded')
            row=mapping[gid];next_src=tags(rels[ids[j+1]]).get('source_link');movement=row.get('successor_movements',{}).get(next_src)
            require(row.get('approach_link')==t.get('source_link') and int(row.get('lanelet_id'))==lid and movement in ('straight','right_unprotected'),'Signal movement not covered by this trial: '+str(gid))
            groups.add(gid);movements.append(dict(group=gid,morai_id=row.get('morai_signal_id'),movement=movement,source_verified=row.get('verified') is True))
    end=rels[ids[-1]];t=tags(end);n=native.get(t.get('source_link'))
    require(n is not None and n.get('related_signal') in (None,'') and t.get('turn_direction') in (None,'') and t.get('boundary_origin')!='estimated_connector' and t.get('subtype')=='road' and not any(m.get('role')=='regulatory_element' for m in end.findall('member')),'Goal is not a screened normal-road stopping candidate')
    return sorted(groups),movements


def forward_start_check(lanes,xy,yaw,first_id):
    """Fail closed if current directed lane is not the first preferred live route lane."""
    matches=[]
    for key,row in lanes.items():
        best=None
        for a,b in zip(row['center'],row['center'][1:]):
            dx=b[0]-a[0];dy=b[1]-a[1];d2=dx*dx+dy*dy
            if d2<1e-12:continue
            u=max(0.,min(1.,((xy[0]-a[0])*dx+(xy[1]-a[1])*dy)/d2))
            err=math.hypot(xy[0]-a[0]-u*dx,xy[1]-a[1]-u*dy)
            heading=abs(math.atan2(math.sin(yaw-math.atan2(dy,dx)),math.cos(yaw-math.atan2(dy,dx))))
            if best is None or err<best[0]:best=(err,heading)
        if best and best[0]<=1.2 and best[1]<=math.radians(35):matches.append((best[0],int(key),best[1]))
    matches.sort()
    ok=bool(matches and matches[0][1]==first_id and (len(matches)==1 or matches[1][0]-matches[0][0]>.35))
    return ok,matches[:4]


def start_lane_review(inputs,lanes,first_id):
    od=inputs.get('odom',.5)
    require(od is not None and od.header.frame_id=='map','Fresh map odometry required for route-start verification')
    p=od.pose.pose.position;q=od.pose.pose.orientation
    xy=[float(p.x),float(p.y)];v=[float(q.x),float(q.y),float(q.z),float(q.w)]
    require(all(map(math.isfinite,xy+v)) and abs(math.sqrt(sum(a*a for a in v))-1)<.02,'Invalid odometry pose')
    x,y,z,w=v;yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
    ok,matches=forward_start_check(lanes,xy,yaw,first_id)
    require(ok,'CURRENT POSE NOT ON UNIQUE FORWARD ROUTE START: '+repr(dict(xy=xy,expected=first_id,matches=matches))+'; generate new LIVE route from current pose')
    print('LIVE ROUTE START MATCH:',json.dumps(dict(xy=xy,lanelet=first_id,matches=matches)),flush=True)


def prepare_long_review(release):
    import xml.etree.ElementTree as ET
    import rclpy
    require(os.environ.get('ROS_DOMAIN_ID')=='0' and os.environ.get('ROS_LOCALHOST_ONLY')=='0','Use live ERP42 Domain 0')
    require(file_sha(EXPECTED)=='c555b4ae4527bf8d01164d7ac47b1275beebd35903380f9a09a9ed103e12fc4e','Historical release changed')
    ready=json.loads(V4_READY.read_text());require(ready.get('map_sha256')==V4_MAP_SHA and ready.get('drive_authorized') is False,'V4 migration record invalid')
    mf=Path(ready['map_path'])/'lanelet2_map.osm';old=Path(release['map_path'])/'lanelet2_map.osm'
    require(file_sha(mf)==V4_MAP_SHA and file_sha(old)==ORIGINAL_MAP_SHA,'Map file hash mismatch')
    t=TOOLS/'kcity_city'; mpf=t/'kcity2025_regulatory_mapping.json';pf=t/'city_loop_offline_plan.json';bf=t/'city_loop_signal_bridge_city30_ready.py'
    for p,h in [(mpf,'d23f6dc9f791abcefc6daa05cdff19b746d994c01e586ba996608a666ae2a976'),(pf,'c4fef5b0eab42347e83c6026ff0368dea9186046be0ac03effe5baa5384e08f4'),(bf,'143b6ba5cbc351992482c4e9b0133e0889051ae4ddfa5f3191e54682992b0c7a')]:require(file_sha(p)==h,'Signal source changed: '+str(p))
    nf=H/'GoGunUbuntu/maps/kcity_2025/MGeo/link_set.json';require(file_sha(nf)=='f141f5a08950cb165f8de342931ddc69d80c4d56001a79be2f0b644de0016991','Native MGeo changed')
    native={x['idx']:x for x in json.loads(nf.read_text())};mapping={int(x['traffic_light_group_id']):x for x in json.loads(mpf.read_text())['mapping']};bridge=set(json.loads(pf.read_text())['regulatory_ids'])
    rels={int(e.get('id')):e for e in ET.parse(mf).getroot().findall('relation')}
    ap=DYNAMIC_APP/'gogun_last_route_attempt.json';raw=ap.read_bytes();attempt=json.loads(raw);result=attempt['result'];goal=result['goal'];ids=result['actual_route_ids']
    require(attempt['requested_at']>=V4_READY.stat().st_mtime,'Create a new LIVE web route on V4')
    require(attempt.get('reverse') is False and result.get('success') is True and result.get('code')==0 and result.get('live_route_matched') is True and result.get('auto_departure') is False,'Fresh accepted forward LIVE web route required')
    catalogue=json.loads((DYNAMIC_APP/'dynamic_targets.json').read_text());points=catalogue['points'];target=next((x for x in points if x['id']==goal['id']),None)
    require(goal==target and attempt.get('target_id')==goal['id'],'Web goal/catalogue mismatch')
    groups,movements=validate_v4_scope(ids,goal,release,rels,native,mapping,bridge)
    graph=DOWNLOADS/'erp42_v4_click_planner/navigation_graph.json'
    require(file_sha(graph)=='6ae413295ed363b9e233447c262b5215dc6faa39930ecdf760d12b12c329a34c','V4 geometry digest mismatch')
    geometry=json.loads(graph.read_text());require(geometry['map_sha256']==V4_MAP_SHA,'V4 geometry map mismatch')
    configure_dynamic_scope(goal)
    # Scope for preflight signal checks; full identity bound after live route is received.
    global REQUIRED_GROUPS
    REQUIRED_GROUPS=tuple(groups)
    print('WEB TARGET:',goal['id'],'ROUTE:',ids,'SIGNALS:',json.dumps(movements),flush=True)
    rclpy.init(args=[]);node=rclpy.create_node('erp42_v4_dynamic_trial_preflight')
    try:
        i=Inputs(node,['route','routing_state','odom','remaining','op','gate','pause','ego','limit','signal','map_hash']);deadline=time.monotonic()+18;stable=None
        while time.monotonic()<deadline:
            i.discover();rclpy.spin_once(node,timeout_sec=.05)
            route=i.get('route');pos=map_position_and_goal(i);remaining=remaining_snapshot(i);pause=i.get('pause');limit=i.get('limit');mh=i.get('map_hash');ego=i.get('ego',.5)
            routing=route_state_name(i.get('routing_state'))
            checks={
                'route_received':route is not None,
                'map_hash_matches':mh is not None and str(mh.lanelet)==V4_MAP_SHA,
                'goal_matches':pos is not None and goal_matches(pos),
                'remaining_within_170m':remaining is not None and 0<remaining['distance_m']<=170.,
                'route_set':routing=='SET',
                'official_stop':i.mode(1,False),
                'gate_paused':pause is not None and bool(pause.data),
                'stationary_braked':stationary(ego),
                'city30_limit':limit is not None and target_limit_ok(float(limit.max_velocity)),
                'required_signals_known':signal_known(i.get('signal',.5)),
            }
            ok=all(checks.values())
            if ok:
                require([int(x.preferred_primitive.id) for x in route.segments]==ids,'Live route changed')
                require(all(all(int(p.id)==int(seg.preferred_primitive.id) for p in seg.primitives) for seg in route.segments),'Route contains unreviewed alternatives')
                if stable is None:stable=time.monotonic()
                if time.monotonic()-stable>=.35:break
            else:stable=None
        else:
            details=dict(checks=checks, failed=[k for k,v in checks.items() if not v],
                remaining=remaining, routing_state=routing, goal_snapshot=pos,
                actual_map_sha=None if mh is None else str(mh.lanelet), expected_map_sha=V4_MAP_SHA,
                limit_kmh=None if limit is None else float(limit.max_velocity)*3.6,
                required_groups=list(REQUIRED_GROUPS), gate=drive_gate_snapshot(i),
                ego_speed_kmh=None if ego is None else speed(ego), ego_brake=None if ego is None else float(ego.brake),
                publishers={k:[str(e.node_namespace)+'/'+str(e.node_name) for e in node.get_publishers_info_by_topic(TOPICS[k])] for k in i.keys},
                received_ages_s={k:round(time.monotonic()-v[0],4) for k,v in i.data.items()})
            print('PREFLIGHT BLOCK DETAILS:',json.dumps(details,ensure_ascii=False),flush=True)
            raise RuntimeError('Preflight failed or not continuously valid for 0.35s. No handoff.')
        start_lane_review(i,geometry['lanes'],ids[0])
        print('V4 PREFLIGHT PASS:',json.dumps(dict(checks=checks,remaining=remaining,limit_kmh=float(limit.max_velocity)*3.6,required_groups=list(REQUIRED_GROUPS))),flush=True)
        require(ap.read_bytes()==raw,'Web request changed during review')
        review=dict(review_only=True,approved_for_motion=False,production_drive_authorized=False,manual_route_review_required=True,within_original_scope=True,contiguous_original_segment=True,goal_matched=True,gate_paused=True,vehicle_stationary=True,route_state='SET',web_target_id=goal['id'],web_goal=goal,actual_route_ids=ids,new_route_count=len(ids),outside_original_scope=[],remaining=remaining,map_sha256=V4_MAP_SHA,groups=groups,movements=movements,route_identity=route_identity(route))
        validate_dynamic_review(review,attempt,release)
        path=DYNAMIC_APP/LONG_REVIEW_NAME;tmp=path.with_name(path.name+'.'+str(time.time_ns())+'.tmp');tmp.write_text(json.dumps(review,indent=2));tmp.replace(path)
        print('V4 DYNAMIC ROUTE REVIEW READY:',json.dumps(review),flush=True)
        return review,attempt
    finally:node.destroy_node();rclpy.shutdown()


def run():
    require(PRIOR.is_file(),'successful route segment report missing; no handoff attempted')
    previous=json.loads(PRIOR.read_text());require(prior_segment_ok(previous),'previous segment/restore evidence incomplete')
    print('PREVIOUS ROUTE SEGMENT AND RESTORE CONFIRMED',flush=True)
    signal_report=previous_signal_report()
    print('PREVIOUS SIGNAL STOP AND OFFICIAL RESTART CONFIRMED:',signal_report,flush=True)
    v4=module_v4();latch,original=v4.check_environment()
    require(EXPECTED.is_file(),'expected route release file missing')
    release=json.loads(EXPECTED.read_text())
    review,attempt=prepare_long_review(release)
    dynamic_goal,route_ids=validate_dynamic_review(review,attempt,release)
    dynamic_goal["_v4_scope"]={"groups":review["groups"],"route_identity":review["route_identity"]}
    # Historical evidence has already been checked using the original goal/envelope.
    configure_dynamic_scope(dynamic_goal)
    print('REVIEWED WEB GOAL:',json.dumps(dynamic_goal),'ROUTE IDS:',route_ids,flush=True)
    require(OLD.is_file(),'parked producer file missing');verify_converter()
    producer=Producer(v4);require(len(producer.find())==1,'parked producer not unique')
    channel,pause=pause_client();h=None;s=None;proc=None;parent=None;probe=None;report={'version':'18-erp42-v4-dynamic-preserved-corridor-sim','dynamic_goal':dynamic_goal,'reviewed_route_ids':route_ids,'previous_signal_report':str(signal_report),'signal_verify_limit_s':SIGNAL_VERIFY_SEC,'normal_signal_wait':False,'signal_wait_limit_s':SIGNAL_WAIT_SEC,'start_wait_limit_s':START_WAIT_SEC,'destination_xy':list(DESTINATION),'arrival_radius_m':ARRIVAL_RADIUS,'destination_arrived':False,'target_kmh':CAP,'command_cap_kmh':COMMAND_CAP,'speed_abort_kmh':MAX,'motion_time_limit_s':MOTION_SEC,'speed_stage_evaluated':False,'minimum_peak_kmh':None,'segment_pass':False,'drive_displacement_trigger_m':MAX_TRAVEL,'total_displacement_abort_m':MAX_TOTAL_DISPLACEMENT,'scope':'MORAI-only temporary Autoware commissioning; original production latch retained','production_drive_authorized':False,'relay_death_brake_verified':False,'trial_pass':False,'parked_restored':False}
    try:
        h=v4.Handoff(pause,latch,original)
        from autoware_vehicle_msgs.srv import ControlModeCommand
        probe=h.n.create_client(ControlModeCommand,SERVICE)
        h.request_pause()
        require(h.wait_parked(10),'initial parked command/feedback not confirmed')
        wait_v5(h,probe,producer,True,15.)
        print('ORIGINAL V5 SERVER CONFIRMED',flush=True)
        ensure_original_stop(h)
        # Check the requested effective limit before the manual handoff.
        limit_inputs=Inputs(h.n,['limit']); end=time.monotonic()+6.
        while time.monotonic()<end:
            h.rclpy.spin_once(h.n,timeout_sec=.05); limit_inputs.discover()
            lim=limit_inputs.get('limit')
            if lim is not None and target_limit_ok(float(lim.max_velocity)):break
        else:raise RuntimeError('effective planning limit outside nominal CITY30 tolerance; no handoff attempted. limit_kmh='+str(None if lim is None else float(lim.max_velocity)*3.6))
        print('EFFECTIVE 30 KM/H LIMIT CONFIRMED',flush=True)
        for sub in limit_inputs.subs.values():h.n.destroy_subscription(sub)
        # Goal, active approved route, and actual installed route-state interface
        # must be available while still safely parked, before changing anything.
        check=Inputs(h.n,['route','odom','routing_state','remaining','map_hash','signal']);end=time.monotonic()+8.
        try:
            while time.monotonic()<end:
                h.rclpy.spin_once(h.n,timeout_sec=.05);check.discover()
                route=check.get('route');mp_now=map_position_and_goal(check)
                routing=route_state_name(check.get('routing_state'))
                remaining=remaining_snapshot(check)
                if route is not None and live_scope_matches(check) and signal_known(check.get('signal',.5)) and goal_matches(mp_now) and routing=='SET' and [int(x.preferred_primitive.id) for x in route.segments]==route_ids and remaining is not None and 0<remaining['distance_m']<=MAX_INITIAL_REMAINING_M:break
            else:raise RuntimeError('destination/approved route/SET state not confirmed; no handoff attempted')
            print('DESTINATION AND ACTIVE ROUTE CONFIRMED:',json.dumps(mp_now),flush=True)
            report['initial_remaining']=remaining
            print('FULL ROUTE REMAINING:',json.dumps(remaining),flush=True)
            print('Review entire simulator route, clear stopping space, and actual signal heads/movements against the mapping above. Unverified mapping is not a certification. No physical connection. Type REVIEWED ROUTE only if confirmed, or CANCEL. MORAI stays paused.',flush=True)
            h.prompt_paused('Confirm reviewed route (REVIEWED ROUTE):','REVIEWED ROUTE')
        finally:
            for sub in check.subs.values():h.n.destroy_subscription(sub)
        h.begin();producer.retire()
        wait_v5(h,probe,producer,False)
        require(not producer.find() and v5_graph_empty(v5_graph(h.n,probe)),'V5 endpoints reappeared; no duplicate started')
        print('OLD V5 SERVER RETIRED | CLIENT-ONLY SERVICE NAME ALLOWED',flush=True)
        ctx=mp.get_context('spawn');parent,child=ctx.Pipe();proc=ctx.Process(target=trial_writer,args=(child,route_ids,dynamic_goal));proc.start();child.close();s=Supervisor(h,parent,proc)
        s.wait(lambda:s.state('BRAKE_READY') or s.state('READY'),25.,'initial brake and stationary feedback')
        print('BRAKE CONFIRMED | full brake held; Autoware readiness will be checked before official enable.',flush=True)
        print('Close settings, confirm clear simulator roadway, ESC once. Only after visible Pause disappears type START (CANCEL cancels).',flush=True)
        s.wait(lambda:v4.tty_ack('START',0),600.,'operator START')
        s.wait(lambda:s.state('READY') and s.ready(1),15.,'stationary route and operation availability');s.service('/api/operation_mode/change_to_autonomous');s.wait(lambda:s.ready(2),10.,'selected autonomous mode and enable readiness')
        arm_requested_at=time.monotonic()
        parent.send('ARM');s.wait(lambda:s.state('ARMED'),2.,'temporary interface armed')
        s.service('/api/operation_mode/enable_autoware_control');s.wait(lambda:s.mode(2,True) and s.last.get('approved') is True,10.,'official control approval')
        report['start_wait_trace']=[];report['restart_wait_trace']=[]
        def wait_and_release(epoch,seconds,resume=False):
            begun=time.monotonic();next_sample=-math.inf;last_state=None
            samples=report['restart_wait_trace'] if resume else report['start_wait_trace']
            print('NORMAL SIGNAL WAIT | FULL BRAKE | OFFICIAL RESTART ONLY' if resume else 'WAITING FOR OFFICIAL START REQUEST | FULL BRAKE | GATED STEERING ONLY',flush=True)
            def starting():
                nonlocal next_sample,last_state
                if s.state('STOPPED'):return True
                now=time.monotonic();m=s.inputs.get('motion');p=s.inputs.get('pause')
                motion_rx=s.inputs.data.get('motion',(-math.inf,None))[0]
                requested=s.inputs.get('start_requested')
                request_rx=s.inputs.data.get('start_requested',(-math.inf,None))[0]
                # Writer independently holds full brake. No direct Gate release.
                if s.state('STOPPING'):return False
                require(s.state('ARMED') and s.last.get('approved') is True,'writer approval lost while waiting for official STARTING')
                require(p is None or bool(p.data),'Gate unexpectedly released before official accept_start')
                snap=start_wait_snapshot(s.inputs);snap['steering_preparation']=s.last.get('steering_preparation')
                status=(snap['motion_state'],snap['gate_paused'],snap['start_requested'])
                if now>=next_sample or status!=last_state:
                    sample={'elapsed_s':round(now-begun,2),**snap}
                    if len(samples)<150:samples.append(sample)
                    print('SIGNAL WAIT:' if resume else 'START WAIT:',json.dumps(sample),flush=True)
                    next_sample=now+3.;last_state=status;v4.tty_ack('WAIT',0)
                factors=traffic_factors(s.inputs)
                return bool(fresh_start_request(epoch,motion_rx,request_rx,None if requested is None else bool(requested.data),factors) and (s.last.get('steering_preparation') or {}).get('permitted') is True and (s.last.get('steering_preparation') or {}).get('converged') is True and official_start_ready(m,p,stationary(s.inputs.get('ego',.5)),s.state('ARMED'),s.mode(2,True),s.last.get('approved') is True))
            try:
                s.wait(starting,seconds,'official STARTING')
            except RuntimeError as exc:
                # A bounded wait is not a fault only with fresh, positive stop evidence.
                if not str(exc).startswith('official STARTING timed out;'):
                    raise
                if s.state('STOPPING'):
                    s.wait(lambda:s.state('STOPPED'),4.,'signal wait stop')
                elif s.state('ARMED') and signal_stop_evidence(drive_gate_snapshot(s.inputs,epoch),safe=s.last.get('reason')=='ok',approved=s.last.get('approved') is True,stopped=stationary(s.inputs.get('ego',.5)),factors=traffic_factors(s.inputs),cmd=gated_longitudinal(s.inputs)):
                    parent.send('END_SIGNAL_WAIT');s.wait(lambda:s.state('STOPPED'),4.,'signal wait stop')
                else:raise
            finally:
                if not resume:
                    report['start_wait_elapsed_s']=round(time.monotonic()-begun,3)
                    report['start_wait_final']=start_wait_snapshot(s.inputs)
                    report['start_wait_final']['steering_preparation']=(s.last or {}).get('steering_preparation')
            if s.state('STOPPED'):return False
            accept_at=time.monotonic();s.service('/api/motion/accept_start')
            def agreed():
                parent_gate=drive_gate_snapshot(s.inputs,accept_at)
                return (s.mode(2,True) and drive_gate_clear(parent_gate) and s.state('ARMED') and s.last.get('writer_go_ready') is True and s.last.get('approved') is True and stationary(s.inputs.get('ego',.5)))
            try:s.wait(agreed,4.,'both processes confirm official Gate release')
            except BaseException:
                report['parent_gate_at_failure']=drive_gate_snapshot(s.inputs,accept_at);report['writer_at_failure']=s.last;raise
            print('PARENT AND WRITER GATE CONFIRMED:',json.dumps({'parent':drive_gate_snapshot(s.inputs,accept_at),'writer':s.last['gate_snapshot']}),flush=True)
            parent.send('GO');s.wait(lambda:s.state('DRIVE') or s.state('STOPPED'),2.,'writer GO acknowledgement')
            if s.state('DRIVE'):
                print('OFFICIAL SIGNAL RESTART' if resume else 'AUTOWARE CONTINUOUS DESTINATION RUN STARTED | 30 KM/H LIMIT',flush=True)
            return s.state('DRIVE')
        moving=wait_and_release(arm_requested_at,START_WAIT_SEC)
        drive_deadline=time.monotonic()+MOTION_SEC+5.
        last_progress=[-math.inf]
        def progress_or_stop():
            now=time.monotonic();m=s.last or {}
            if now-last_progress[0]>=3. and m.get('state')=='DRIVE':
                last_progress[0]=now
                print('ROUTE PROGRESS:',json.dumps({**{k:m.get(k) for k in ('speed','path_length_m','map_end','last_command')},'remaining':remaining_snapshot(s.inputs)}),flush=True)
                v4.tty_ack('WAIT',0)
            return s.state('STOPPED') or (s.state('ARMED') and m.get('resume_pending') is True)
        while moving:
            s.wait(progress_or_stop,max(.1,drive_deadline-time.monotonic()),'bounded path and stop')
            if s.state('STOPPED'):break
            epoch=s.last['signal_wait_at']
            moving=wait_and_release(epoch,max(.1,min(SIGNAL_WAIT_SEC,drive_deadline-time.monotonic())),True)
        report['measurements']=s.last
        report['final_remaining']=remaining_snapshot(s.inputs)
        report['normal_signal_wait']=bool(s.state('STOPPED') and s.last.get('reason')=='ok' and s.last.get('stop_trigger')=='SIGNAL_WAIT_LIMIT' and stationary(s.inputs.get('ego',.5)))
        if report['normal_signal_wait']:
            print('NORMAL SIGNAL WAIT LIMIT | STOP CONFIRMED | DESTINATION NOT ARRIVED',flush=True)
        else:
            require(segment_ok(s.last),'segment progress or normal stop criteria not achieved')
            report['trial_pass']=True;report['segment_pass']=True
            report['destination_arrived']=bool(s.last.get('stop_trigger')=='GOAL_ARRIVED' and s.last.get('arrival_confirmed') is True)
            print('AUTOWARE DESTINATION ARRIVAL AND STOP PASS' if report['destination_arrived'] else 'AUTOWARE BOUNDED RUN STOPPED | DESTINATION NOT ARRIVED', {k:v for k,v in s.last.items() if k!='trace'},flush=True)
    except BaseException as exc:
        report['fault']=repr(exc);print('TRIAL FAILED:',repr(exc),flush=True)
        if s is not None and s.last is not None:report.setdefault('measurements',s.last)
    finally:
        # Hold and observe actual stop before pausing whenever test writer is still available.
        if s is not None and proc.is_alive():
            try:
                s.cleanup=True
                expected_ack=(s.last or {}).get('hold_ack',0)+1
                parent.send('HOLD');s.wait(lambda:s.state('STOPPED') and s.last.get('hold_ack',0)>=expected_ack,4.,'new HOLD acknowledged and actual stop before pause')
                report['hold_confirmed']=True
                # Official gate pause is stateful; disable control and restore stop mode.
                from rosidl_runtime_py.utilities import get_service
                name='/control/vehicle_cmd_gate/set_pause';types=dict(h.n.get_service_names_and_types());cls=get_service(types[name][0]);c=h.n.create_client(cls,name)
                try:
                    s.wait(c.service_is_ready,2.,'set_pause service');req=cls.Request();key=next(k for k in ('pause','data') if k in req.get_fields_and_field_types());setattr(req,key,True);f=c.call_async(req);s.wait(f.done,3.,'gate pause');require(f.result() is not None,'gate pause response missing')
                finally:h.n.destroy_client(c)
                s.service('/api/operation_mode/disable_autoware_control');s.service('/api/operation_mode/change_to_stop');s.wait(lambda:s.mode(1,False) and s.inputs.get('pause') is not None and s.inputs.get('pause').data,6.,'official stop mode restored')
                report['official_stop_restored']=True
            except BaseException as exc:report['stop_error']=repr(exc)
        try:report['pause_ack']=pause()
        except BaseException as exc:report['pause_error']=repr(exc)
        if s is not None and proc.is_alive():
            try:parent.send('EXIT');proc.join(2.)
            except Exception:pass
            if proc.is_alive():proc.terminate();proc.join(2.)
        if proc is not None:
            report['writer_exitcode']=proc.exitcode
            if proc.is_alive():report['stop_error']='trial writer still alive; manual pause and review required'
        if h is not None:
            try:
                require(proc is None or not proc.is_alive(),'trial writer still alive')
                # Wait for test V5 endpoints to leave the graph before restoring original.
                # If the original process is still present, never spawn a replacement.
                require(probe is not None,'server probe unavailable; no producer restart')
                if producer.retired and not producer.find():
                    wait_v5(h,probe,producer,False)
                    require(not producer.find() and v5_graph_empty(v5_graph(h.n,probe)),'V5 endpoints reappeared; no duplicate started')
                else:
                    wait_v5(h,probe,producer,True,15.)
                require(producer.restore(),'producer restart failed')
                wait_v5(h,probe,producer,True,25.)
                report['producer_restored']=True
                report['parked_restored']=h.restore()
            except BaseException as exc:report['restore_error']=repr(exc);print('RESTORE FAILED | KEEP MORAI PAUSED:',repr(exc),flush=True)
            finally:
                if probe is not None:h.n.destroy_client(probe)
                h.close()
        if parent is not None:parent.close()
        channel.close();report['original_latch_preserved']=latch.is_file() and latch.read_bytes()==original
        out=H/f'city30_autoware_commissioning_{time.time_ns()}.json';out.write_text(json.dumps(report,indent=2,allow_nan=False));print('REPORT:',out);print(json.dumps({**report,'measurements':{k:v for k,v in report.get('measurements',{}).items() if k!='trace'}},indent=2))
    return 0 if (report.get('trial_pass') or report.get('normal_signal_wait')) and not report.get('fault') and all(report.get(k) for k in ('parked_restored','official_stop_restored','pause_ack','original_latch_preserved')) and report.get('writer_exitcode')==0 else 1

def selftest():
    # This tests conversion contracts only; it cannot certify ROS/DDS or the mode transition.
    def converter(**k):
        v=k['velocity_ms'];a=k['acceleration_ms2'];s=k['steering_rad']
        if v<=.01 or a<-.01:return dict(longl_cmd_type=1,velocity=0.,accel=0.,brake=1.,front_steer=0.,rear_steer=0.)
        return dict(longl_cmd_type=2,velocity=min(v*3.6,k['max_speed_kmh']),accel=0.,brake=0.,front_steer=-s/k['max_steering_rad'],rear_steer=0.)
    assert finite_command(8.,.1,.1,converter)['velocity']==COMMAND_CAP
    assert finite_command(0.,0.,0.,converter)['brake']==1.
    assert finite_command(.5,-.1,0.,converter)['brake']==1.
    for v,a,s in [(-1,0,0),(math.nan,0,0),(1,0,1.)]:
        try:finite_command(v,a,s,converter)
        except RuntimeError:pass
        else:raise AssertionError('invalid command accepted')
    from types import SimpleNamespace as N
    q=lambda x,y:N(pose=N(position=N(x=x,y=y)))
    h=N(frame_id='map');plan=N(header=h,points=[q(i,0) for i in range(6)])
    od=N(header=h,pose=N(pose=N(position=N(x=2.5,y=.4))))
    assert math.isclose(path_error(od,plan),.4)
    od.header=N(frame_id='odom')
    try:path_error(od,plan)
    except RuntimeError:pass
    else:raise AssertionError('frame mismatch accepted')
    print('8/8 synthetic conversion/geometry cases PASS; ROS integration not executed')
    empty=dict(pubs={t:[] for t in V5_TOPICS},v5_nodes=0,mode_name_listed=True,mode_servers=[],mode_server_ready=False,graph_errors=[])
    expected=dict(empty,pubs={t:[('/',NAME)] for t in V5_TOPICS},v5_nodes=1,mode_servers=[['/',NAME,['autoware_vehicle_msgs/srv/ControlModeCommand']]],mode_server_ready=True)
    cases=[(empty,True,False),(dict(empty,mode_name_listed=False),True,False),(dict(empty,mode_server_ready=True),False,False),(dict(empty,mode_servers=expected['mode_servers']),False,False),(dict(empty,graph_errors=[['/','node','error']]),False,False),(dict(empty,v5_nodes=1),False,False),(dict(empty,pubs=expected['pubs']),False,False),(expected,False,True),(dict(expected,mode_server_ready=False),False,False),(dict(expected,mode_servers=[['/','other',['autoware_vehicle_msgs/srv/ControlModeCommand']]]),False,False),(dict(expected,v5_nodes=2),False,False),(dict(expected,graph_errors=[['/','node','error']]),False,False)]
    for g,e,r in cases:
        assert v5_graph_empty(g)==e and v5_graph_expected(g)==r
    print('12/12 synthetic V5 server-graph cases PASS; no ROS or MORAI commands')
    mode=dict(valid=True,mode=2,enabled=True,transition=False)
    snap=dict(op=mode,gate=mode,pause=dict(valid=True,paused=False,after_arm=True))
    defaults=dict(approved=True,safe=True,stopped=True,armed=True)
    variants=[(snap,defaults,True)]
    for key in ('op','gate'):
        for field,value in [('valid',False),('mode',1),('enabled',False),('transition',True)]:
            variants.append((dict(snap,**{key:dict(mode,**{field:value})}),defaults,False))
    for field,value in [('valid',False),('paused',True),('after_arm',False)]:
        variants.append((dict(snap,pause=dict(snap['pause'],**{field:value})),defaults,False))
    for key in defaults:variants.append((snap,dict(defaults,**{key:False}),False))
    for snapshot,flags,want in variants:
        require(pre_go_ready(snapshot,**flags)==want,'gate handshake case')
    print(f'{len(variants)}/{len(variants)} synthetic pre-GO handshake cases PASS; no ROS or MORAI commands')
    prev=dict(version='6-20kmh-speed-margin',target_kmh=20.,command_cap_kmh=18.5,speed_abort_kmh=20.5,motion_time_limit_s=10.,minimum_peak_kmh=18.,drive_displacement_trigger_m=30.,total_displacement_abort_m=45.,measurements=dict(state='STOPPED',reason='ok',peak=19.591630408975462,travel=29.966397452299308,total_displacement_m=30.617586791978525,drive_count=221,speed=.0001773735650316319,brake=1.,max_path_error_m=.3684174622101021,speed_fault_detail=None),writer_exitcode=0,production_drive_authorized=False,relay_death_brake_verified=False)
    for k in ('trial_pass','parked_restored','hold_confirmed','official_stop_restored','pause_ack','producer_restored','original_latch_preserved'):prev[k]=True
    require(prior_trial_ok(prev),'valid prior report rejected')
    for k in ('trial_pass','parked_restored','hold_confirmed','official_stop_restored','pause_ack','producer_restored','original_latch_preserved'):
        require(not prior_trial_ok(dict(prev,**{k:False})),'invalid prior report accepted')
    for k,v in [('peak',1.),('speed',.2),('brake',0.),('max_path_error_m',1.5)]:
        require(not prior_trial_ok(dict(prev,measurements=dict(prev['measurements'],**{k:v}))),'bad measurement accepted')
    require(target_limit_ok(8.3333333) and not target_limit_ok(2.7777778) and not target_limit_ok(5.5555556) and not target_limit_ok(math.nan),'effective limit cases')
    require(finite_command(20.,.1,0.,converter)['velocity']==COMMAND_CAP,'command margin cap failed')
    print('17/17 prior report, target limit and speed cap cases PASS; no ROS or MORAI commands')
    rounded_cases=[(8.333,True),(29.99880065917969/3.6,True),(30./3.6,True),(29.98/3.6,False),(30.001/3.6,False),(0.,False),(math.inf,False),(math.nan,False)]
    for v,want in rounded_cases:require(target_limit_ok(v)==want,'CITY30 downward rounding case')
    print('8/8 CITY30 rounding and upper-bound cases PASS; no ROS or MORAI commands')
    for v,expected in [(0.,False),(27.5,False),(29.,False),(30.,False),(30.000001,True),(math.nan,True),(math.inf,True),(-1.,True)]:
        require(bool(speed_fault(v))==expected,'speed fault boundary mismatch')
    for v,expected in [(1.,3.6),(2.,7.2),(20./3.6,20.),(30./3.6,27.5)]:
        require(math.isclose(finite_command(v,.1,0.,converter)['velocity'],expected),'command margin mismatch')
    print('12/12 speed boundary and command margin cases PASS; no ROS or MORAI commands')
    for k,v in [('motion_time_limit_s',12.),('minimum_peak_kmh',17.),('drive_displacement_trigger_m',55.),('total_displacement_abort_m',75.),('writer_exitcode',1),('production_drive_authorized',True),('relay_death_brake_verified',True)]:
        require(not prior_trial_ok(dict(prev,**{k:v})),'invalid prior stage metadata accepted')
    require(0<MIN_PEAK<=COMMAND_CAP<MAX<=CAP and 0<MAX_TRAVEL<MAX_TOTAL_DISPLACEMENT<CLEAR_SCOPE_M,'invalid stage envelope')
    print('8/8 additional prior-stage and envelope cases PASS; no ROS or MORAI commands')
    good=dict(state='STOPPED',reason='ok',peak=11.1,travel=13.,total_displacement_m=13.4,path_length_m=14.,drive_count=200,max_path_error_m=.3,speed=.0001,brake=1.,stop_trigger='TIME_LIMIT',speed_fault_detail=None)
    cases=[(good,True),(dict(good,stop_trigger='DISTANCE_LIMIT'),True)]
    for k,v in [('state','FAULT'),('reason','gate lost'),('peak',30.001),('peak',math.nan),('travel',0.),('total_displacement_m',MAX_TOTAL_DISPLACEMENT+1.),('path_length_m',MAX_TOTAL_DISPLACEMENT+1.),('drive_count',0),('max_path_error_m',1.01),('speed',.06),('brake',.8),('stop_trigger',None),('speed_fault_detail',{'reason':'overspeed'})]:cases.append((dict(good,**{k:v}),False))
    for m,want in cases:require(segment_ok(m)==want,'segment classification mismatch')
    print(f'{len(cases)}/{len(cases)} route segment result cases PASS; no ROS or MORAI commands')
    mp=dict(frame='map',xy=list(DESTINATION),goal_xy=list(DESTINATION))
    for x,r,st,w in [(mp,'ARRIVED',True,True),(mp,'SET',True,False),(mp,'ARRIVED',False,False),(dict(mp,xy=[0.,0.]),'ARRIVED',True,False),(dict(mp,goal_xy=[0.,0.]),'ARRIVED',True,False),(dict(mp,frame='odom'),'ARRIVED',True,False)]:
        require(arrival_confirmed(x,r,st)==w,'arrival predicate case')
    require(route_state_name(N(state=2,SET=2,ARRIVED=3))=='SET','route SET')
    require(route_state_name(N(state=3,SET=2,ARRIVED=3))=='ARRIVED','route ARRIVED')
    require(route_state_name(None)=='MISSING','missing route state')
    require(not segment_ok(dict(good,stop_trigger='GOAL_ARRIVED',arrival_confirmed=False)),'false arrival accepted')
    require(segment_ok(dict(good,stop_trigger='GOAL_ARRIVED',arrival_confirmed=True)),'valid arrival denied')
    print('11/11 synthetic arrival classification cases PASS; no ROS or MORAI commands')
    starting=N(state=2,STARTING=2);stopped=N(state=1,STARTING=2);paused=N(data=True);released=N(data=False)
    good=(starting,paused,True,True,True,True)
    cases=[(good,True),((stopped,*good[1:]),False),((None,*good[1:]),False),((starting,released,*good[2:]),False),((starting,None,*good[2:]),False)]
    for i in range(2,6):
        bad=list(good);bad[i]=False;cases.append((tuple(bad),False))
    for args,want in cases:require(official_start_ready(*args)==want,'official start wait case')
    print(f'{len(cases)}/{len(cases)} synthetic official-start cases PASS; no ROS or MORAI commands')
    obs=dict(valid=True,raw_rad=-.113448,gate_rad=-.113448,actual_rad=0.,error_rad=.113448,gate_error_rad=0.)
    assert not steering_ready(obs)
    angle,why=steer_preparation(obs,permitted=True,previous_rad=0.,dt=.04)
    assert math.isclose(angle,-.01) and why=='gate_steering_only'
    assert steer_preparation(obs,permitted=False,previous_rad=0.,dt=.04)[0]==0.
    assert steer_preparation(dict(obs,valid=False),permitted=True,previous_rad=0.,dt=.04)[0]==0.
    assert steer_preparation(dict(obs,gate_rad=0.,gate_error_rad=.113448),permitted=True,previous_rad=0.,dt=.04)[0]==0.
    assert steer_preparation(dict(obs,gate_rad=.3),permitted=True,previous_rad=0.,dt=.04)[0]==0.
    assert steer_preparation(dict(obs,actual_rad=.3),permitted=True,previous_rad=0.,dt=.04)[0]==0.
    assert steering_ready(dict(obs,actual_rad=-.113448,error_rad=0.))
    assert not steering_ready(dict(obs,gate_error_rad=.06))
    assert not steering_ready(dict(obs,valid=False))
    assert math.isclose(steer_preparation(obs,permitted=True,previous_rad=-.11,dt=.04)[0],-.113448)
    assert math.isclose(steer_preparation(obs,permitted=True,previous_rad=0.,dt=5.)[0],-.025)
    print('12/12 synthetic stationary Gate steering cases PASS; no ROS or MORAI commands')
    mode=dict(valid=True,mode=2,enabled=True,transition=False)
    signal_snap=dict(op=mode,gate=mode,pause=dict(valid=True,paused=True,after_arm=True))
    flags=dict(safe=True,approved=True,stopped=True,factors=[dict(distance_m=.206,status=2)],cmd=dict(velocity_kmh=0.,acceleration_ms2=-1.5))
    cases=[(signal_snap,flags,True)]
    for k in ('safe','approved','stopped'):cases.append((signal_snap,dict(flags,**{k:False}),False))
    for k in ('op','gate'):
        for field,v in [('valid',False),('mode',1),('enabled',False),('transition',True)]:cases.append((dict(signal_snap,**{k:dict(mode,**{field:v})}),flags,False))
    for k in ('valid','paused'):cases.append((dict(signal_snap,pause=dict(signal_snap['pause'],**{k:False})),flags,False))
    for f in (None,[],[dict(distance_m=173.952,status=1)],[dict(distance_m=.206,status=1)],[dict(distance_m=2.,status=2)],[dict(distance_m=math.nan,status=2)]):cases.append((signal_snap,dict(flags,factors=f),False))
    for cmd in (None,dict(velocity_kmh=1.,acceleration_ms2=-1.5),dict(velocity_kmh=0.,acceleration_ms2=.2),dict(velocity_kmh=math.nan,acceleration_ms2=-1.5)):cases.append((signal_snap,dict(flags,cmd=cmd),False))
    for snapshot,kw,want in cases:require(signal_stop_evidence(snapshot,**kw)==want,'signal wait classification mismatch')
    print(f'{len(cases)}/{len(cases)} synthetic signal wait classification cases PASS; no ROS or MORAI commands')
    restart_cases=[((10.,11.,11.,True,[]),True),((10.,11.,11.,True,[dict(distance_m=174.,status=1)]),True),
        ((10.,9.,11.,True,[]),False),((10.,11.,9.,True,[]),False),((10.,11.,11.,False,[]),False),
        ((10.,11.,11.,None,[]),False),((10.,11.,11.,True,None),False),
        ((10.,11.,11.,True,[dict(distance_m=.206,status=2)]),False)]
    for args,want in restart_cases:require(fresh_start_request(*args)==want,'fresh restart request case')
    print(f'{len(restart_cases)}/{len(restart_cases)} synthetic restart-request cases PASS; no ROS or MORAI commands')
    base=dict(safe=True,approved=True,route_set=True,stopped=True,factors=[dict(distance_m=.206,status=2)],cmd=dict(velocity_kmh=0.,acceleration_ms2=-1.5),elapsed=1.,dwell=.4)
    tests=[(signal_snap,base,'CONFIRMED')]
    for change in (dict(stopped=False),dict(dwell=0.),dict(factors=None),dict(factors=[]),dict(factors=[dict(distance_m=.2,status=1)]),dict(factors=[dict(distance_m=110.219,status=2)]),dict(cmd=dict(velocity_kmh=1.,acceleration_ms2=-1.5)),dict(cmd=dict(velocity_kmh=0.,acceleration_ms2=.1))):
        tests.append((signal_snap,dict(base,**change),'BRAKE_ONLY'))
    for change in (dict(safe=False),dict(approved=False),dict(route_set=False),dict(cmd=None),dict(cmd=dict(velocity_kmh=math.nan,acceleration_ms2=-1.5)),dict(cmd=dict(velocity_kmh=-1.,acceleration_ms2=.1)),dict(elapsed=4.),dict(elapsed=math.nan),dict(elapsed=-1.)):
        tests.append((signal_snap,dict(base,**change),'FAULT'))
    for key in ('op','gate'):
        for fld,val in [('valid',False),('mode',1),('enabled',False),('transition',True)]:
            tests.append((dict(signal_snap,**{key:dict(mode,**{fld:val})}),base,'FAULT'))
    for fld in ('valid','paused'):
        tests.append((dict(signal_snap,pause=dict(signal_snap['pause'],**{fld:False})),base,'FAULT'))
    for snap,kw,want in tests:require(signal_verify_decision(snap,**kw)==want,'brake-first signal verification case')
    # Replay the timing pattern: gate pauses before factor/physical stop, then confirmation.
    replay=[dict(stopped=False,factors=None,cmd=dict(velocity_kmh=3.,acceleration_ms2=.1),elapsed=0.,dwell=0.),dict(stopped=True,factors=[dict(distance_m=.2,status=1)],elapsed=.2,dwell=0.),dict(stopped=True,elapsed=.5,dwell=0.),dict(stopped=True,elapsed=.9,dwell=.4)]
    assert [signal_verify_decision(signal_snap,**dict(base,**x)) for x in replay]==['BRAKE_ONLY','BRAKE_ONLY','BRAKE_ONLY','CONFIRMED']
    print(f'{len(tests)} predicate cases + 1 synthetic timing sequence PASS; no ROS or MORAI commands')
    m=dict(state='STOPPED',reason='ok',peak=20.5,travel=111.,total_displacement_m=112.,path_length_m=183.7,drive_count=876,max_path_error_m=.3,speed=.0001,brake=1.,stop_trigger='DISTANCE_LIMIT',speed_fault_detail=None,map_end=dict(frame='map',goal_xy=list(DESTINATION)),signal_stops=1,signal_resumes=1,signal_events=[dict(event='SIGNAL_WAIT',verification=dict(decision='CONFIRMED')),dict(event='OFFICIAL_RESTART')])
    r=dict(version='13-brake-first-signal-verification',target_kmh=30.,command_cap_kmh=27.5,speed_abort_kmh=30.,motion_time_limit_s=120.,drive_displacement_trigger_m=180.,total_displacement_abort_m=220.,writer_exitcode=0,production_drive_authorized=False,relay_death_brake_verified=False,measurements=m)
    for k in ('trial_pass','segment_pass','parked_restored','hold_confirmed','official_stop_restored','pause_ack','producer_restored','original_latch_preserved'):r[k]=True
    require(verified_signal_report(r),'valid signal evidence rejected')
    for k in ('signal_stops','signal_resumes','signal_events'):
        require(not verified_signal_report(dict(r,measurements=dict(m,**{k:[] if k=='signal_events' else 0}))),'invalid signal evidence accepted')
    for k in ('parked_restored','official_stop_restored','original_latch_preserved'):
        require(not verified_signal_report(dict(r,**{k:False})),'invalid restoration accepted')
    require(remaining_snapshot(N(get=lambda *a:N(remaining_distance=3140.,remaining_time=410.)))==dict(distance_m=3140.,time_s=410.),'remaining read failed')
    require(remaining_snapshot(N(get=lambda *a:N(remaining_distance=float('nan'),remaining_time=410.))) is None,'invalid remaining accepted')
    require(remaining_snapshot(N(get=lambda *a:None)) is None,'missing remaining accepted')
    require(segment_ok(dict(m,path_length_m=3200.,total_displacement_m=1100.,stop_trigger='GOAL_ARRIVED',arrival_confirmed=True)),'full arrival result rejected')
    require(not segment_ok(dict(m,path_length_m=4401.)),'movement cap exceeded')
    print('12/12 continuous-run evidence, remaining and envelope cases PASS; no ROS or MORAI commands')
    goal=dict(x=36.,y=-141.,z=28.,yaw=.01,frame_id='map',id=8,lanelet_id=4)
    review=dict(review_only=True,approved_for_motion=False,production_drive_authorized=False,manual_route_review_required=True,within_original_scope=True,contiguous_original_segment=True,goal_matched=True,gate_paused=True,vehicle_stationary=True,route_state='SET',web_target_id=8,web_goal=goal,actual_route_ids=[2,3,4],new_route_count=3,outside_original_scope=[],remaining=dict(distance_m=42.))
    attempt=dict(target_id=8,result=dict(success=True,code=0,auto_departure=False,goal=goal))
    release=dict(main_route_ids=[1,2,3,4,5])
    assert validate_dynamic_review(review,attempt,release)==(goal,[2,3,4])
    for bad_r,bad_a,bad_rel in [(dict(review,actual_route_ids=[2,4,3]),attempt,release),(dict(review,remaining=dict(distance_m=171.)),attempt,release),(review,dict(attempt,target_id=9),release),(review,attempt,dict(main_route_ids=[1,2,4,3,5])),(dict(review,gate_paused=False),attempt,release)]:
        try:validate_dynamic_review(bad_r,bad_a,bad_rel)
        except RuntimeError:pass
        else:raise AssertionError('invalid review accepted')
    configure_dynamic_scope(goal)
    sample=dict(frame='map',goal_xy=[36.,-141.],goal_z=28.,goal_yaw=.01,xy=[36.,-141.])
    assert goal_matches(sample) and arrival_confirmed(sample,'ARRIVED',True)
    assert not goal_matches(dict(sample,goal_z=29.)) and not goal_matches(dict(sample,goal_yaw=.2))
    assert not goal_matches(dict(sample,goal_xy=[35.,-141.]))
    assert MAX_TRAVEL==180. and MAX_TOTAL_DISPLACEMENT==220. and MOTION_SEC==180. and MAX_INITIAL_REMAINING_M==170.
    g=dict(id=LONG_TARGET,x=-39.99,y=-265.97,z=28.5,yaw=2.63,frame_id='map',lanelet_id=LONG_ROUTE[-1])
    a=dict(target_id=LONG_TARGET,reverse=False,result=dict(success=True,code=0,auto_departure=False,live_route_matched=True,goal=g,actual_route_ids=LONG_ROUTE,remaining_distance_m=154.))
    rel=dict(main_route_ids=LONG_ROUTE)
    assert strict_long_request(a,rel,g)==g
    for changes in (dict(remaining_distance_m=171.),dict(remaining_distance_m=60.),dict(actual_route_ids=[1]),dict(live_route_matched=False),dict(auto_departure=True)):
        try:strict_long_request(dict(a,result=dict(a['result'],**changes)),rel,g)
        except RuntimeError:pass
        else:raise AssertionError('invalid long request accepted')
    e=N(color=1,shape=1,status=2,confidence=1.,UNKNOWN=0)
    assert signal_known(N(traffic_light_groups=[N(traffic_light_group_id=LONG_GROUP,elements=[e])]))
    assert not signal_known(None)
    assert not signal_known(N(traffic_light_groups=[N(traffic_light_group_id=LONG_GROUP,elements=[N(color=0,shape=1,status=2,confidence=1.,UNKNOWN=0)])]))
    print('Long-scope and signal predicates PASS')
    print('Dynamic scope, goal and envelope synthetic tests PASS; no ROS or MORAI commands')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);g=p.add_mutually_exclusive_group(required=True);g.add_argument('--self-test',action='store_true');g.add_argument('--sim-only-trial',action='store_true');a=p.parse_args()
    if a.self_test:selftest();sys.exit(0)
    # An explicit separate commissioning scope is required, not production release.
    print('MORAI SIM ONLY: latest LIVE web goal, preserved original contiguous corridor on V4 only; no unreviewed lane or left-turn signal. 30 km/h envelope, 27.5 km/h command cap, 180 s / 180 m movement trigger, 220 m absolute movement abort, remaining <=170 m. Production latch remains blocked. Manual route, signal and stopping-space review required; no physical vehicle; continuous operator observation and manual Pause.')
    v4=module_v4();print('Type MORAI SIM ONLY to acknowledge (CANCEL cancels).',flush=True)
    deadline=time.monotonic()+600
    while time.monotonic()<deadline:
        if v4.tty_ack('MORAI SIM ONLY',.2):
            import fcntl
            with (DYNAMIC_APP/'.gogun_navigation_route.lock').open('a') as lock:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                try:sys.exit(run())
                except (Exception,KeyboardInterrupt) as e:
                    print('TRIAL BLOCKED:',repr(e),flush=True)
                    print('KEEP MORAI PAUSED | TERMINAL REMAINS OPEN',flush=True)
                    sys.exit(1)
    sys.exit('operator acknowledgement timeout')
