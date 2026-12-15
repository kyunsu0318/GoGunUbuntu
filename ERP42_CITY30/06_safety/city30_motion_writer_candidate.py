#!/usr/bin/env python3
"""CITY30 single-writer deployment candidate. Simulator only, not a release tool.
No reset, no owner handoff, no launch of another process. Existing latch blocks startup.
Requires a separately implemented and reviewed guard/supervisor release protocol.
"""
import argparse
import fcntl
import json
import math
import os
import time
from pathlib import Path
from datetime import datetime, timezone

NAME = 'city30_motion_single_writer'
INPUT = '/morai/city30/validated_final_cmd'
OUTPUT = '/ctrl_cmd'
STOP = '/morai/kcity/independent_stop_request'
SUP = '/morai/kcity/safety_supervisor/status'
EGO = '/ego_vehicle_status'
GEAR = '/vehicle/status/gear_status'
PAUSE = '/control/vehicle_cmd_gate/is_paused'
OP = '/system/operation_mode/state'
FIELDS = ('velocity', 'accel', 'acceleration', 'brake', 'front_steer', 'rear_steer')


def classify(m, cap):
    try:
        v,a,aa,b,f,r = (float(getattr(m,k)) for k in FIELDS)
        if not all(map(math.isfinite,(v,a,aa,b,f,r))): return 'INVALID'
        if m.longl_cmd_type == 1 and (v,a,aa,b,f,r)==(0.,0.,0.,1.,0.,0.): return 'BRAKE'
        if m.longl_cmd_type == 2 and 0<v<=cap and (a,aa,b,r)==(0.,0.,0.,0.) and abs(f)<=1.: return 'DRIVE'
    except (AttributeError, ValueError, TypeError, OverflowError): pass
    return 'INVALID'


class Policy:
    def __init__(self): self.state='DISARMED'; self.reason='STARTUP'
    def tick(self, *, release, healthy, parked, driving, kind):
        if self.state=='FAULT': return 'BRAKE'
        if self.state=='DISARMED':
            if release and healthy and parked and kind=='BRAKE':
                self.state='ARMED'; self.reason='ARMED_AT_REST'
            return 'BRAKE'
        if not release or not healthy or kind=='INVALID':
            self.state='FAULT'; self.reason='RELEASE_OR_HEALTH_LOST'; return 'BRAKE'
        if kind=='BRAKE': return 'BRAKE'
        if not driving:
            self.state='FAULT'; self.reason='DRIVE_WITHOUT_MODE'; return 'BRAKE'
        return 'DRIVE'


def persist_fault(path, reason):
    try:
        fd=os.open(str(path),os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
    except FileExistsError: return
    with os.fdopen(fd,'w') as f:
        json.dump({'blocked':True,'reason':reason,'time_utc':datetime.now(timezone.utc).isoformat()},f)
        f.flush(); os.fsync(f.fileno())


def run(session_id):
    # This is a candidate, not compatible with the present parked-only guard.
    if os.getenv('ROS_DOMAIN_ID')!='0' or os.getenv('ROS_LOCALHOST_ONLY')!='0':
        raise SystemExit('DENIED: expected reviewed MORAI simulator environment')
    state=Path.home()/'morai_ws/state'
    latch=state/'kcity_independent_stop_latch_v1.json'
    session=state/'kcity_live_drive_session.json'
    def release():
        # No invented proof. A reviewed release service must create this contract.
        if latch.exists() or latch.is_symlink() or session.is_symlink(): return False
        try:
            s=json.loads(session.read_text())
            return (s.get('schema')=='CITY30_MOTION_RELEASE_V1' and s.get('session_id')==session_id
                    and s.get('simulator_only') is True and s.get('drive_authorized') is True
                    and s.get('independent_brake_verified') is True and s.get('operator_ack') is True
                    and s.get('owner_name')==NAME and s.get('speed_cap_kmh')==3.0
                    and 0<float(s['expires_unix'])-time.time()<=120.)
        except (OSError, ValueError, TypeError, KeyError): return False
    if not release(): raise SystemExit('DENIED: persistent latch or reviewed release unavailable; no ROS publisher created')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import Bool,String
    from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
    from autoware_vehicle_msgs.msg import GearReport
    from tier4_control_msgs.msg import IsPaused
    from autoware_adapi_v1_msgs.msg import OperationModeState
    rclpy.init(args=[])
    n=Node(NAME); fd=None; pub=None; samples={}; policy=Policy(); graph_seen=False
    def endpoint(topic, names, sub=False):
        eps=(n.get_subscriptions_info_by_topic if sub else n.get_publishers_info_by_topic)(topic)
        actual=[e.node_namespace.rstrip('/')+'/'+e.node_name for e in eps]
        return all(actual.count(name)==1 for name in names) and (sub or len(actual)==len(names))
    def recv(key,m): samples[key]=(m,time.monotonic())
    def get(key,ttl):
        m,t=samples.get(key,(None,-1.)); return m if 0<=time.monotonic()-t<ttl else None
    latched_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def subscribe(cls,topic,key,qos): return n.create_subscription(cls,topic,lambda m:recv(key,m),qos)
    subscriptions=[subscribe(CtrlCmd,INPUT,'cmd',1),subscribe(Bool,STOP,'stop',latched_qos),
        subscribe(String,SUP,'sup',1),subscribe(EgoVehicleStatus,EGO,'ego',qos_profile_sensor_data),
        subscribe(GearReport,GEAR,'gear',1),subscribe(IsPaused,PAUSE,'pause',latched_qos),
        subscribe(OperationModeState,OP,'op',latched_qos)]
    def graph(): return endpoint(OUTPUT,['/'+NAME]) and endpoint(OUTPUT,['/MoraiSimNode'],True)
    def send_brake():
        m=CtrlCmd();m.header.stamp=n.get_clock().now().to_msg();m.longl_cmd_type=1
        m.velocity=m.accel=m.acceleration=m.front_steer=m.rear_steer=0.;m.brake=1.
        pub.publish(m)
    def tick():
        nonlocal graph_seen
        # If a second publisher appears, do not compete with it.
        if not graph():
            if graph_seen:
                policy.state='FAULT';policy.reason='OUTPUT_GRAPH_CHANGED';persist_fault(latch,policy.reason)
            return
        graph_seen=True
        try:
            cmd=get('cmd',.25);stop=get('stop',.6);sup=get('sup',.6);ego=get('ego',.5)
            gear=get('gear',1.);pause=get('pause',2.);op=get('op',2.)
            cmd_stamp_ok=False
            if cmd is not None:
                stamp=cmd.header.stamp.sec+cmd.header.stamp.nanosec/1e9
                cmd_stamp_ok=0<=n.get_clock().now().nanoseconds/1e9-stamp<.25
            speed=math.hypot(ego.velocity.x,ego.velocity.y,ego.velocity.z)*3.6 if ego is not None else math.inf
            healthy=(endpoint(INPUT,['/morai_vehicle_interface_v5']) and endpoint(STOP,['/kcity_independent_stop_guard_v1'])
                     and endpoint(SUP,['/kcity_safety_supervisor_v1']) and n.count_publishers(EGO)==1
                     and n.count_publishers(GEAR)==1 and n.count_publishers(PAUSE)==1 and n.count_publishers(OP)==1
                     and stop is not None and stop.data is False and sup is not None and sup.data.split('|',1)[0].strip()=='READY'
                     and math.isfinite(speed) and 0<=speed<=3.5 and cmd_stamp_ok
                     and gear is not None and gear.report==GearReport.DRIVE and pause is not None and op is not None)
            parked=bool(ego is not None and speed<.18 and math.isfinite(ego.brake) and .9<=ego.brake<=1.
                        and pause is not None and pause.data is True and op is not None and op.mode==1 and not op.is_autoware_control_enabled and not op.is_in_transition)
            driving=bool(pause is not None and pause.data is False and op is not None and op.mode==2 and op.is_autoware_control_enabled and not op.is_in_transition)
            decision=policy.tick(release=release(),healthy=healthy,parked=parked,driving=driving,kind=classify(cmd,3.))
            if policy.state=='FAULT': persist_fault(latch,policy.reason)
            if decision=='DRIVE': pub.publish(cmd)
            else: send_brake()
        except Exception as exc:
            policy.state='FAULT';policy.reason='WRITER_EXCEPTION';persist_fault(latch,policy.reason)
            n.get_logger().error(repr(exc));send_brake()
    try:
        fd=os.open(str(state/'kcity_output_owner.lock'),os.O_RDWR|os.O_CREAT,0o600)
        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            rclpy.spin_once(n,timeout_sec=.05)
            if n.count_publishers(OUTPUT) or not release(): raise RuntimeError('existing owner or release unavailable')
            if endpoint(OUTPUT,['/MoraiSimNode'],True): break
        else: raise RuntimeError('simulator subscriber missing')
        if n.count_publishers(OUTPUT) or not release(): raise RuntimeError('handoff denied')
        pub=n.create_publisher(CtrlCmd,OUTPUT,1)
        n.create_timer(.025,tick)
        rclpy.spin(n)
    finally:
        # This candidate requires an independently supervised parked handoff before launch/exit.
        # No signal-based handoff or independent pause implementation is included.
        if pub is not None:
            if graph_seen and graph(): send_brake()
            n.destroy_publisher(pub)
        if fd is not None: os.close(fd)
        n.destroy_node();rclpy.try_shutdown()


def self_test():
    from types import SimpleNamespace as N
    b=N(longl_cmd_type=1,velocity=0.,accel=0.,acceleration=0.,brake=1.,front_steer=0.,rear_steer=0.)
    d=N(**{**vars(b),'longl_cmd_type':2,'velocity':3.,'brake':0.})
    cases=[('full brake',classify(b,3.)=='BRAKE'),('3 km/h',classify(d,3.)=='DRIVE'),('overspeed',classify(N(**{**vars(d),'velocity':3.01}),3.)=='INVALID'),('NaN',classify(N(**{**vars(d),'front_steer':math.nan}),3.)=='INVALID')]
    p=Policy(); base=dict(release=True,healthy=True,parked=True,driving=False,kind='BRAKE')
    cases.append(('no release',p.tick(**{**base,'release':False})=='BRAKE' and p.state=='DISARMED'))
    cases.append(('arm stationary only',p.tick(**base)=='BRAKE' and p.state=='ARMED'))
    cases.append(('valid drive',p.tick(**{**base,'parked':False,'driving':True,'kind':'DRIVE'})=='DRIVE'))
    cases.append(('normal stop',p.tick(**{**base,'parked':False,'driving':True})=='BRAKE' and p.state=='ARMED'))
    cases.append(('lost health',p.tick(**{**base,'healthy':False})=='BRAKE' and p.state=='FAULT'))
    cases.append(('no rearm',p.tick(**base)=='BRAKE' and p.state=='FAULT'))
    for name,ok in cases:
        if not ok: raise RuntimeError(name)
        print('PASS',name)
    print(f'{len(cases)}/{len(cases)} POLICY TESTS PASSED | NO ROS OR MORAI COMMANDS')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);g=p.add_mutually_exclusive_group(required=True)
    g.add_argument('--self-test',action='store_true');g.add_argument('--run-reviewed-sim',metavar='SESSION_ID')
    a=p.parse_args()
    if a.self_test: self_test()
    else: run(a.run_reviewed_sim)
