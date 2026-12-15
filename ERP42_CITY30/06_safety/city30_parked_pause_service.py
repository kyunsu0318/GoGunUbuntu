#!/usr/bin/env python3
"""Parked MORAI simulator monitor only. Never a driving authorization service.
No CtrlCmd publishers, resume RPCs, existing latch or output lease writes.
A separate status file records observations, not a verified safety release.
"""
import argparse
import fcntl
import json
import math
import os
import signal
import sys
import time
from pathlib import Path

OWNER = '/city30_parked_single_writer'
SIM = '/MoraiSimNode'
FIELDS = ('velocity','accel','acceleration','front_steer','rear_steer')

def fault(cmd, ego, owners, subscribers, latch_ok, cmd_age, ego_age):
    if not latch_ok: return 'LATCH_CHANGED'
    if owners != [OWNER]: return 'UNEXPECTED_CTRL_OWNER'
    if subscribers.count(SIM) != 1: return 'UNEXPECTED_MORAI_SUBSCRIBER'
    if cmd is None or not 0 <= cmd_age <= .4: return 'CTRL_STALE'
    if ego is None or not 0 <= ego_age <= .8: return 'EGO_STALE'
    if not (cmd.longl_cmd_type==1 and cmd.brake==1.0 and all(getattr(cmd,k)==0. for k in FIELDS)):
        return 'NOT_PARKED_COMMAND'
    speed=math.hypot(ego.velocity.x,ego.velocity.y,ego.velocity.z)*3.6
    if not math.isfinite(speed) or speed>=.18: return 'MOTION_DETECTED'
    if not math.isfinite(ego.brake) or not .9<=ego.brake<=1.: return 'BRAKE_FEEDBACK_LOST'
    return None

def sticky(previous, observed):
    return previous if previous is not None else observed

def self_test():
    from types import SimpleNamespace as N
    c=N(longl_cmd_type=1,brake=1.,**dict.fromkeys(FIELDS,0.))
    e=N(velocity=N(x=0.,y=0.,z=0.),brake=1.)
    base=[c,e,[OWNER],[SIM],True,.01,.01]
    cases=[('healthy',{},None),('latch changed',{4:False},'LATCH_CHANGED'),('owner lost',{2:[]},'UNEXPECTED_CTRL_OWNER'),('duplicate owner',{2:[OWNER,OWNER]},'UNEXPECTED_CTRL_OWNER'),('sim missing',{3:[]},'UNEXPECTED_MORAI_SUBSCRIBER'),('passive observer allowed',{3:[SIM,'/observer']},None),('stale cmd',{5:.401},'CTRL_STALE'),('stale ego',{6:.801},'EGO_STALE'),('unsafe cmd',{0:N(**{**vars(c),'velocity':1.})},'NOT_PARKED_COMMAND'),('motion',{1:N(velocity=N(x=.1,y=0.,z=0.),brake=1.)},'MOTION_DETECTED'),('brake lost',{1:N(velocity=e.velocity,brake=0.)},'BRAKE_FEEDBACK_LOST'),('nan brake',{1:N(velocity=e.velocity,brake=math.nan)},'BRAKE_FEEDBACK_LOST')]
    for label,changes,expected in cases:
        a=base.copy()
        for i,v in changes.items(): a[i]=v
        assert fault(*a)==expected,label
        print('PASS:',label)
    assert sticky('CTRL_STALE',None)=='CTRL_STALE'
    assert sticky('CTRL_STALE','EGO_STALE')=='CTRL_STALE'
    print('PASS: sticky fault survives recovery')
    print('PASS: first fault reason retained')
    print('POLICY SELFTEST: 14/14 PASS')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument('--self-test',action='store_true');g.add_argument('--parked-only',action='store_true')
    a=p.parse_args()
    if a.self_test: self_test(); return 0
    if os.getenv('ROS_DOMAIN_ID')!='0' or os.getenv('ROS_LOCALHOST_ONLY')!='0':
        raise SystemExit('ABORT: expected MORAI simulator domain')
    home=Path.home(); state=home/'morai_ws/state'; latch=state/'kcity_independent_stop_latch_v1.json'
    original=latch.read_bytes()
    if json.loads(original).get('blocked') is not True: raise SystemExit('ABORT: blocked latch required')
    status_dir=state/'city30_parked_pause_service'; status_dir.mkdir(mode=0o700,exist_ok=True)
    fd=os.open(str(status_dir/'monitor.lock'),os.O_CREAT|os.O_RDWR,0o600)
    try: fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except OSError:
        os.close(fd);raise SystemExit('ABORT: monitor lock already held or unavailable')
    status_path=status_dir/'status.json'; temp=status_dir/'status.tmp'
    started=time.monotonic(); reason=None; acknowledged=False; running=True
    node=None; channel=None; initialized=False; pause=None
    def record(state_name):
        data=dict(state=state_name,pid=os.getpid(),monotonic=time.monotonic(),fault=reason,pause_ack=acknowledged,drive_authorized=False,parked_only=True,visual_pause_verified=False)
        temp.write_text(json.dumps(data,indent=2)+'\n');os.replace(temp,status_path)
    def stop(*_):
        nonlocal running
        running=False
    def request_pause():
        nonlocal acknowledged
        if pause is None:
            print('PAUSE UNAVAILABLE: MANUAL PAUSE REQUIRED',flush=True);return
        try:
            t=time.monotonic();r=pause(type_pb2.Empty(),timeout=1.0)
            acknowledged=r.status==enum_pb2.STATUS_CODE_SUCCESS
            print('PAUSE_ACK:',acknowledged,'RPC_MS:',round((time.monotonic()-t)*1000,2),flush=True)
        except Exception as e: print('PAUSE_ERROR:',repr(e),flush=True)
        print('KEEP MORAI PAUSED; ACK IS NOT STATE FEEDBACK',flush=True)
    try:
        record('STARTING')
        sys.path.insert(0,str(home/'morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto'))
        import grpc
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from morai.common import enum_pb2,type_pb2,result_pb2
        from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
        channel=grpc.insecure_channel('127.0.0.1:7789')
        pause=channel.unary_unary('/morai_sim_api.simulation.Simulation/Pause',request_serializer=type_pb2.Empty.SerializeToString,response_deserializer=result_pb2.Result.FromString)
        rclpy.init(args=[]);initialized=True
        node=Node('city30_parked_pause_service',enable_rosout=False,start_parameter_services=False)
        signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
        samples={}
        def recv(k,m): samples[k]=(time.monotonic(),m)
        subs=[node.create_subscription(cls,topic,lambda m,k=k:recv(k,m),qos_profile_sensor_data) for k,cls,topic in [('cmd',CtrlCmd,'/ctrl_cmd'),('ego',EgoVehicleStatus,'/ego_vehicle_status')]]
        def fullname(e): return e.node_namespace.rstrip('/')+'/'+e.node_name
        def check():
            now=time.monotonic();tc,c=samples.get('cmd',(-math.inf,None));te,e=samples.get('ego',(-math.inf,None))
            try: same=latch.read_bytes()==original
            except OSError: same=False
            return fault(c,e,[fullname(x) for x in node.get_publishers_info_by_topic('/ctrl_cmd')],[fullname(x) for x in node.get_subscriptions_info_by_topic('/ctrl_cmd')],same,now-tc,now-te)
        # Allow initial discovery while operator keeps MORAI visibly paused.
        until=time.monotonic()+4.;good=None;why='NO_DATA'
        while running and rclpy.ok() and time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.025);why=check();now=time.monotonic()
            if why is None:
                if good is None: good=now
                if now-good>=.5: break
            else: good=None
        else:
            reason='STARTUP_NOT_READY:'+str(why);request_pause();record('FAULT_LATCHED');return 2
        print('PARKED MONITOR ACTIVE | NO DRIVE AUTHORIZATION',flush=True);record('MONITORING_PARKED')
        last_record=0.;last_request=-math.inf
        while running and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.025);now=time.monotonic();why=check()
            if reason is None and why is not None:
                reason=sticky(reason,why);print('FAULT:',reason,flush=True);record('FAULT_LATCHED')
            if reason is not None and not acknowledged and now-last_request>=2.:
                last_request=now;request_pause();record('FAULT_LATCHED')
            if now-last_record>=.5:
                record('FAULT_LATCHED' if reason is not None else 'MONITORING_PARKED');last_record=now
        reason=sticky(reason,'MONITOR_STOPPED');request_pause();record('STOPPED');return 0
    except Exception as e:
        reason=sticky(reason,'MONITOR_EXCEPTION:'+type(e).__name__);print('MONITOR ERROR:',repr(e),flush=True)
        request_pause()
        try: record('ERROR')
        except OSError: pass
        return 3
    finally:
        if node is not None: node.destroy_node()
        if initialized: rclpy.try_shutdown()
        if channel is not None: channel.close()
        os.close(fd)

if __name__=='__main__':sys.exit(main())
