#!/usr/bin/env python3
"""Parked MORAI simulation only; no publisher, resume, or latch changes."""
import argparse
import json
import math
import sys
import time
from pathlib import Path

OWNER = 'city30_parked_single_writer'
CMD_FIELDS = ('velocity','accel','acceleration','front_steer','rear_steer')

def fault(cmd, ego, owners, latch_ok, cmd_age, ego_age):
    if not latch_ok: return 'LATCH_CHANGED'
    if owners != [OWNER]: return 'UNEXPECTED_CTRL_OWNER'
    if cmd is None or cmd_age > 0.4: return 'CTRL_STALE'
    if ego is None or ego_age > 0.8: return 'EGO_STALE'
    if not (cmd.longl_cmd_type == 1 and cmd.brake == 1.0 and all(getattr(cmd,k) == 0.0 for k in CMD_FIELDS)):
        return 'NOT_PARKED_COMMAND'
    v = math.hypot(ego.velocity.x, ego.velocity.y, ego.velocity.z)*3.6
    if not math.isfinite(v) or v >= 0.18: return 'MOTION_DETECTED'
    if not math.isfinite(ego.brake) or ego.brake < 0.9: return 'BRAKE_FEEDBACK_LOST'
    return None

def self_test():
    from types import SimpleNamespace as S
    c=S(longl_cmd_type=1,brake=1.0,**dict.fromkeys(CMD_FIELDS,0.0))
    e=S(velocity=S(x=0.,y=0.,z=0.),brake=1.0)
    args=[c,e,[OWNER],True,0.01,0.01]
    cases=[('healthy',{},None),('latch',{3:False},'LATCH_CHANGED'),('owner missing',{2:[]},'UNEXPECTED_CTRL_OWNER'),('extra owner',{2:[OWNER,'extra']},'UNEXPECTED_CTRL_OWNER'),('stale cmd',{4:0.41},'CTRL_STALE'),('stale ego',{5:0.81},'EGO_STALE'),('unsafe cmd',{0:S(**{**vars(c),'velocity':1.})},'NOT_PARKED_COMMAND'),('motion',{1:S(velocity=S(x=0.1,y=0.,z=0.),brake=1.)},'MOTION_DETECTED'),('brake lost',{1:S(velocity=e.velocity,brake=0.)},'BRAKE_FEEDBACK_LOST')]
    for label, changes, expected in cases:
        a=args.copy()
        for i,v in changes.items(): a[i]=v
        assert fault(*a)==expected,label
        print('PASS:',label)
    print('POLICY SELF TEST: 9/9 PASS')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--self-test',action='store_true')
    p.add_argument('--seconds',type=float,default=10)
    a=p.parse_args()
    if a.self_test: self_test(); return 0
    if not 1 <= a.seconds <= 60: p.error('--seconds must be 1..60')
    home=Path.home()
    latch=home/'morai_ws/state/kcity_independent_stop_latch_v1.json'
    original=latch.read_bytes()
    if json.loads(original).get('blocked') is not True:
        print('ABORT: PARKED LATCH REQUIRED'); return 2
    sys.path.insert(0,str(home/'morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto'))
    import grpc
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from morai.common import enum_pb2,type_pb2,result_pb2
    from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
    channel=grpc.insecure_channel('127.0.0.1:7789')
    pause=channel.unary_unary('/morai_sim_api.simulation.Simulation/Pause',request_serializer=type_pb2.Empty.SerializeToString,response_deserializer=result_pb2.Result.FromString)
    def request_pause(reason):
        print('FAULT:',reason,flush=True)
        try:
            t=time.monotonic(); result=pause(type_pb2.Empty(),timeout=2)
            print('PAUSE_ACK:',result.status==enum_pb2.STATUS_CODE_SUCCESS,'RPC_MS:',round((time.monotonic()-t)*1000,2),flush=True)
        except Exception as exc: print('PAUSE_ERROR:',repr(exc),flush=True)
        print('MANUAL PAUSE REQUIRED IF SCREEN NOT PAUSED',flush=True)
        return 2
    node=None
    try:
        rclpy.init(args=[]); node=Node('city30_parked_pause_monitor_trial')
        samples={}
        def receive(key,msg): samples[key]=(time.monotonic(),msg)
        subs=[node.create_subscription(cls,topic,lambda m,k=k:receive(k,m),qos_profile_sensor_data) for k,cls,topic in [('cmd',CtrlCmd,'/ctrl_cmd'),('ego',EgoVehicleStatus,'/ego_vehicle_status')]]
        def check():
            now=time.monotonic()
            tc,c=samples.get('cmd',(-math.inf,None)); te,e=samples.get('ego',(-math.inf,None))
            owners=[x.node_name for x in node.get_publishers_info_by_topic('/ctrl_cmd')]
            try: ok=latch.read_bytes()==original
            except OSError: ok=False
            return fault(c,e,owners,ok,now-tc,now-te)
        deadline=time.monotonic()+4; good_since=None
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=0.025)
            why=check()
            if why is None:
                if good_since is None: good_since=time.monotonic()
                if time.monotonic()-good_since>=0.5: break
            else: good_since=None
        else: return request_pause('STARTUP_NOT_READY:'+str(why))
        print('PARKED PRECHECK: PASS',flush=True)
        print('MONITOR ACTIVE: KEEP MORAI PAUSED',flush=True)
        start=time.monotonic(); next_report=start
        while time.monotonic()-start<a.seconds:
            rclpy.spin_once(node,timeout_sec=0.025)
            why=check()
            if why is not None: return request_pause(why)
            if time.monotonic()>=next_report:
                print('HEALTHY SEC:',round(time.monotonic()-start,2),flush=True); next_report+=2
        print('PARKED MONITOR TRIAL: PASS',flush=True)
        print('NO FAULT INJECTED; NO PAUSE RPC NEEDED',flush=True)
        return 0
    except BaseException as exc:
        return request_pause('MONITOR_EXCEPTION:'+repr(exc))
    finally:
        print('LATCH_UNCHANGED:',latch.exists() and latch.read_bytes()==original,flush=True)
        print('NO CTRL PUBLISHER OR RESUME COMMAND CREATED',flush=True)
        if node is not None: node.destroy_node()
        rclpy.try_shutdown(); channel.close()

if __name__=='__main__': sys.exit(main())
