#!/usr/bin/env python3
"""Simulator-only parked recovery. No control publisher, resume RPC, or latch edits."""
import os, sys, time, math, json, fcntl
from pathlib import Path

def main():
    if os.environ.get('ROS_DOMAIN_ID')!='0' or os.environ.get('ROS_LOCALHOST_ONLY')!='0':
        raise RuntimeError('unexpected ROS domain')
    if input('Only local MORAI simulator, visibly paused and clear surroundings. Type PARKED SIM ONLY: ').strip()!='PARKED SIM ONLY':
        return 1
    home=Path.home(); state=home/'morai_ws/state'; latch=state/'kcity_independent_stop_latch_v1.json'
    original=latch.read_bytes()
    if json.loads(original).get('blocked') is not True: raise RuntimeError('blocked latch required')
    fd=os.open(str(state/'city30_parked_pause_service/monitor.lock'),os.O_CREAT|os.O_RDWR,0o600)
    try: fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except OSError:
        os.close(fd);print('Existing monitor owns lock; do not start another.');return 1
    sys.path.insert(0,str(home/'morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto'))
    import grpc,rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
    from morai.common import enum_pb2,type_pb2,result_pb2
    channel=grpc.insecure_channel('127.0.0.1:7789')
    pause=channel.unary_unary('/morai_sim_api.simulation.Simulation/Pause',request_serializer=type_pb2.Empty.SerializeToString,response_deserializer=result_pb2.Result.FromString)
    n=None;initialized=False;result=1
    try:
        rclpy.init(args=[]);initialized=True;n=Node('city30_parked_settle_observer')
        samples={}
        def recv(k,m):samples[k]=(time.monotonic(),m)
        subs=[n.create_subscription(cls,topic,lambda m,k=k:recv(k,m),qos_profile_sensor_data) for k,cls,topic in [('cmd',CtrlCmd,'/ctrl_cmd'),('ego',EgoVehicleStatus,'/ego_vehicle_status')]]
        def name(e):return e.node_namespace.rstrip('/')+'/'+e.node_name
        def read():
            now=time.monotonic()
            if latch.read_bytes()!=original:raise RuntimeError('latch changed')
            if [name(e) for e in n.get_publishers_info_by_topic('/ctrl_cmd')]!=['/city30_parked_single_writer']:raise RuntimeError('unexpected control owner')
            if [name(e) for e in n.get_subscriptions_info_by_topic('/ctrl_cmd')].count('/MoraiSimNode')!=1:raise RuntimeError('simulator subscription not confirmed')
            tc,c=samples['cmd'];te,e=samples['ego']
            if not (0<=now-tc<=.4 and 0<=now-te<=.8):raise RuntimeError('stale feedback')
            if not (c.longl_cmd_type==1 and c.brake==1.0 and all(getattr(c,k)==0. for k in ('velocity','accel','acceleration','front_steer','rear_steer'))):raise RuntimeError('not full brake command')
            v=math.hypot(e.velocity.x,e.velocity.y,e.velocity.z)*3.6
            if not math.isfinite(v) or v>1.0:raise RuntimeError('invalid or excessive recovery speed')
            if not math.isfinite(e.brake) or not 0<=e.brake<=1:raise RuntimeError('invalid brake feedback')
            return v,float(e.brake)
        def request_pause():
            r=pause(type_pb2.Empty(),timeout=1.0)
            if r.status!=enum_pb2.STATUS_CODE_SUCCESS:raise RuntimeError('Pause not acknowledged')
            print('PAUSE_ACK: True (visually confirm Pause)',flush=True)
        until=time.monotonic()+5.;stable=None;last_error='no data';v=b=None
        while time.monotonic()<until:
            rclpy.spin_once(n,timeout_sec=.025)
            try:v,b=read()
            except (KeyError,RuntimeError) as ex:stable=None;last_error=str(ex);continue
            if stable is None:stable=time.monotonic()
            if time.monotonic()-stable>=.5:break
        else:raise RuntimeError('preflight failed: '+last_error)
        print(f'PARKED OWNER FULL BRAKE CONFIRMED | ego speed={v:.5f} km/h | ego brake={b:.3f}',flush=True)
        if v>=.18 or b<.9:
            print('Only if visually paused, clear, and simulator-only: ESC ONCE now. Existing full brake stays active. Do not press accelerator. Observer will request Pause within 8 seconds.',flush=True)
        else:print('Already stationary; do not press ESC.',flush=True)
        end=time.monotonic()+8.;good=None;last_print=0.
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.025);v,b=read();now=time.monotonic()
            if now-last_print>=.5:print(f'ego speed={v:.5f} km/h | brake={b:.3f}',flush=True);last_print=now
            if v<.18 and b>=.9:
                if good is None:good=now
                if now-good>=.5:
                    request_pause()
                    if latch.read_bytes()!=original:raise RuntimeError('latch changed')
                    print('PARKED_SETTLE: PASS | LATCH PRESERVED | NO DRIVE AUTHORIZATION',flush=True);result=0;break
            else:good=None
        if result:raise RuntimeError('stationary full brake not confirmed within recovery window')
    except (Exception,KeyboardInterrupt) as ex:
        print('RECOVERY FAILED:',str(ex),flush=True)
        try:
            r=pause(type_pb2.Empty(),timeout=1.0);print('PAUSE_ACK:',r.status==enum_pb2.STATUS_CODE_SUCCESS,flush=True)
        except Exception as pe:print('PAUSE ERROR:',str(pe),flush=True)
        print('KEEP MORAI VISIBLY PAUSED; DO NOT RETRY AUTOMATICALLY.',flush=True)
    finally:
        if n is not None:n.destroy_node()
        if initialized:rclpy.try_shutdown()
        channel.close();os.close(fd)
    return result
if __name__=='__main__':sys.exit(main())
