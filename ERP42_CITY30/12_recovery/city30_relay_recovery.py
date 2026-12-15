#!/usr/bin/env python3
"""MORAI-only parked relay recovery supervisor. No drive commands or latch reset.
Reuses the exact brake-only relay script already installed. Never takes over a live
publisher or forcibly terminates any process. Does not establish moving failover.
"""
import argparse, hashlib, json, math, os, signal, subprocess, sys, time, fcntl
from pathlib import Path
H=Path.home(); S=H/'city30_integration_stage'; L=H/'morai_ws/state/kcity_independent_stop_latch_v1.json'
BASE=S/'parked_single_writer/1797169822776301827'; NAME='city30_parked_single_writer'; TOP='/ctrl_cmd'

def req(ok, reason):
    if not ok: raise RuntimeError(reason)

def identity(pid):
    try:
        p=Path('/proc')/str(pid)
        if p.stat().st_uid!=os.getuid(): return None
        s=(p/'stat').read_text().rsplit(')',1)[1].split()
        return None if s[0]=='Z' else s[19]
    except (OSError,IndexError): return None

def brake(m):
    return m.longl_cmd_type==1 and (m.velocity,m.accel,m.acceleration,m.brake,m.front_steer,m.rear_steer)==(0.,0.,0.,1.,0.,0.)

def eligible(dead, owners, subs, parked, latch_ok):
    return dead and owners==[] and subs==1 and parked and latch_ok

def atomic(p, d):
    t=p.with_suffix('.tmp'); t.write_text(json.dumps(d,indent=2)); os.replace(t,p)

def run():
    req(os.getenv('ROS_DOMAIN_ID')=='0' and os.getenv('ROS_LOCALHOST_ONLY')=='0','sim domain required')
    original=L.read_bytes(); req(json.loads(original).get('blocked') is True,'stop latch required')
    report=json.loads((BASE/'report.json').read_text()); req(report['parked_single_writer_pass'] and not report['drive_authorized'],'invalid parked report')
    pid=int(report['relay_pid']); token=identity(pid); req(token is not None,'original relay not running; manual review required')
    proc=Path('/proc')/str(pid); args=[os.fsdecode(x) for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
    req('--relay' in args and args[-1]==str(BASE),'unexpected relay command')
    i=args.index('--relay'); req(i>=2,'unexpected argv')
    script=(Path(os.readlink(proc/'cwd'))/args[i-1]).resolve(); req(script.name=='city30_parked_single_writer.py','unexpected relay source')
    req(hashlib.sha256(script.read_bytes()).hexdigest()==EXPECTED_SOURCE_SHA,'relay source differs from uploaded verified copy')
    folder=S/'relay_recovery'; folder.mkdir(parents=True,exist_ok=True)
    lock=os.open(str(folder/'supervisor.lock'),os.O_CREAT|os.O_RDWR,0o600)
    n=None; child=None; running=True; last_state=None; last_write=0.; sample={}; launched=False
    def stop(*_):
        nonlocal running
        running=False
    def record(state, **kw):
        nonlocal last_state,last_write
        now=time.monotonic()
        if state!=last_state or now-last_write>=2:
            atomic(folder/'status.json',dict(state=state,monitor_pid=os.getpid(),relay_pid=pid,drive_authorized=False,**kw))
            if state!=last_state: print(state,kw,flush=True)
            last_state=state; last_write=now
    try:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
        from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
        from tier4_control_msgs.msg import IsPaused
        from autoware_adapi_v1_msgs.msg import OperationModeState
        from std_msgs.msg import Bool
        rclpy.init(args=[]); n=Node('city30_parked_relay_recovery')
        signal.signal(signal.SIGINT,stop); signal.signal(signal.SIGTERM,stop)
        def sub(k,cls,topic,transient=False):
            q=QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT if k in ('ego','cmd') else ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL if transient else DurabilityPolicy.VOLATILE)
            return n.create_subscription(cls,topic,lambda m:sample.update({k:(time.monotonic(),m)}),q)
        subs=[sub('ego',EgoVehicleStatus,'/ego_vehicle_status'),sub('cmd',CtrlCmd,TOP),sub('pause',IsPaused,'/control/vehicle_cmd_gate/is_paused',True),sub('op',OperationModeState,'/system/operation_mode/state',True),sub('gate',OperationModeState,'/control/vehicle_cmd_gate/operation_mode',True),sub('stop',Bool,'/morai/kcity/independent_stop_request',True)]
        def pubs(): return [(e.node_namespace,e.node_name) for e in n.get_publishers_info_by_topic(TOP)]
        def simulator(): return sum(e.node_namespace=='/' and e.node_name=='MoraiSimNode' for e in n.get_subscriptions_info_by_topic(TOP))
        def fresh(k,sec=.6): return k in sample and time.monotonic()-sample[k][0]<sec
        def latch_ok():
            try:return L.read_bytes()==original
            except OSError:return False
        def parked():
            if not all(k in sample for k in ('ego','pause','op','gate','stop')) or not all(fresh(k) for k in ('ego','gate','stop')):return False
            e=sample['ego'][1]; v=e.velocity
            return (math.hypot(v.x,v.y,v.z)*3.6<.18 and math.isfinite(e.brake) and e.brake>=.9 and sample['pause'][1].data is True and sample['stop'][1].data is True and all(sample[k][1].mode==1 and not sample[k][1].is_autoware_control_enabled and not sample[k][1].is_in_transition for k in ('op','gate')) and all(n.count_publishers(t)==1 for t in ('/control/vehicle_cmd_gate/is_paused','/system/operation_mode/state','/control/vehicle_cmd_gate/operation_mode','/morai/kcity/independent_stop_request')))
        def healthy():return identity(pid)==token and pubs()==[('/',NAME)] and simulator()==1 and fresh('cmd') and brake(sample['cmd'][1]) and parked() and latch_ok()
        end=time.monotonic()+8
        while running and time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.05)
            if healthy():break
        else:raise RuntimeError('parked recovery preconditions not met; no change made')
        record('RECOVERY_ARMED',original_relay=pid)
        while running and rclpy.ok():
            rclpy.spin_once(n,timeout_sec=.05)
            if not latch_ok():record('LATCH_CHANGED_REVIEW_REQUIRED');break
            if healthy():record('RECOVERY_ARMED',recovered=launched);continue
            if identity(pid)==token:
                record('OWNER_ALIVE_UNCONFIRMED_NO_TAKEOVER',operator_action='If motion or brake loss, pause MORAI manually');continue
            if launched:
                record('RECOVERED_OWNER_EXITED_MANUAL_REVIEW');break
            if not eligible(True,pubs(),simulator(),parked(),latch_ok()):
                record('OWNER_EXITED_WAITING_PARKED_EMPTY_GRAPH');continue
            # Existing relay acquires the same output-owner flock and independently checks empty graph.
            attempt=folder/str(time.time_ns()); attempt.mkdir(); atomic(attempt/'handoff.json',dict(recovery=True,old_pid=pid,drive_authorized=False,latch_sha256=hashlib.sha256(original).hexdigest()))
            req(hashlib.sha256(script.read_bytes()).hexdigest()==EXPECTED_SOURCE_SHA,'relay source changed')
            req(identity(pid)!=token and eligible(True,pubs(),simulator(),parked(),latch_ok()),'recovery conditions changed')
            with (attempt/'relay.log').open('a') as log:
                child=subprocess.Popen([sys.executable,'-u',str(script),'--relay',str(attempt)],stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            pid=child.pid; token=identity(pid); launched=True
            record('BRAKE_ONLY_RECOVERY_STARTED',report=str(attempt))
            deadline=time.monotonic()+30
            while running and time.monotonic()<deadline and child.poll() is None:
                rclpy.spin_once(n,timeout_sec=.05)
                if healthy():break
            if not healthy():record('RECOVERY_NOT_CONFIRMED_MANUAL_REVIEW');break
    finally:
        # A recovered brake relay is never stopped by this monitor.
        if n is not None:n.destroy_node();rclpy.try_shutdown()
        os.close(lock)

def selftest():
    from types import SimpleNamespace as N
    assert eligible(True,[],1,True,True)
    for a in [(False,[],1,True,True),(True,[('/',NAME)],1,True,True),(True,[],0,True,True),(True,[],2,True,True),(True,[],1,False,True),(True,[],1,True,False)]:assert not eligible(*a)
    m=N(longl_cmd_type=1,velocity=0.,accel=0.,acceleration=0.,brake=1.,front_steer=0.,rear_steer=0.)
    assert brake(m);m.velocity=1.;assert not brake(m)
    print('9 policy checks passed; no ROS execution')

EXPECTED_SOURCE_SHA='b16218e6ca7723d351b4370a1a74ceab13f797e7e3fbb682fd0518e94fc960e3'
if __name__=='__main__':
    p=argparse.ArgumentParser(); g=p.add_mutually_exclusive_group(required=True);g.add_argument('--parked-sim-only',action='store_true');g.add_argument('--self-test',action='store_true');a=p.parse_args();selftest() if a.self_test else run()
