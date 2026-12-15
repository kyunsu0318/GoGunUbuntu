#!/usr/bin/env python3
"""MORAI simulator only. Persistent brake-only standby for the PARKED V5.
No drive approval, no acceleration, no latch removal, no forced process termination.
Not a verified moving-vehicle fallback or a replacement for the existing guard.
"""
import argparse, fcntl, json, math, os, signal, time
from pathlib import Path

HOME=Path.home()
STATE=HOME/'morai_ws/state'
PARKED=HOME/'morai_ws/tools/morai_vehicle_interface_v5_city30_integrated_parked.py'
STAGE=HOME/'city30_integration_stage'
NAME='city30_parked_brake_standby'
CTRL='/ctrl_cmd'

def require(x,msg):
    if not x: raise RuntimeError(msg)

def identity(pid):
    try:
        proc=Path('/proc')/str(pid)
        stat=(proc/'stat').read_text().rsplit(')',1)[1].split()
        if stat[0]=='Z': return None
        return stat[19]  # /proc stat field 22: starttime
    except (OSError,IndexError): return None

def parked_owners():
    result=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit(): continue
        try:
            if p.stat().st_uid!=os.getuid(): continue
            a=[os.fsdecode(x) for x in (p/'cmdline').read_bytes().split(b'\0') if x]
            if not a or not Path(a[0]).name.startswith('python'): continue
            cwd=Path(os.readlink(p/'cwd'))
            if any((cwd/x).resolve()==PARKED.resolve() for x in a[1:] if x.endswith('.py')):
                token=identity(int(p.name))
                if token is not None: result.append((int(p.name),token))
        except (OSError,RuntimeError): continue
    return result

def eligible(dead, owners, publishers, simulator):
    return dead and owners==0 and publishers==0 and simulator

def selftest():
    assert eligible(True,0,0,True)
    assert not eligible(False,0,0,True)
    assert not eligible(True,1,0,True)
    assert not eligible(True,0,1,True)
    assert not eligible(True,0,0,False)
    print('STANDBY POLICY: 5 PASS')

def run():
    require(os.environ.get('ROS_DOMAIN_ID')=='0','sim domain 0 required')
    require(PARKED.is_file(),'parked candidate not present')
    reports=sorted((STAGE/'stage4').glob('*/report.json'), key=lambda p:p.parent.name)
    require(bool(reports),'stage4 report missing')
    report=json.loads(reports[-1].read_text())
    require(report.get('parked_candidate_started') is True and report.get('drive_authorized') is False,'stage4 not verified')
    STATE.mkdir(parents=True,exist_ok=True)
    status=STAGE/'parked_brake_standby_status.json'
    ownfd=os.open(str(STATE/'city30_parked_brake_standby.lock'),os.O_CREAT|os.O_RDWR,0o600)
    outfd=None; node=None; pub=None; active=False; running=True
    last_state=None; last_report=0.; sent=0; last_cmd=None; last_brake=None
    def state(label, **extra):
        nonlocal last_state,last_report
        now=time.monotonic()
        if label!=last_state or now-last_report>=2:
            data=dict(state=label,pid=os.getpid(),brake_messages_sent=sent,drive_authorized=False,moving_brake_verified=False,**extra)
            tmp=status.with_suffix('.tmp');tmp.write_text(json.dumps(data,indent=2));os.replace(tmp,status)
            if label!=last_state: print(label,extra,flush=True)
            last_state=label;last_report=now
    def stop(*_):
        nonlocal running
        if active:
            print('BRAKE OWNER ACTIVE: keep simulator stopped; controlled handoff required',flush=True)
        else: running=False
    def on_ctrl(m):
        nonlocal last_cmd,last_brake
        last_cmd=time.monotonic()
        last_brake=(m.longl_cmd_type==1 and m.brake>=.99 and m.accel==0 and m.velocity==0 and m.acceleration==0)
    try:
        fcntl.flock(ownfd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile,ReliabilityPolicy
        from morai_ros2_msgs.msg import CtrlCmd
        rclpy.init();node=Node(NAME)
        node.create_subscription(CtrlCmd,CTRL,on_ctrl,QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT))
        def eps():return node.get_publishers_info_by_topic(CTRL)
        def sim():
            subs=node.get_subscriptions_info_by_topic(CTRL)
            return sum(e.node_name.lower()=='moraisimnode' and e.node_namespace=='/' for e in subs)==1
        def v5():
            p=eps();return len(p)==1 and p[0].node_name=='morai_vehicle_interface_v5' and p[0].node_namespace=='/'
        deadline=time.monotonic()+8
        owners=[]
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            owners=parked_owners()
            if len(owners)==1 and sim() and v5() and last_cmd is not None and time.monotonic()-last_cmd<.5 and last_brake:break
        else:raise RuntimeError('parked V5, brake feedback or simulator endpoint not verified')
        pid,token=owners[0]
        print('MONITORED PARKED V5:',pid,flush=True)
        signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
        # Never steal a live/hung owner's lock. After process exit, only acquire an empty output.
        while running and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.025)
            now=time.monotonic()
            if not active:
                dead=identity(pid)!=token
                if not dead:
                    state('STANDBY_ARMED' if v5() and sim() and last_cmd is not None and now-last_cmd<.6 and last_brake else 'OWNER_HEALTH_UNCONFIRMED_NO_TAKEOVER',owner_pid=pid)
                    continue
                state('OWNER_EXITED_WAITING_EXCLUSIVE_OUTPUT',owner_pid=pid)
                if not eligible(dead,len(parked_owners()),len(eps()),sim()):continue
                if outfd is None:outfd=os.open(str(STATE/'kcity_output_owner.lock'),os.O_CREAT|os.O_RDWR,0o600)
                try:fcntl.flock(outfd,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:continue
                if not eligible(identity(pid)!=token,len(parked_owners()),len(eps()),sim()):
                    fcntl.flock(outfd,fcntl.LOCK_UN);continue
                pub=node.create_publisher(CtrlCmd,CTRL,10);active=True
            p=eps()
            if len(p)==1 and p[0].node_name==NAME and p[0].node_namespace=='/' and sim():
                m=CtrlCmd();m.header.stamp=node.get_clock().now().to_msg();m.longl_cmd_type=1
                m.velocity=0.;m.acceleration=0.;m.accel=0.;m.brake=1.;m.front_steer=0.;m.rear_steer=0.
                pub.publish(m);sent+=1
                state('INDEPENDENT_BRAKE_PUBLISHING',owner_pid=pid)
            else:state('BRAKE_OUTPUT_UNCONFIRMED',owner_pid=pid)
            time.sleep(.025)
    finally:
        if node is not None:
            if pub is not None:node.destroy_publisher(pub)
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
        if outfd is not None:os.close(outfd)
        os.close(ownfd)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--self-test',action='store_true');p.add_argument('--parked-sim-only',action='store_true');a=p.parse_args()
    if a.self_test:selftest()
    elif a.parked_sim_only:run()
    else:p.error('specify --self-test or --parked-sim-only')
