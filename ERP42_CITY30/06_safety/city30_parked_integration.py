#!/usr/bin/env python3
"""MORAI SIM ONLY: parked deployment of independent-veto V5. No drive commands or latch changes."""
import argparse, ast, fcntl, hashlib, json, math, os, signal, subprocess, sys, time
from pathlib import Path

HOME=Path.home()
TOOLS=HOME/'morai_ws/tools'
STAGE=HOME/'city30_integration_stage'
LOCK=HOME/'morai_ws/state/kcity_output_owner.lock'
LIVE=TOOLS/'morai_vehicle_interface_v5_city30_deploy.py'
INTEGRATED=TOOLS/'morai_vehicle_interface_v5_city30_integrated_parked.py'
BRAKE_NAME='city30_stationary_brake_owner'
CTRL='/ctrl_cmd'
EGO='/ego_vehicle_status'

def require(ok, text):
    if not ok: raise RuntimeError(text)

def digest(path):
    return hashlib.sha256(path.read_text().rstrip('\n').encode()).hexdigest()

def cmdline(pid):
    try: return [os.fsdecode(x) for x in Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0') if x]
    except OSError: return []

def owner_pids():
    result=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit(): continue
        args=cmdline(p.name)
        if not args or not Path(args[0]).name.startswith('python'): continue
        try:
            cwd=Path(os.readlink(p/'cwd'))
            if any((cwd/a).resolve() in {LIVE.resolve(), INTEGRATED.resolve()} for a in args[1:] if a.endswith('.py')):
                result.append(int(p.name))
        except OSError: pass
    return result

def brake_only(msg):
    return (msg.longl_cmd_type==1 and msg.brake>=.99 and msg.velocity==0.0
            and msg.accel==0.0 and msg.acceleration==0.0 and msg.front_steer==0.0 and msg.rear_steer==0.0)

def speed(msg):
    v=msg.velocity
    return math.hypot(v.x,v.y,v.z)

def atomic(path, data):
    tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(data,indent=2));os.replace(tmp,path)

def standby(folder):
    require(os.environ.get("ROS_DOMAIN_ID")=="0" and (folder/"restore_command.json").is_file(), "standby requires simulator handoff record")
    import rclpy
    from rclpy.node import Node
    from morai_ros2_msgs.msg import CtrlCmd
    rclpy.init(); node=Node(BRAKE_NAME)
    fd=None;pub=None;running=True;sent=0
    def stop(*_):
        nonlocal running
        running=False
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    try:
        LOCK.parent.mkdir(parents=True,exist_ok=True)
        fd=os.open(str(LOCK),os.O_RDWR|os.O_CREAT,0o600)
        atomic(folder/'standby.json',{'state':'WAITING','pid':os.getpid()})
        # No publisher until the old process is gone, the lock is acquired, and DDS sees no owner.
        deadline=time.monotonic()+45
        while running and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if owner_pids() or node.count_publishers(CTRL)!=0: continue
            if not any(e.node_name.lower()=="moraisimnode" for e in node.get_subscriptions_info_by_topic(CTRL)): continue
            try: fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError: continue
            if owner_pids() or node.count_publishers(CTRL)!=0:
                fcntl.flock(fd,fcntl.LOCK_UN);continue
            pub=node.create_publisher(CtrlCmd,CTRL,10);break
        require(pub is not None,'brake owner could not acquire exclusive output')
        atomic(folder/'standby.json',{'state':'ACQUIRED','pid':os.getpid()})
        while running and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.02)
            eps=node.get_publishers_info_by_topic(CTRL)
            if len(eps)==1 and eps[0].node_name==BRAKE_NAME and eps[0].node_namespace=='/':
                msg=CtrlCmd();msg.header.stamp=node.get_clock().now().to_msg()
                msg.longl_cmd_type=1;msg.velocity=0.0;msg.acceleration=0.0;msg.accel=0.0;msg.brake=1.0;msg.front_steer=0.0;msg.rear_steer=0.0
                require(brake_only(msg),'invalid brake contract');pub.publish(msg);sent+=1
            if sent and sent%20==0:
                atomic(folder/'standby.json',{'state':'BRAKING','pid':os.getpid(),'sent':sent})
            time.sleep(.025)
    finally:
        if pub is not None: node.destroy_publisher(pub)
        if fd is not None: os.close(fd)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


def run():
    require(os.environ.get('ROS_DOMAIN_ID')=='0','live simulator domain 0 required')
    first=json.loads((STAGE/'report.json').read_text());second=json.loads((STAGE/'stage2/report.json').read_text())
    require(len(first['offline_tests_passed'])==47 and len(second['offline_checks'])==25 and second['isolated_ros_test_passed'] is True,'stages 1/2 not passed')
    for rel,h in first['source_hashes'].items(): require(digest(TOOLS/rel)==h,'source changed: '+rel)
    # Candidate is a parked deployment, not a driving release.
    candidate=STAGE/'NOT_FOR_LIVE_USE'/LIVE.name
    require(digest(candidate)==first['staged_hashes'][LIVE.name],'candidate hash mismatch')
    text=candidate.read_text()
    anchor='        self.declare_parameter("maintenance_hold", True)'
    require(text.count(anchor)==1,'candidate hold declaration changed')
    text=text.replace(anchor,anchor+"\n        from rcl_interfaces.msg import SetParametersResult\n        if self.get_parameter('maintenance_hold').value is not True:\n            raise RuntimeError('PARKED_BUILD_REQUIRES_HOLD')\n        self.add_on_set_parameters_callback(lambda params: SetParametersResult(successful=all(p.name != 'maintenance_hold' or p.value is True for p in params), reason='Parked build: hold cannot be released'))",1)
    compile(text,str(INTEGRATED),'exec')
    if INTEGRATED.exists():
        require(INTEGRATED.read_text()==text,'existing parked candidate differs')
    else:
        with INTEGRATED.open('x') as f: f.write(text)
    folder=STAGE/'stage4'/str(time.time_ns());folder.mkdir(parents=True)
    # Reuse the already validated safe-stop preflight only, not the recovery main.
    recovery=TOOLS/'restore_obstacle_components.py';tree=ast.parse(recovery.read_text())
    require(isinstance(tree.body[-1],ast.Try),'unexpected recovery script structure')
    tree.body=tree.body[:-1];ctx={'__name__':'city30_stationary_preflight'}
    exec(compile(tree,str(recovery),'exec'),ctx)
    n=ctx['n'];rclpy=ctx['rclpy'];spin=ctx['spin'];wait=ctx['wait_for'];safe=ctx['safe_stop']
    child=None;old_stopped=False;restored=False;old=None;replacement=None;out={}
    def endpoint(name):
        eps=n.get_publishers_info_by_topic(CTRL)
        return eps[0] if len(eps)==1 and eps[0].node_name==name and eps[0].node_namespace=='/' else None
    def sim_connected():
        return any(e.node_name.lower()=='moraisimnode' for e in n.get_subscriptions_info_by_topic(CTRL))
    def child_start(label):
        with (folder/(label+'.log')).open('a') as log:
            return subprocess.Popen([sys.executable,'-u',str(Path(__file__).resolve()),'--standby',str(folder)],stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    def start_original():
        new_args=[str(INTEGRATED) if x.endswith('.py') and (Path(cwd)/x).resolve()==LIVE.resolve() else x for x in args]
        require(new_args.count(str(INTEGRATED))==1,'cannot locate original script in command')
        new_env=env.copy()
        new_env['CYCLONEDDS_URI']=(HOME/'morai_ws/config/cyclonedds_city30.xml').as_uri()
        atomic(folder/'candidate_command.json',{'command':new_args,'cwd':cwd,'drive_authorized':False})
        with (folder/'v5_parked_candidate.log').open('a') as log:
            return subprocess.Popen(new_args,cwd=cwd,env=new_env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        spin(2);safe()
        require(sim_connected(),'MORAI simulator /ctrl_cmd subscriber not identified; no handoff')
        pids=owner_pids();require(len(pids)==1,'expected exactly one live V5 process')
        old=pids[0];args=cmdline(old);cwd=os.readlink(f'/proc/{old}/cwd')
        require(any(x.endswith('.py') and (Path(cwd)/x).resolve()==LIVE.resolve() for x in args),'original V5 not active; do not repeat deployment')
        env=dict(os.fsdecode(x).split('=',1) for x in Path(f'/proc/{old}/environ').read_bytes().split(b'\0') if b'=' in x)
        require(env.get('ROS_DOMAIN_ID','0')=='0','V5 domain mismatch')
        require(endpoint('morai_vehicle_interface_v5') is not None,'unexpected ctrl publisher')
        # Original startup default is hold=True; explicitly enforce it on restoration.
        args=[x for x in args]
        if '--ros-args' not in args: args+=['--ros-args']
        args+=['-p','maintenance_hold:=true']
        atomic(folder/'restore_command.json',{'pid':old,'command':args,'cwd':cwd})
        print('PREFLIGHT: PASS | SIMULATOR SUBSCRIBER: VERIFIED | V5 PID:',old,flush=True)
        child=child_start('brake_standby')
        require(wait(lambda:(folder/'standby.json').exists() and child.poll() is None,5),'standby startup failed')
        require(json.loads((folder/'standby.json').read_text())['pid']==child.pid,'unexpected standby')
        # One last stationary preflight immediately before graceful handover.
        safe();require(owner_pids()==[old] and endpoint('morai_vehicle_interface_v5') is not None and sim_connected(),'preflight changed')
        print('STANDBY READY | GRACEFUL STATIONARY HANDOFF',flush=True)
        os.kill(old,signal.SIGINT);old_stopped=True
        require(wait(lambda:not owner_pids() and endpoint(BRAKE_NAME) is not None and child.poll() is None,15),'standby did not acquire output')
        from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
        from rclpy.qos import QoSProfile,ReliabilityPolicy
        msgs=[];egos=[]
        n.create_subscription(CtrlCmd,CTRL,lambda m:msgs.append(m),QoSProfile(depth=20,reliability=ReliabilityPolicy.BEST_EFFORT))
        n.create_subscription(EgoVehicleStatus,EGO,lambda m:egos.append(m),QoSProfile(depth=20,reliability=ReliabilityPolicy.BEST_EFFORT))
        spin(.5);msgs.clear();egos.clear()
        # Two seconds of independently owned, brake-only output; no positive command at any stage.
        end=time.monotonic()+2.0
        while time.monotonic()<end:
            spin(.05)
            require(endpoint(BRAKE_NAME) is not None and child.poll() is None and sim_connected(),'exclusive brake output or simulator connection lost')
            require(all(brake_only(m) for m in msgs),'non-brake message detected')
            require(all(speed(m)<.05 for m in egos),'vehicle not stationary')
        require(len(msgs)>=10 and len(egos)>=10,'insufficient brake or ego feedback')
        out.update(brake_messages=len(msgs),ego_samples=len(egos),max_speed_kmh=max(map(speed,egos))*3.6,stationary_handoff_pass=True)
        atomic(folder/'report.json',dict(out,moving_brake_verified=False,drive_authorized=False,parked_candidate_started=False))
        print('STATIONARY BRAKE HANDOFF: PASS',out,flush=True)
        # Restore the original node in maintenance hold only, with no permission to drive.
        child.send_signal(signal.SIGINT)
        require(wait(lambda:child.poll() is not None and n.count_publishers(CTRL)==0,10),'standby release incomplete')
        replacement=start_original()
        require(wait(lambda:replacement.poll() is None and endpoint('morai_vehicle_interface_v5') is not None,15),'parked candidate did not start')
        safe()
        for topic in ['/morai/kcity/independent_stop_request','/morai/kcity/safety_supervisor/status']:
            require(wait(lambda:any(e.node_name=='morai_vehicle_interface_v5' and e.node_namespace=='/' for e in n.get_subscriptions_info_by_topic(topic)),5),'missing safety subscription: '+topic)
        restored=True
        atomic(folder/'report.json',dict(out,moving_brake_verified=False,drive_authorized=False,parked_candidate_started=True))
        print('PARKED INTEGRATED V5 ACTIVE: PASS | MAINTENANCE HOLD: TRUE',flush=True)
    except BaseException as exc:
        print('STOPPED:',repr(exc),flush=True)
        if not old_stopped and child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)
        elif old_stopped and not restored:
            # Do not kill any uncertain owner or force a lock. If there is no surviving original/standby,
            # start a brake-only standby that will only acquire a free lock and empty DDS output.
            if not owner_pids() and (child is None or child.poll() is not None):
                child=child_start('brake_recovery')
            print('PARKED RECOVERY: keep simulator stopped; do not start driving. Standby PID:',getattr(child,'pid',None),flush=True)
        atomic(folder/'failure.json',{'error':repr(exc),'old_stop_requested':old_stopped,'parked_candidate_started':restored,'drive_authorized':False})
        raise
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        print('REPORT DIRECTORY:',folder,flush=True)
        print('MOVING BRAKE VERIFIED: NO | DRIVE AUTHORIZED: NO | RVIZ UNCHANGED',flush=True)

def selftest():
    from types import SimpleNamespace as N
    from dataclasses import make_dataclass,replace
    M=make_dataclass('M',[(k,float) for k in ['longl_cmd_type','brake','velocity','accel','acceleration','front_steer','rear_steer']]);m=M(1,1,0,0,0,0,0)
    require(brake_only(m),'full brake rejected')
    for k,v in [('longl_cmd_type',2),('brake',0.9),('velocity',1),('accel',1),('acceleration',1),('front_steer',1),('rear_steer',1),('brake',float('nan'))]:require(not brake_only(replace(m,**{k:v})),'unsafe message accepted: '+k)
    require(speed(N(velocity=N(x=0,y=0,z=0)))==0,'speed')
    print('OFFLINE BRAKE CONTRACT: 10 PASS')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--stationary-sim-only',action='store_true');p.add_argument('--standby',type=Path);p.add_argument('--self-test',action='store_true');a=p.parse_args()
    if a.self_test:selftest()
    elif a.standby is not None:standby(a.standby)
    elif a.stationary_sim_only:run()
    else:p.error('use --self-test or --stationary-sim-only; MORAI simulator only')
