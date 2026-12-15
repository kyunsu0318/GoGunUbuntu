#!/usr/bin/env python3
"""MORAI simulator, PARKED ONLY. Separate actual V5 final-command producer and
brake-only output owner. Existing latch/guard/supervisor unchanged. No drive path.
Run --parked-sim-only with simulator visibly stationary. Not a driving release.
"""
import argparse, ast, fcntl, hashlib, json, math, os, signal, subprocess, sys, time
from pathlib import Path
H=Path.home(); T=H/'morai_ws/tools'; S=H/'city30_integration_stage'; STATE=H/'morai_ws/state'
SRC=S/'single_writer_integration/NOT_FOR_LIVE_USE'; OLD=T/'morai_vehicle_interface_v5_city30_integrated_parked.py'
NEW=T/'morai_vehicle_interface_v5_city30_parked_producer.py'
LATCH=STATE/'kcity_independent_stop_latch_v1.json'; LOCK=STATE/'kcity_output_owner.lock'
INPUT='/morai/city30/validated_final_cmd'; OUTPUT='/ctrl_cmd'; NAME='city30_parked_single_writer'

def require(ok,msg):
    if not ok: raise RuntimeError(msg)
def digest(s):return hashlib.sha256(s.rstrip('\n').encode()).hexdigest()
def replace(s,a,b):
    require(s.count(a)==1,'source anchor mismatch: '+a);return s.replace(a,b,1)
def atomic(p,data):
    q=p.with_suffix('.tmp');q.write_text(json.dumps(data,indent=2));os.replace(q,p)
def brake(m):
    return m.longl_cmd_type==1 and (m.velocity,m.accel,m.acceleration,m.brake,m.front_steer,m.rear_steer)==(0.,0.,0.,1.,0.,0.)
def token(pid):
    try:
        a=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split();return None if a[0]=='Z' else a[19]
    except (OSError,IndexError):return None
def args(pid):
    return [os.fsdecode(x) for x in Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0') if x]
def env(pid):return dict(os.fsdecode(x).split('=',1) for x in Path(f'/proc/{pid}/environ').read_bytes().split(b'\0') if b'=' in x)
def owners(path=None,name=None):
    out=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:
            if p.stat().st_uid!=os.getuid():continue
            pid=int(p.name);a=args(pid)
            if not a or not Path(a[0]).name.startswith('python'):continue
            cwd=Path(os.readlink(p/'cwd'))
            found=any((cwd/x).resolve()==path.resolve() if path else Path(x).name==name for x in a[1:] if x.endswith('.py'))
            if found and token(pid):out.append(pid)
        except (OSError,RuntimeError):pass
    return out

def producer_text(s):
    s=replace(s,"if os.environ.get('ROS_DOMAIN_ID') != '91' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':", "if os.environ.get('ROS_DOMAIN_ID') != '0' or os.environ.get('ROS_LOCALHOST_ONLY') != '0':")
    s=replace(s,"raise RuntimeError('ISOLATED LAB ONLY')","raise RuntimeError('PARKED SIMULATOR DOMAIN ONLY')")
    require(s.count('/city30_integrated_lab/validated_final_cmd')==2,'private topic anchors')
    s=s.replace('/city30_integrated_lab/validated_final_cmd',INPUT)
    s=replace(s,"'/city30_integrated_lab/actuator_output'",repr(OUTPUT))
    s=replace(s,"'city30_integrated_lab_relay'",repr(NAME))
    s=replace(s,'        from rcl_interfaces.msg import SetParametersResult\n','        if self.get_parameter("maintenance_hold").value is not True:\n            raise RuntimeError("PARKED HOLD REQUIRED")\n        from rcl_interfaces.msg import SetParametersResult\n')
    compile(s,str(NEW),'exec');return s

def relay(folder):
    require(os.getenv('ROS_DOMAIN_ID')=='0' and os.getenv('ROS_LOCALHOST_ONLY')=='0','sim domain required')
    require((folder/'handoff.json').is_file(),'handoff record missing')
    import rclpy
    from rclpy.node import Node
    from morai_ros2_msgs.msg import CtrlCmd
    rclpy.init(args=[]);n=Node(NAME);pub=None;fd=None;running=True;received=0;last=None;sent=0
    def on_cmd(m):
        nonlocal received,last
        received+=1;last=time.monotonic()
    def stop(*_):
        nonlocal running
        # While owning output, a controlled, parked handoff is required.
        if pub is None:running=False
        else:print('OUTPUT OWNER ACTIVE: controlled parked handoff required',flush=True)
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    sub=n.create_subscription(CtrlCmd,INPUT,on_cmd,1)
    def sim():return sum(e.node_name.lower()=='moraisimnode' and e.node_namespace=='/' for e in n.get_subscriptions_info_by_topic(OUTPUT))==1
    def empty():return n.count_publishers(OUTPUT)==0
    try:
        fd=os.open(str(LOCK),os.O_RDWR|os.O_CREAT,0o600)
        atomic(folder/'relay.json',{'state':'WAITING','pid':os.getpid()})
        deadline=time.monotonic()+25
        while running and time.monotonic()<deadline:
            rclpy.spin_once(n,timeout_sec=.03)
            if not (sim() and empty()):continue
            try:fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:continue
            if not (sim() and empty()):fcntl.flock(fd,fcntl.LOCK_UN);continue
            pub=n.create_publisher(CtrlCmd,OUTPUT,10);break
        require(pub is not None,'relay could not acquire output')
        last_write=0.
        while running and rclpy.ok():
            rclpy.spin_once(n,timeout_sec=.005)
            eps=n.get_publishers_info_by_topic(OUTPUT)
            good=len(eps)==1 and eps[0].node_name==NAME and eps[0].node_namespace=='/' and sim()
            if good:
                m=CtrlCmd();m.header.stamp=n.get_clock().now().to_msg();m.longl_cmd_type=1
                m.velocity=m.accel=m.acceleration=m.front_steer=m.rear_steer=0.;m.brake=1.
                require(brake(m),'invalid brake contract');pub.publish(m);sent+=1
            now=time.monotonic()
            if now-last_write>.4:
                atomic(folder/'relay.json',{'state':'BRAKE_ONLY' if good else 'OUTPUT_UNCONFIRMED','pid':os.getpid(),'sent':sent,'private_received':received,'private_fresh':last is not None and now-last<.25,'drive_authorized':False});last_write=now
            time.sleep(.025)
    finally:
        if pub is not None:n.destroy_publisher(pub)
        if fd is not None:os.close(fd)
        n.destroy_node();rclpy.try_shutdown()

def run():
    require(os.getenv('ROS_DOMAIN_ID')=='0' and os.getenv('ROS_LOCALHOST_ONLY')=='0','sim domain required')
    require(LATCH.is_file(),'expected preserved latch absent; review required')
    latch_bytes=LATCH.read_bytes();latch=json.loads(latch_bytes);require(latch.get('blocked') is True,'latch not blocked')
    report=json.loads((SRC/'report.json').read_text());require(len(report['checks'])==31 and report['drive_authorized'] is False,'stage evidence missing')
    for name,h in report['files'].items():require(digest((SRC/name).read_text())==h,'staged file changed: '+name)
    require(digest((T/'morai_command_converter.py').read_text())==report['files']['morai_command_converter.py'],'converter changed')
    base=json.loads((S/'report.json').read_text());recovery=T/'restore_obstacle_components.py'
    require(digest(recovery.read_text())==base['source_hashes'][recovery.name],'preflight source changed')
    for name in ('kcity_independent_stop_guard_v1.py','kcity_safety_supervisor_v1.py'):
        require(digest((T/name).read_text())==base['source_hashes'][name],'safety source changed: '+name)
    text=producer_text((SRC/'city30_v5_final_output_lab.py').read_text())
    if NEW.exists():require(NEW.read_text()==text,'existing producer differs')
    else:NEW.write_text(text)
    folder=S/'parked_single_writer'/str(time.time_ns());folder.mkdir(parents=True)
    tree=ast.parse(recovery.read_text());require(isinstance(tree.body[-1],ast.Try),'preflight structure');tree.body=tree.body[:-1]
    ctx={'__name__':'parked_single_writer_preflight'};exec(compile(tree,str(recovery),'exec'),ctx)
    n=ctx['n'];rclpy=ctx['rclpy'];spin=ctx['spin'];wait=ctx['wait_for'];safe=ctx['safe_stop']
    child=None;producer=None;old=None;old_token=None;old_stopped=False;old_args=None;old_env=None;cwd=None;standby_pid=None;standby_stopped=False
    def endpoint(topic,name):
        eps=n.get_publishers_info_by_topic(topic);return len(eps)==1 and eps[0].node_name==name and eps[0].node_namespace=='/'
    def sim():return sum(e.node_name.lower()=='moraisimnode' and e.node_namespace=='/' for e in n.get_subscriptions_info_by_topic(OUTPUT))==1
    def start(cmd,log,environment=None,workdir=None):
        with (folder/log).open('a') as f:return subprocess.Popen(cmd,env=environment,cwd=workdir,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
    def signal_exact(pid,starttime,sig):
        require(token(pid)==starttime,'process identity changed');os.kill(pid,sig)
    try:
        spin(1.5);safe();require(sim() and endpoint(OUTPUT,'morai_vehicle_interface_v5'),'unexpected simulator/owner')
        pids=owners(path=OLD);require(len(pids)==1 and not owners(path=NEW),'parked V5 owner mismatch')
        old=pids[0];old_token=token(old);old_args=args(old);old_env=env(old);cwd=os.readlink(f'/proc/{old}/cwd')
        require(old_env.get('ROS_DOMAIN_ID','0')=='0','old owner domain mismatch')
        guards=owners(name='kcity_independent_stop_guard_v1.py');require(len(guards)==1,'guard process not unique')
        require(not any(env(guards[0]).get(k)=='ARMED_SIM_ONLY' for k in ('KCITY_FAILOVER_STATIONARY_TEST','KCITY_MOVING_FAILOVER_SIM_ONLY')),'guard failover test active')
        st=json.loads((S/'parked_brake_standby_status.json').read_text());standby_pid=int(st['pid']);st_token=token(standby_pid)
        require(st['state']=='STANDBY_ARMED' and st['owner_pid']==old and st_token and owners(name='city30_brake_standby.py')==[standby_pid],'old standby not in expected state')
        atomic(folder/'handoff.json',{'old_pid':old,'old_command':old_args,'old_cwd':cwd,'latch_sha256':hashlib.sha256(latch_bytes).hexdigest(),'drive_authorized':False})
        print('PARKED PREFLIGHT: PASS | LATCH PRESERVED',flush=True)
        # Retire only the waiting standby, not an active brake owner. V5 still braking.
        signal_exact(standby_pid,st_token,signal.SIGTERM)
        require(wait(lambda:token(standby_pid)!=st_token,5),'old standby did not retire');standby_stopped=True
        require(token(old)==old_token and endpoint(OUTPUT,'morai_vehicle_interface_v5'),'old owner changed')
        child=start([sys.executable,'-u',str(Path(__file__).resolve()),'--relay',str(folder)],'relay.log')
        require(wait(lambda:(folder/'relay.json').exists() and child.poll() is None,5),'new relay not waiting')
        require(token(old)==old_token and endpoint(OUTPUT,'morai_vehicle_interface_v5') and sim(),'handoff conditions changed')
        signal_exact(old,old_token,signal.SIGINT);old_stopped=True
        require(wait(lambda:token(old)!=old_token and child.poll() is None and endpoint(OUTPUT,NAME),15),'relay ownership not established')
        print('RELAY SINGLE OUTPUT OWNER: PASS',flush=True)
        newenv=old_env.copy();newenv.update(ROS_DOMAIN_ID='0',ROS_LOCALHOST_ONLY='0',CYCLONEDDS_URI=(H/'morai_ws/config/cyclonedds_city30.xml').as_uri())
        producer=start([sys.executable,'-u',str(NEW)],'producer.log',newenv,str(T))
        require(wait(lambda:producer.poll() is None and endpoint(INPUT,'morai_vehicle_interface_v5'),10),'private producer not established')
        from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
        from rclpy.qos import QoSProfile,ReliabilityPolicy
        outputs=[];priv=[];egos=[]
        q=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
        subs=[n.create_subscription(CtrlCmd,OUTPUT,outputs.append,q),n.create_subscription(CtrlCmd,INPUT,priv.append,q),n.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',egos.append,q)]
        spin(2.5)
        require(child.poll() is None and producer.poll() is None and endpoint(OUTPUT,NAME) and endpoint(INPUT,'morai_vehicle_interface_v5') and sim(),'endpoints not stable')
        require(len(outputs)>=10 and len(priv)>=10 and len(egos)>=10,'insufficient samples')
        require(all(map(brake,outputs)) and all(map(brake,priv)),'non-brake message observed')
        maxspeed=max(math.hypot(m.velocity.x,m.velocity.y,m.velocity.z)*3.6 for m in egos)
        require(maxspeed<.18,'vehicle not stationary')
        safe();require(LATCH.read_bytes()==latch_bytes,'latch changed')
        data={'relay_pid':child.pid,'producer_pid':producer.pid,'public_brakes':len(outputs),'private_brakes':len(priv),'max_speed_kmh':maxspeed,'latch_preserved':True,'drive_authorized':False,'moving_brake_verified':False,'parked_single_writer_pass':True}
        atomic(folder/'report.json',data);print('PARKED SINGLE WRITER: PASS',data,flush=True)
    except BaseException as exc:
        print('HANDOFF ERROR:',repr(exc),flush=True)
        # If relay is alive, leave its brake-only output running. Never force its lock.
        # If old owner has exited and relay has also failed, restore old parked V5 only on empty graph.
        if old_stopped and old is not None and token(old)!=old_token and (child is None or child.poll() is not None):
            if producer is None or producer.poll() is not None:
                if wait(lambda:n.count_publishers(OUTPUT)==0,3) and sim() and not owners(path=OLD):
                    restored=start(old_args,'rollback_parked_v5.log',old_env,cwd)
                    print('PARKED V5 RESTORE STARTED:',restored.pid,flush=True)
        print('KEEP SIMULATOR STATIONARY; NO DRIVE COMMANDS',flush=True)
        atomic(folder/'failure.json',{'error':repr(exc),'old_stop_requested':old_stopped,'standby_retired':standby_stopped,'relay_pid':getattr(child,'pid',None),'producer_pid':getattr(producer,'pid',None),'drive_authorized':False})
        raise
    finally:
        n.destroy_node();rclpy.try_shutdown();print('REPORT DIRECTORY:',folder,flush=True);print('LATCH NOT CLEARED | DRIVE AUTHORIZED: NO | MOVING BRAKE VERIFIED: NO | RVIZ UNCHANGED',flush=True)

def selftest():
    from types import SimpleNamespace as N
    m=N(longl_cmd_type=1,velocity=0.,accel=0.,acceleration=0.,brake=1.,front_steer=0.,rear_steer=0.)
    require(brake(m),'brake contract')
    for k,v in [('velocity',1.),('accel',1.),('acceleration',1.),('brake',0.),('front_steer',.1),('rear_steer',.1),('longl_cmd_type',2)]:
        x=N(**vars(m));setattr(x,k,v);require(not brake(x),'unsafe message: '+k)
    print('BRAKE CONTRACT: 8 PASS')

if __name__=='__main__':
    p=argparse.ArgumentParser();g=p.add_mutually_exclusive_group(required=True);g.add_argument('--parked-sim-only',action='store_true');g.add_argument('--relay',type=Path);g.add_argument('--self-test',action='store_true');a=p.parse_args()
    if a.self_test:selftest()
    elif a.relay:relay(a.relay)
    else:run()
