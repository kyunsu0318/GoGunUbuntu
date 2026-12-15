#!/usr/bin/env python3
"""MORAI simulator ONLY. Parked direct brake feedback differentiation.
No positive drive command, no latch clearance, no deployment or motion release.
Briefly suspends the exact brake-only relay with an independent resume watchdog.
"""
import argparse, json, math, os, subprocess, sys, time, signal, selectors
from pathlib import Path
H=Path.home()
LATCH=H/'morai_ws/state/kcity_independent_stop_latch_v1.json'
TOOLS=H/'morai_ws/tools'
VENV=H/'morai_ws/gear_bridge_venv/bin/python'

def require(ok, reason):
    if not ok: raise RuntimeError(reason)

def worker():
    # Use the already proven gRPC environment, not system grpc 1.30.2.
    sys.path.insert(0,str(TOOLS))
    import morai_grpc_gear_bridge as bridge
    from morai.actor import actor_enum_pb2, actor_get_pb2, actor_control_pb2
    from morai.actor.actor_pb2_grpc import ActorStub
    channel=bridge.grpc.insecure_channel('127.0.0.1:7789')
    try:
        bridge.grpc.channel_ready_future(channel).result(timeout=2)
        stub=ActorStub(channel)
        states=stub.GetAllActorsState(actor_get_pb2.GetAllActorsFilter(vehicle=True),timeout=2)
        ego=[s for s in states.states if s.actor_info.id.value=='Ego']
        require(len(ego)==1,'unique Ego not found')
        info=ego[0].actor_info
        require(info.object_type==1,'not vehicle')
        mode=stub.GetVehicleControlMode(info,timeout=2)
        require(mode.mode==3,'Ego not in AUTO mode; no command sent')
        # Schema check before any actuation. Do not guess units or mode.
        cls=actor_control_pb2.VehicleCtrlCmd
        fields=cls.DESCRIPTOR.fields_by_name
        require(set(('actor_info','long_cmd_type','throttle','brake','steer','velocity','acceleration')).issubset(fields),'unsupported ControlVehicle schema')
        enum=fields['long_cmd_type'].enum_type.values_by_name
        require('LONG_CMD_TYPE_THROTTLE' in enum and enum['LONG_CMD_TYPE_THROTTLE'].number==1,'pedal mode mismatch')
        print('WORKER READY',flush=True)
        for line in sys.stdin:
            action=line.strip()
            if action=='QUIT':break
            require(action in ('MARK','FULL'),'invalid action')
            value=.95 if action=='MARK' else 1.0
            cmd=cls(actor_info=info,long_cmd_type=1,throttle=0.,brake=value,steer=0.,velocity=0.,acceleration=0.)
            require(cmd.throttle==0 and cmd.brake in (.95,1.) and cmd.velocity==0 and cmd.acceleration==0 and cmd.steer==0,'invalid brake request')
            result=stub.ControlVehicle(cmd,timeout=.6)
            require(result.status==1,'direct brake RPC not accepted')
            print('ACK '+action,flush=True)
    finally: channel.close()

def probe():
    require(os.getenv('ROS_DOMAIN_ID')=='0' and os.getenv('ROS_LOCALHOST_ONLY')=='0','wrong ROS domain')
    original=LATCH.read_bytes(); require(json.loads(original).get('blocked') is True,'expected blocked latch missing')
    require(VENV.is_file(),'gRPC environment missing')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
    from std_msgs.msg import Bool,String
    from rcl_interfaces.srv import GetParameters
    from autoware_adapi_v1_msgs.msg import OperationModeState
    from tier4_control_msgs.msg import IsPaused
    rclpy.init(args=[]); n=Node('city30_direct_brake_probe'); samples={}; subscriptions=[]
    state_publishers = {}
    def state_endpoint(t):
        endpoints = n.get_publishers_info_by_topic(t)
        require(len(endpoints)==1,'state publisher not unique: '+t)
        ep = endpoints[0]
        require(ep.qos_profile.durability==DurabilityPolicy.TRANSIENT_LOCAL,'state QoS changed: '+t)
        require(bool(ep.node_name) and 'unknown' not in ep.node_name.lower()
                and ep.node_namespace.startswith('/') and 'unknown' not in ep.node_namespace.lower(),
                'state node metadata incomplete: '+t)
        gid=bytes(ep.endpoint_gid)
        require(len(gid) in (16,24) and any(gid),'invalid endpoint GID: '+t)
        return (ep.node_namespace,ep.node_name,gid)
    def subscribe(k,t,c,transient=False):
        if k in ('op','pause'):
            require(k in state_publishers and state_publishers[k][0]==t,'state baseline missing: '+t)
            require(state_endpoint(t)==state_publishers[k][1],'state changed before subscription: '+t)
        q=QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT if k in ('ego','cmd') else ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL if transient else DurabilityPolicy.VOLATILE)
        subscriptions.append(n.create_subscription(c,t,lambda m:samples.update({k:(time.monotonic(),m)}),q))
    def spin(sec):
        end=time.monotonic()+sec
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
    def describe(identity):
        return str(identity[0])+' '+str(identity[1])+' GID='+identity[2].hex()
    def settle_states():
        topics={'op':'/system/operation_mode/state','pause':'/control/vehicle_cmd_gate/is_paused'}
        deadline=time.monotonic()+5.0
        previous=None; stable_since=None; last_problem=None
        while time.monotonic()<deadline:
            spin(.1)
            try:
                current={k:(t,state_endpoint(t)) for k,t in topics.items()}
            except RuntimeError as exc:
                current=None;problem=str(exc)
                if problem!=last_problem:print('DISCOVERY:',problem,flush=True)
                last_problem=problem
            now=time.monotonic()
            if current is None:
                previous=None;stable_since=None;continue
            if current!=previous:
                for k,(t,identity) in current.items():print('DISCOVERY:',t,describe(identity),flush=True)
                previous=current;stable_since=now;continue
            if now-stable_since>=.8:
                state_publishers.update(current)
                print('STATE ENDPOINT BASELINE: STABLE',flush=True)
                return
        raise RuntimeError('state discovery not stable; no direct brake RPC sent')
    def get(k,limit=.6):
        require(k in samples,'missing '+k)
        ts,m=samples[k]
        if k in state_publishers:
            t,identity=state_publishers[k]
            actual=state_endpoint(t)
            require(actual==identity,'state publisher changed: '+t+' | expected='+describe(identity)+' | actual='+describe(actual))
        else:
            require(0<=time.monotonic()-ts<limit,'stale '+k)
        return m
    def parked(require_cmd=True):
        cmd=get('cmd') if require_cmd else None; ego=get('ego'); op=get('op'); gate=get('gate'); pause=get('pause')
        require(n.count_publishers('/control/vehicle_cmd_gate/is_paused')==1,'pause publisher not unique')
        if require_cmd:
            require(cmd.longl_cmd_type==1 and (cmd.accel,cmd.velocity,cmd.acceleration,cmd.brake,cmd.front_steer,cmd.rear_steer)==(0.,0.,0.,1.,0.,0.),'public output not full brake')
        require(math.hypot(ego.velocity.x,ego.velocity.y,ego.velocity.z)*3.6<.18 and ego.brake>=.9,'vehicle not safely parked')
        require(all(m.mode==1 and not m.is_autoware_control_enabled and not m.is_in_transition for m in (op,gate)) and pause.data,'not STOP/paused')
        require(get('stop').data is True and get('supervisor',1.0).data.startswith('BLOCKED |'),'stop policy not active')
        pubs=n.get_publishers_info_by_topic('/ctrl_cmd'); subs=n.get_subscriptions_info_by_topic('/ctrl_cmd')
        require([(p.node_namespace,p.node_name) for p in pubs]==[('/','city30_parked_single_writer')],'output owner changed')
        require(sum(p.node_namespace=='/' and p.node_name=='MoraiSimNode' for p in subs)==1,'simulator subscriber missing')
        require(LATCH.read_bytes()==original,'latch changed')
    try:
        settle_states()
        subscribe('cmd','/ctrl_cmd',CtrlCmd)
        subscribe('ego','/ego_vehicle_status',EgoVehicleStatus)
        subscribe('op','/system/operation_mode/state',OperationModeState,True)
        subscribe('gate','/control/vehicle_cmd_gate/operation_mode',OperationModeState,True)
        subscribe('pause','/control/vehicle_cmd_gate/is_paused',IsPaused,True)
        subscribe('stop','/morai/kcity/independent_stop_request',Bool,True)
        subscribe('supervisor','/morai/kcity/safety_supervisor/status',String)
        client=n.create_client(GetParameters,'/morai_vehicle_interface_v5/get_parameters')
        require(client.wait_for_service(timeout_sec=2),'V5 parameter service unavailable')
        req=GetParameters.Request();req.names=['maintenance_hold']; future=client.call_async(req)
        end=time.monotonic()+3
        while not future.done() and time.monotonic()<end:spin(.05)
        require(future.done() and future.result().values[0].bool_value is True,'hold not confirmed')
        spin(1.5);parked()
        print('EXISTING PARKED SYSTEM: PRESERVED',flush=True)
        # Exact live relay identity, reuse previous handoff evidence.
        folder=H/'city30_integration_stage/parked_single_writer/1797169822776301827'
        report=json.loads((folder/'report.json').read_text())
        require(report['parked_single_writer_pass'] and not report['drive_authorized'],'parked report invalid')
        pid=int(report['relay_pid'])
        fd=os.pidfd_open(pid)
        def proc_state():
            return Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()[0]
        def exact_relay():
            signal.pidfd_send_signal(fd,0)
            args=[os.fsdecode(x) for x in Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0') if x]
            require('--relay' in args and str(folder) in args and any(Path(x).name=='city30_parked_single_writer.py' for x in args),'relay process identity changed')
        proc=None; rescue=None; selector=None; suspended=False; last_cmd=None; buf=b''; lines=[]
        evidence={'direct_brake_rpc_accepted':False,'independent_parked_actuation_verified':False,'moving_brake_verified':False,'drive_authorized':False}
        def wait_line(expected,seconds,paused=False):
            nonlocal buf
            deadline=time.monotonic()+seconds
            while time.monotonic()<deadline:
                spin(.02);parked(not paused)
                if paused:require(proc_state() in ('T','t'),'relay resumed before evidence')
                if selector.select(timeout=0):
                    part=os.read(proc.stdout.fileno(),4096)
                    if part:
                        buf+=part
                        while b'\n' in buf:
                            row,buf=buf.split(b'\n',1);line=row.decode(errors='replace');lines.append(line);print(line,flush=True)
                            if line==expected:return
                    elif proc.poll() is not None:raise RuntimeError('worker ended: '+str(proc.returncode))
                require(proc.poll() is None,'worker exited')
            raise RuntimeError('worker response timeout: '+expected)
        def send(action):
            proc.stdin.write((action+'\n').encode());proc.stdin.flush()
        def watch_brake(target,seconds):
            deadline=time.monotonic()+seconds; hits=0; previous=None
            while time.monotonic()<deadline:
                spin(.02);parked(False)
                require(proc_state() in ('T','t'),'relay resumed before evidence')
                require(samples['cmd'][0]<=last_cmd,'new ROS output during interruption')
                t,m=samples['ego']
                if t!=previous:
                    previous=t
                    if abs(float(m.brake)-target)<=.012:
                        hits+=1
                        if hits>=2:return True
                    else:hits=0
            return False
        try:
            exact_relay();require(proc_state() not in ('T','t','Z','D'),'relay not running')
            require(abs(float(get('ego').brake)-1.)<=.005,'baseline not maximum brake')
            proc=subprocess.Popen([str(VENV),'-u',str(Path(__file__).resolve()),'--brake-worker'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,start_new_session=True)
            selector=selectors.DefaultSelector();selector.register(proc.stdout,selectors.EVENT_READ)
            wait_line('WORKER READY',5)
            send('FULL');wait_line('ACK FULL',1.2)
            evidence['direct_brake_rpc_accepted']=True
            parked();exact_relay()
            # Independent, bounded restoration even if this script is interrupted.
            rescue=subprocess.Popen([sys.executable,'-c','import signal,sys,time;time.sleep(4);signal.pidfd_send_signal(int(sys.argv[1]),signal.SIGCONT)',str(fd)],pass_fds=(fd,),stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
            signal.pidfd_send_signal(fd,signal.SIGSTOP);suspended=True
            deadline=time.monotonic()+.3
            while proc_state() not in ('T','t') and time.monotonic()<deadline:spin(.02)
            require(proc_state() in ('T','t'),'relay did not suspend')
            spin(.18);parked(False);last_cmd=samples['cmd'][0]
            print('RELAY SUSPENDED | ALL DRIVE LOCKS PRESERVED',flush=True)
            send('MARK');wait_line('ACK MARK',.9,True)
            mark=watch_brake(.95,.65)
            print('DIRECT 0.95 BRAKE FEEDBACK:', 'OBSERVED' if mark else 'UNCONFIRMED',flush=True)
            send('FULL');wait_line('ACK FULL',.9,True)
            full=watch_brake(1.,.45)
            print('DIRECT FULL BRAKE FEEDBACK:', 'OBSERVED' if full else 'UNCONFIRMED',flush=True)
            evidence['independent_parked_actuation_verified']=bool(mark and full)
        finally:
            if suspended:
                signal.pidfd_send_signal(fd,signal.SIGCONT);suspended=False
            if proc is not None:
                if proc.poll() is None:
                    try:send('QUIT');proc.wait(timeout=.4)
                    except (OSError,subprocess.TimeoutExpired):proc.kill();proc.wait(timeout=1)
            if selector is not None:selector.close()
            os.close(fd)
        spin(.8);parked();require(abs(float(get('ego').brake)-1.)<=.005,'full brake feedback not restored')
        evidence['relay_restored']=True;evidence['latch_preserved']=LATCH.read_bytes()==original
        dest=H/'city30_integration_stage/direct_brake_proof';dest.mkdir(parents=True,exist_ok=True)
        out=dest/(str(time.time_ns())+'.json');out.write_text(json.dumps(evidence,indent=2))
        print('PARKED INDEPENDENT DIRECT BRAKE:', 'PASS' if evidence['independent_parked_actuation_verified'] else 'UNCONFIRMED',flush=True)
        print('REPORT:',out,flush=True)
    finally:
        n.destroy_node();rclpy.try_shutdown()
        print('LATCH NOT CLEARED | DRIVE AUTHORIZED: NO | RVIZ UNCHANGED',flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();g=p.add_mutually_exclusive_group(required=True);g.add_argument('--parked-sim-only',action='store_true');g.add_argument('--brake-worker',action='store_true');a=p.parse_args()
    if a.brake_worker:worker()
    else:probe()
