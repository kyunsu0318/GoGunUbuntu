#!/usr/bin/env python3
"""MORAI simulator only, stationary producer interruption; no driving release."""
import ast, hashlib, json, math, os, signal, subprocess, sys, time
from pathlib import Path
H=Path.home(); S=H/'city30_integration_stage'; T=H/'morai_ws/tools'
P=S/'parked_single_writer/1797169822776301827'; A=S/'guard_owner_applied/1797170269349258429'
L=H/'morai_ws/state/kcity_independent_stop_latch_v1.json'
PUBLIC='/ctrl_cmd'; PRIVATE='/morai/city30/validated_final_cmd'; EGO='/ego_vehicle_status'
def require(ok,why):
    if not ok: raise RuntimeError(why)
def read(p): return json.loads(p.read_text())
def argv(pid): return [os.fsdecode(x) for x in Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0') if x]
def state(pid): return Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()[0]
def brake(m):
    return m.longl_cmd_type==1 and (m.velocity,m.accel,m.acceleration,m.brake,m.front_steer,m.rear_steer)==(0.,0.,0.,1.,0.,0.)
def run():
    require(sys.argv[1:]==['--parked-sim-only'],'explicit simulator-only switch required')
    require(os.getenv('ROS_DOMAIN_ID')=='0' and os.getenv('ROS_LOCALHOST_ONLY')=='0','wrong ROS environment')
    p=read(P/'report.json'); a=read(A/'report.json'); old=L.read_bytes()
    require(p['parked_single_writer_pass'] and a['applied'] and not p['drive_authorized'] and not a['drive_authorized'] and read(L)['blocked'] is True,'parked evidence missing')
    relay=p['relay_pid']; producer=p['producer_pid']
    require((relay,producer)==(a['relay_pid'],a['producer_pid']),'report identities differ')
    require('--relay' in argv(relay) and any('city30_parked_single_writer' in x for x in argv(relay)) and str(P) in argv(relay),'relay identity mismatch')
    require(str(T/'morai_vehicle_interface_v5_city30_parked_producer.py') in argv(producer),'producer identity mismatch')
    require(state(producer) not in ('T','t','Z','D') and state(relay) not in ('T','t','Z','D'),'unexpected process state')
    fd=os.pidfd_open(producer); rfd=os.pidfd_open(relay)
    f=T/'restore_obstacle_components.py'; src=f.read_text()
    require(hashlib.sha256(src.rstrip('\n').encode()).hexdigest()==read(S/'report.json')['source_hashes'][f.name],'preflight source mismatch')
    tree=ast.parse(src);require(isinstance(tree.body[-1],ast.Try),'preflight shape');tree.body=tree.body[:-1]
    ctx={'__name__':'parked_fault_preflight'};exec(compile(tree,str(f),'exec'),ctx)
    n=ctx['n'];r=ctx['rclpy'];spin=ctx['spin'];safe=ctx['safe_stop']
    from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from std_msgs.msg import Bool,String
    from rclpy.qos import DurabilityPolicy
    records={k:[] for k in (PUBLIC,PRIVATE,EGO)}; monitor={}; rescue=None; paused=False
    def eps(t):return [(e.node_namespace,e.node_name) for e in n.get_publishers_info_by_topic(t)]
    def graph():
        return eps(PUBLIC)==[('/','city30_parked_single_writer')] and eps(PRIVATE)==[('/','morai_vehicle_interface_v5')] and sum(e.node_namespace=='/' and e.node_name.lower()=='moraisimnode' for e in n.get_subscriptions_info_by_topic(PUBLIC))==1
    def checked():
        require(graph() and L.read_bytes()==old,'output graph or latch changed')
        signal.pidfd_send_signal(rfd,0)
        require(state(relay) not in ('T','t','Z','D'),'relay unavailable')
    def receive(k,m):records[k].append((time.monotonic(),m))
    def mon(k,m):monitor[k]=(time.monotonic(),m.data)
    STOP='/morai/kcity/independent_stop_request'; SUP='/morai/kcity/safety_supervisor/status'
    try:
        safe();checked()
        q=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
        subs=[n.create_subscription(c,k,lambda m,k=k:receive(k,m),q) for k,c in ((PUBLIC,CtrlCmd),(PRIVATE,CtrlCmd),(EGO,EgoVehicleStatus))]
        subs+=[n.create_subscription(Bool,STOP,lambda m:mon(STOP,m),QoSProfile(depth=5,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)),n.create_subscription(String,SUP,lambda m:mon(SUP,m),10)]
        spin(1.2);checked()
        require(all(len(records[k])>=5 for k in records),'insufficient baseline samples')
        require(all(brake(m) for k in (PUBLIC,PRIVATE) for _,m in records[k]),'baseline not full brake')
        require(all(math.hypot(m.velocity.x,m.velocity.y,m.velocity.z)*3.6<.18 for _,m in records[EGO]),'not parked')
        require(STOP in monitor and SUP in monitor and monitor[STOP][1] is True and monitor[SUP][1].startswith('BLOCKED |'),'stop policy not observed')
        require(all(time.monotonic()-monitor[k][0]<.8 for k in (STOP,SUP)),'monitor sample stale')
        # Independent rescue holds the same pidfd; never targets a reused PID.
        rescue=subprocess.Popen([sys.executable,'-c','import signal,sys,time; time.sleep(5); signal.pidfd_send_signal(int(sys.argv[1]),signal.SIGCONT)',str(fd)],pass_fds=(fd,),stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
        checked();signal.pidfd_send_signal(fd,signal.SIGSTOP);paused=True
        deadline=time.monotonic()+.3
        while state(producer) not in ('T','t') and time.monotonic()<deadline:
            r.spin_once(n,timeout_sec=.01)
        require(state(producer) in ('T','t'),'producer did not stop')
        start=time.monotonic();end=start+2.0
        while time.monotonic()<end:
            r.spin_once(n,timeout_sec=.02);checked()
            require(state(producer) in ('T','t'),'producer not stopped')
            for k in (PUBLIC,EGO):
                require(time.monotonic()-records[k][-1][0]<.5,'live stream stale: '+k)
            require(brake(records[PUBLIC][-1][1]),'non-brake output')
            v=records[EGO][-1][1].velocity;require(math.hypot(v.x,v.y,v.z)*3.6<.18,'unexpected vehicle movement')
        end=time.monotonic()
        pub=[(t,m) for t,m in records[PUBLIC] if start<=t<=end];ego=[(t,m) for t,m in records[EGO] if start<=t<=end]
        private=[t for t,_ in records[PRIVATE] if start+.4<=t<=end]
        require(len(pub)>=20 and len(ego)>=10 and not private,'fault interval evidence incomplete')
        require(all(brake(m) for _,m in pub),'non-brake output during hang')
        maximum=max(math.hypot(m.velocity.x,m.velocity.y,m.velocity.z)*3.6 for _,m in ego)
        times=[start]+[t for t,_ in pub]+[end];gap=max(b-a for a,b in zip(times,times[1:]))
        require(maximum<.18 and gap<.25,'stationary brake continuity bound failed')
        signal.pidfd_send_signal(fd,signal.SIGCONT);paused=False
        rescue.terminate();rescue.wait(timeout=1)
        resumed=time.monotonic();spin(1.2);checked()
        require(any(t>resumed for t,_ in records[PRIVATE]),'producer did not resume output')
        safe();checked()
        result={'parked_producer_hang_verified':True,'duration_s':end-start,'public_brakes':len(pub),'private_after_grace':len(private),'max_output_gap_ms':gap*1000,'max_speed_kmh':maximum,'relay_pid':relay,'producer_pid':producer,'latch_preserved':True,'moving_brake_verified':False,'drive_authorized':False}
        folder=S/'live_parked_fault';folder.mkdir(exist_ok=True);out=folder/(str(time.time_ns())+'.json');out.write_text(json.dumps(result,indent=2))
        print('LIVE PARKED PRODUCER HANG: PASS',json.dumps(result),flush=True);print('REPORT:',out,flush=True)
    finally:
        if paused:
            try:signal.pidfd_send_signal(fd,signal.SIGCONT)
            except OSError:pass
        # Do not kill the rescue on error. It also covers interruption of this script.
        os.close(fd);os.close(rfd);n.destroy_node();r.try_shutdown()
        print('LATCH NOT CLEARED | DRIVE AUTHORIZED: NO | MOVING BRAKE VERIFIED: NO | RVIZ UNCHANGED',flush=True)
if __name__=='__main__':run()
