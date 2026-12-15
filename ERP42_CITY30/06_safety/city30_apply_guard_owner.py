#!/usr/bin/env python3
"""Apply the previously staged parked-only Guard/Supervisor to the live MORAI ROS graph.
Does not stop or replace the actuator Relay or V5. No latch clear, arming or drive.
On failure, restore only the monitors that were stopped, if their old endpoints are empty.
"""
import ast, hashlib, json, os, signal, subprocess, sys, time
from pathlib import Path

H=Path.home(); T=H/'morai_ws/tools'; S=H/'city30_integration_stage'
C=S/'guard_owner_correction/NOT_FOR_LIVE_USE'
P=S/'parked_single_writer/1797169822776301827'
L=H/'morai_ws/state/kcity_independent_stop_latch_v1.json'
NAMES=('kcity_independent_stop_guard_v1','kcity_safety_supervisor_v1')
TOPICS={'kcity_independent_stop_guard_v1':'/morai/kcity/independent_stop_request',
        'kcity_safety_supervisor_v1':'/morai/kcity/safety_supervisor/status'}
REASON='/morai/kcity/independent_stop_reason'
PRIVATE='/morai/city30/validated_final_cmd'

def require(v,m):
    if not v: raise RuntimeError(m)
def digest(s): return hashlib.sha256(s.rstrip('\n').encode()).hexdigest()
def read(p): return json.loads(p.read_text())
def atom(p,d):
    q=p.with_suffix('.tmp');q.write_text(json.dumps(d,indent=2));os.replace(q,p)
def token(pid):
    try:
        a=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()
        return None if a[0]=='Z' else a[19]
    except (OSError,IndexError): return None
def argv(pid):
    return [os.fsdecode(x) for x in Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0') if x]
def find_script(path):
    found=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit(): continue
        try:
            if p.stat().st_uid != os.getuid():continue
            pid=int(p.name);a=argv(pid);cwd=Path(os.readlink(p/'cwd'))
            if not a or not Path(a[0]).name.startswith('python'):continue
            if token(pid) and any(x.endswith('.py') and (cwd/x).resolve()==path.resolve() for x in a[1:]):found.append(pid)
        except (OSError,RuntimeError):pass
    return found

def capture(path):
    ids=find_script(path);require(len(ids)==1,'expected one original process: '+str(path))
    pid=ids[0];start=token(pid);cwd=os.readlink(f'/proc/{pid}/cwd');a=argv(pid)
    env=dict(os.fsdecode(x).split('=',1) for x in Path(f'/proc/{pid}/environ').read_bytes().split(b'\0') if b'=' in x)
    require(start is not None and token(pid)==start,'process changed while capturing')
    require(env.get('ROS_DOMAIN_ID','0')=='0' and env.get('ROS_LOCALHOST_ONLY','0')=='0','monitor domain mismatch')
    require(not any(env.get(k)=='ARMED_SIM_ONLY' for k in ('KCITY_FAILOVER_STATIONARY_TEST','KCITY_MOVING_FAILOVER_SIM_ONLY')),'legacy failover active')
    return {'pid':pid,'token':start,'cwd':cwd,'argv':a,'env':env,'path':path}

def run():
    require(os.getenv('ROS_DOMAIN_ID')=='0' and os.getenv('ROS_LOCALHOST_ONLY')=='0','MORAI domain 0 required')
    staged=read(C/'report.json');base=read(S/'report.json');parked=read(P/'report.json')
    require(len(staged['checks'])==16 and staged['drive_authorized'] is False,'staged report mismatch')
    require(parked['parked_single_writer_pass'] and parked['drive_authorized'] is False and parked['latch_preserved'],'parked handoff report mismatch')
    latch=L.read_bytes();require(json.loads(latch)['blocked'] is True,'expected blocked latch missing')
    old={};new={};folder=S/'guard_owner_applied'/str(time.time_ns());folder.mkdir(parents=True)
    for name in NAMES:
        orig=T/(name+'.py');cand=C/orig.name;src=cand.read_text()
        require(digest(orig.read_text())==base['source_hashes'][orig.name],'original hash mismatch: '+name)
        require(digest(src)==staged['hashes'][orig.name],'candidate hash mismatch: '+name)
        compile(src,str(cand),'exec')
        dest=folder/orig.name;dest.write_text(src);new[name]=dest;old[name]=capture(orig)
    rpath=T/'restore_obstacle_components.py';text=rpath.read_text()
    require(digest(text)==base['source_hashes'][rpath.name],'preflight source mismatch')
    tree=ast.parse(text);require(isinstance(tree.body[-1],ast.Try),'preflight source shape changed');tree.body=tree.body[:-1]
    ctx={'__name__':'city30_guard_apply_preflight'};exec(compile(tree,str(rpath),'exec'),ctx)
    n=ctx['n'];rclpy=ctx['rclpy'];wait=ctx['wait_for'];spin=ctx['spin'];safe=ctx['safe_stop']
    from std_msgs.msg import Bool,String
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    rel=parked['relay_pid'];prod=parked['producer_pid'];rel_token=token(rel);prod_token=token(prod)
    children={};retired=set();subs=[];obs={};counts={};restored={}
    def eps(topic):return [(e.node_namespace,e.node_name) for e in n.get_publishers_info_by_topic(topic)]
    def sim():return sum(e.node_namespace=='/' and e.node_name.lower()=='moraisimnode' for e in n.get_subscriptions_info_by_topic('/ctrl_cmd'))==1
    def actuator_unchanged():
        return (rel_token is not None and prod_token is not None and token(rel)==rel_token and token(prod)==prod_token
                and eps('/ctrl_cmd')==[('/','city30_parked_single_writer')]
                and eps(PRIVATE)==[('/','morai_vehicle_interface_v5')] and sim()
                and L.read_bytes()==latch)
    def spawn(info,path,log):
        a=[str(path) if x.endswith('.py') and (Path(info['cwd'])/x).resolve()==info['path'].resolve() else x for x in info['argv']]
        require(a.count(str(path))==1,'cannot identify script argument')
        with (folder/log).open('a') as f:
            return subprocess.Popen(a,cwd=info['cwd'],env=info['env'],stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
    def listen(topic,cls,durability):
        def cb(m):obs[topic]=(m.data,time.monotonic());counts[topic]=counts.get(topic,0)+1
        subs.append(n.create_subscription(cls,topic,cb,QoSProfile(depth=5,reliability=ReliabilityPolicy.RELIABLE,durability=durability)))
    def stop_exact(pid,start):
        require(token(pid)==start,'PID identity changed');os.kill(pid,signal.SIGINT)
    try:
        require(rel_token and prod_token,'parked actuator process absent')
        require('--relay' in argv(rel) and any('city30_parked_single_writer' in x for x in argv(rel)),'unexpected relay identity')
        require(find_script(T/'morai_vehicle_interface_v5_city30_parked_producer.py')==[prod],'unexpected V5 identity')
        safe();require(actuator_unchanged(),'parked actuator graph mismatch')
        require(all(eps(TOPICS[k])==[('/',k)] for k in NAMES),'original monitor graph mismatch')
        print('REUSING PARKED HANDOFF AND 16/16 CANDIDATE EVIDENCE',flush=True)
        for name in NAMES:
            info=old[name];topic=TOPICS[name]
            require(actuator_unchanged(),'actuator changed; no monitor handoff')
            stop_exact(info['pid'],info['token'])
            retired.add(name)
            require(wait(lambda:token(info['pid'])!=info['token'],8),'monitor did not exit: '+name)
            require(wait(lambda:not eps(topic),8),'old endpoint did not disappear: '+name)
            require(not find_script(info['path']),'original monitor restarted: '+name)
            child=spawn(info,new[name],name+'.log');children[name]=child
            require(wait(lambda:child.poll() is None and eps(topic)==[('/',name)],8),'replacement monitor not discovered: '+name)
            print('APPLIED:',name,'PID:',child.pid,flush=True)
        listen(TOPICS[NAMES[0]],Bool,DurabilityPolicy.TRANSIENT_LOCAL)
        listen(REASON,String,DurabilityPolicy.TRANSIENT_LOCAL)
        listen(TOPICS[NAMES[1]],String,DurabilityPolicy.VOLATILE)
        def ready():
            t=time.monotonic()
            if not all(counts.get(k,0)>=3 and t-obs[k][1]<.8 for k in (TOPICS[NAMES[0]],REASON,TOPICS[NAMES[1]])):return False
            a=obs[TOPICS[NAMES[0]]][0];b=obs[REASON][0];c=obs[TOPICS[NAMES[1]]][0]
            return a is True and 'PARKED_RELAY_GRAPH_MATCH' in b and 'UNEXPECTED_CTRL_PUBLISHER' not in b and 'PERSISTENT_STOP_LATCH' in b and c.startswith('BLOCKED |') and 'PARKED_ONLY_NO_MOTION_RELEASE' in c
        require(wait(ready,10),'new monitor contract not observed')
        require(actuator_unchanged() and all(p.poll() is None for p in children.values()),'actuator or monitor changed')
        require(all(eps(TOPICS[k])==[('/',k)] for k in NAMES) and eps(REASON)==[('/',NAMES[0])],'monitor endpoints changed')
        safe();require(actuator_unchanged(),'actuator changed during final parked check')
        require(ready(),'monitor state changed during final parked check')
        result={'applied':True,'monitor_pids':{k:p.pid for k,p in children.items()},'relay_pid':rel,'producer_pid':prod,'guard_reason':obs[REASON][0],'supervisor_status':obs[TOPICS[NAMES[1]]][0],'latch_preserved':True,'drive_authorized':False,'moving_brake_verified':False}
        atom(folder/'report.json',result)
        print('GUARD OWNER LIVE APPLIED: PASS',flush=True)
        print('GUARD REASON:',result['guard_reason'],flush=True)
        print('SUPERVISOR:',result['supervisor_status'],flush=True)
    except BaseException as exc:
        print('MONITOR HANDOFF ERROR:',repr(exc),flush=True)
        # Never terminate, replace or take the lock from the actuator relay or V5.
        # Retire only our own replacement monitor, and only restore on empty graph.
        for name in reversed(NAMES):
            if name not in retired:continue
            try:
                child=children.get(name);info=old[name];topic=TOPICS[name]
                if child is not None and child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    require(wait(lambda:child.poll() is not None,8),'replacement did not exit')
                if token(info['pid'])==info['token'] or find_script(info['path']):continue
                require(wait(lambda:not eps(topic),8),'rollback endpoint not empty')
                require(not find_script(info['path']),'original already restarted')
                p=spawn(info,info['path'],name+'_rollback.log');restored[name]=p.pid
                require(wait(lambda:p.poll() is None and eps(topic)==[('/',name)],8),'restored monitor not discovered')
            except Exception as rollback_error:print('ROLLBACK REVIEW:',name,repr(rollback_error),flush=True)
        atom(folder/'failure.json',{'error':repr(exc),'restored':restored,'drive_authorized':False})
        print('KEEP VEHICLE PARKED; DO NOT REPEAT HANDOFF',flush=True)
        raise
    finally:
        n.destroy_node();rclpy.try_shutdown()
        print('REPORT DIRECTORY:',folder,flush=True)
        print('RELAY AND V5 NOT SIGNALLED | LATCH NOT CLEARED | DRIVE AUTHORIZED: NO | RVIZ UNCHANGED',flush=True)

if __name__=='__main__':run()
