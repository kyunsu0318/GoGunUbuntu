#!/usr/bin/env python3
"""CITY30 same-host staged restart; simulator only; never enables driving.
prepare: inspect running/recorded process tree, save a launch plan. No ROS writes.
boot: after cold boot, manual MORAI scene load and visible pause, start only reviewed roots.
Does not restore deleted installations, old PIDs, leases, or motion approvals.
"""
import argparse, hashlib, json, os, shlex, subprocess, sys, time, fcntl
from pathlib import Path
H=Path.home(); W=H/'morai_ws'; D=H/'Downloads'; C=H/'city30_checkpoints/20261214_060243_579490'; P=C/'restart_plan_v1.json'
BRIDGES=('morai_grpc_gear_bridge.py','morai_velocity_status_bridge_city30_v2.py','morai_localization_bridge_city30_v2.py','morai_acceleration_bridge.py','morai_steering_status_bridge.py','morai_odom_tf_pose_adapter.py','morai_lidar_frame_bridge.py','morai_pointcloud_autoware_adapter.py')
LAUNCHES=('tier4_sensing_component.launch.xml','imu_corrector.launch.xml','pose_initializer.launch.xml','erp42_planning_group.launch.xml','erp42_adapi.launch.xml','autoware.launch.xml','city30_system_control.launch.xml')
SAFETY=('kcity_independent_stop_guard_v1.py','kcity_safety_supervisor_v1.py','city30_parked_single_writer.py','morai_vehicle_interface_v5_city30_parked_producer.py','city30_parked_pause_service.py')
LATCH=W/'state/kcity_independent_stop_latch_v1.json'; WRITER_SHA='b16218e6ca7723d351b4370a1a74ceab13f797e7e3fbb682fd0518e94fc960e3'; RESTORE=D/'city30_restore_parked_autoware_v2.py'
def req(x,m):
    if not x: raise RuntimeError(m)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def names(r):return {Path(x).name for x in r['argv']}
def live():
    rows=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:
            if p.stat().st_uid!=os.getuid():continue
            stat=(p/'stat').read_text().rsplit(')',1)[1].split()
            if stat[0]=='Z':continue
            a=[os.fsdecode(x) for x in (p/'cmdline').read_bytes().split(b'\0') if x]
            if not a:continue
            rows.append(dict(pid=int(p.name),ppid=int(stat[1]),argv=a,cwd=str((p/'cwd').resolve(strict=True)),exe=str((p/'exe').resolve(strict=True))))
        except (OSError,ValueError,IndexError):pass
    return rows
def exact(rows,key):
    rr=[r for r in rows if key in names(r) and (key.endswith('.py') or ('launch' in r['argv'] and 'ros2' in names(r)))]
    req(len(rr)==1,f'{key}: expected one recorded process, found {len(rr)}');return rr[0]
def child(r,ids,by):
    seen=set();p=r['ppid']
    while p in by and p not in seen:
        if p in ids:return True
        seen.add(p);p=by[p]['ppid']
    return False
def path_for(r,key):
    a=next(x for x in r['argv'] if Path(x).name==key);return (Path(r['cwd'])/a).resolve()
def prepare():
    rows=json.loads((C/'evidence/processes.json').read_text()); m=json.loads((C/'manifest.json').read_text()); now=live()
    roots={k:exact(rows,k) for k in (*BRIDGES,*LAUNCHES,*SAFETY)}
    # Actual commands from the checkpoint, not arbitrary shell strings.
    launchids={roots[k]['pid'] for k in LAUNCHES}; by={r['pid']:r for r in rows}
    req(not any(child(roots[k],launchids-{roots[k]['pid']},by) for k in LAUNCHES),'nested launch roots require review')
    # RViz and standalone pointcloud container may have been omitted from printed roles.
    # Discover in live process tree; if missing use checkpoint evidence for RViz only.
    currentroots={r['pid'] for r in now if any(k in names(r) for k in LAUNCHES) and 'launch' in r['argv'] and 'ros2' in names(r)}
    bynow={r['pid']:r for r in now}; extras=[]; issues=[]
    containers=[r for r in now if Path(r['exe']).name.startswith('component_container') and any('pointcloud_container' in a for a in r['argv'])]
    if len(containers)!=1:issues.append(f'pointcloud_container process count {len(containers)}; inspect manually')
    elif not child(containers[0],currentroots,bynow):extras.append(dict(key='pointcloud_container',**containers[0]))
    rv=[r for r in now if Path(r['exe']).name=='rviz2']
    if not rv:rv=[r for r in rows if Path(r['exe']).name=='rviz2']
    if len(rv)!=1:issues.append(f'RViz process count {len(rv)}; launch manually with saved config')
    elif not child(rv[0],currentroots,bynow):extras.append(dict(key='rviz2',**rv[0]))
    entries=[]
    for k,r in roots.items():
        if k.endswith('.py'):
            p=path_for(r,k); rel=str(p.relative_to(H)); expected=m['files'].get(rel)
            req(expected and p.is_file() and sha(p)==expected['sha256'],f'live script not equal to checkpoint: {p}')
        entries.append(dict(key=k,argv=r['argv'],cwd=r['cwd']))
    for r in extras:entries.append({k:r[k] for k in ('key','argv','cwd')})
    plan={'checkpoint':str(C),'entries':entries,'issues':issues,'source':'recorded argv plus live RViz/container discovery; no process starts'}
    P.write_text(json.dumps(plan,indent=2)+'\n');os.chmod(P,0o600)
    print('PLAN:',P); print('RECORDED ROOTS:',len(roots),'EXTRAS:',[x['key'] for x in extras]);print('REVIEW:',issues)
    for x in entries:print(x['key'],':',shlex.join(x['argv']))
    print('PREPARE COMPLETE | NO PROCESS STARTED | NO VEHICLE COMMAND')
    return 0
def boot():
    req(os.environ.get('ROS_DOMAIN_ID')=='0' and os.environ.get('ROS_LOCALHOST_ONLY')=='0' and os.environ.get('RMW_IMPLEMENTATION')=='rmw_cyclonedds_cpp' and os.environ.get('CYCLONEDDS_URI')=='file://'+str(W/'config/cyclonedds_city30.xml'),'source the exact ROS environment')
    plan=json.loads(P.read_text());req(not plan['issues'],'unresolved plan items: '+str(plan['issues']))
    e={r['key']:r for r in plan['entries']}; req(set(e).issuperset((*BRIDGES,*LAUNCHES,*SAFETY)),'incomplete plan')
    m=json.loads((C/'manifest.json').read_text()); orig=LATCH.read_bytes();req(json.loads(orig).get('blocked') is True,'blocked latch required')
    for k in (*BRIDGES,*SAFETY):
        p=path_for(e[k],k);rec=m['files'].get(str(p.relative_to(H)));req(rec and sha(p)==rec['sha256'],'source differs: '+str(p))
    req(sha(path_for(e[SAFETY[2]],SAFETY[2]))==WRITER_SHA,'writer source differs from reviewed brake-only source')
    rec=m['files'].get(str(RESTORE.relative_to(H)));req(rec and sha(RESTORE)==rec['sha256'],'restore script differs from backup')
    rows=live();req(sum(Path(r['exe']).name=='Simulator.x86_64' for r in rows)==1,'exactly one local simulator required')
    conflicts=[r['pid'] for r in rows if set((*BRIDGES,*LAUNCHES,*SAFETY)) & names(r) or Path(r['exe']).name=='rviz2' or (Path(r['exe']).name.startswith('component_container') and any('pointcloud_container' in a for a in r['argv']))]
    req(not conflicts,'existing stack process(es); cold boot only: '+str(conflicts))
    for k,r in e.items():
        req(Path(r['cwd']).is_dir(),'missing cwd '+r['cwd'])
        for a in r['argv']:
            if a.startswith('map_path:='):req(Path(a.split(':=',1)[1]).is_dir(),'missing map '+a)
            if a.startswith('/') and (a.endswith('.py') or a.endswith('.xml') or a.endswith('.rviz') or a==r['argv'][0]):req(Path(a).exists(),'missing '+a)
    req(input('Only MORAI simulator, saved scene loaded, /ctrl_cmd connected, visibly PAUSED, no real vehicle. Type PAUSED SIM ONLY: ').strip()=='PAUSED SIM ONLY','cancelled')
    import rclpy
    from rclpy.node import Node
    from morai_ros2_msgs.msg import EgoVehicleStatus
    from rclpy.qos import qos_profile_sensor_data
    import math
    import importlib.util
    # Existing vetted Pause RPC and parked feedback restoration, no Resume RPC.
    spec=importlib.util.spec_from_file_location('commissioning_pause',D/'city30_autoware_commissioning.py');mod=importlib.util.module_from_spec(spec);req(sha(D/'city30_autoware_commissioning.py')=='4f0cf4aed67ef1e94062200ae9c309527466206f486fd5424351d1566b447e89','pause source changed');spec.loader.exec_module(mod)
    channel,pause=mod.pause_client();req(pause(),'Pause RPC failed; do not start')
    out=C/'restart_runs'/str(time.time_ns());out.mkdir(parents=True,mode=0o700)
    env=os.environ.copy()
    for k in ('KCITY_FAILOVER_STATIONARY_TEST','KCITY_MOVING_FAILOVER_SIM_ONLY'):env.pop(k,None)
    children={};rclpy.init(args=[]);n=Node('city30_restart_observer'); ego=[None,0.]
    def cb(m):ego[:]=[m,time.monotonic()]
    sub=n.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',cb,qos_profile_sensor_data)
    def eps(t,sub=False):return [(x.node_namespace,x.node_name.lower()) for x in (n.get_subscriptions_info_by_topic(t) if sub else n.get_publishers_info_by_topic(t))]
    def check():
        req(LATCH.read_bytes()==orig,'latch changed');req(all(p.poll() is None for p in children.values()),'launched process exited; see '+str(out))
        req(eps('/city30_commissioning/ctrl_cmd')==[] and ('/','moraisimnode') not in eps('/city30_commissioning/ctrl_cmd',True),'commissioning topic active')
    def wait(test,secs,label):
        end=time.monotonic()+secs;good=None
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.1);check()
            if test():
                good=good or time.monotonic()
                if time.monotonic()-good>=.6:print(label,'PASS',flush=True);return
            else:good=None
        raise RuntimeError(label+' not confirmed')
    def start(k):
        r=e[k];print('START',k,flush=True)
        with (out/(k+'.log')).open('a') as f:children[k]=subprocess.Popen(r['argv'],cwd=r['cwd'],env=env,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        time.sleep(.6);check()
    def sim_ready():
        a,t=ego
        return eps('/ego_vehicle_status')==[('/','moraisimnode')] and eps('/ctrl_cmd',True).count(('/','moraisimnode'))==1 and eps('/ctrl_cmd')==[] and a is not None and time.monotonic()-t<.8 and math.hypot(a.velocity.x,a.velocity.y,a.velocity.z)*3.6<.18
    try:
        wait(sim_ready,20,'MORAI parked graph / no owner')
        # Keep historical handoff record, writer generates NEW live relay status and obtains real OS lock.
        r=e[SAFETY[2]];idx=r['argv'].index('--relay');folder=Path(r['argv'][idx+1]);req((folder/'handoff.json').is_file(),'historical relay provenance missing')
        start(SAFETY[2]);wait(lambda:eps('/ctrl_cmd')==[('/','city30_parked_single_writer')],30,'brake-only writer owner')
        for k in BRIDGES:start(k)
        if 'pointcloud_container' in e:start('pointcloud_container')
        for k in LAUNCHES:start(k)
        wait(lambda:all(eps(t) for t in ('/localization/kinematic_state','/vehicle/status/gear_status','/system/operation_mode/state','/control/command/control_cmd')),90,'core endpoints')
        for k in SAFETY[:2]:start(k)
        # Recovery checks exact parked owner, actual full brake, and service graph, launches producer and monitor.
        print('RESTORE PARKED V5 AND MONITOR',flush=True)
        with (out/'parked_restore.log').open('a') as f:
            p=subprocess.run([str(W/'gear_bridge_venv/bin/python'),'-u',str(RESTORE)],cwd=W/'tools',env=env,stdout=f,stderr=subprocess.STDOUT)
        print((out/'parked_restore.log').read_text()[-6000:]);req(p.returncode==0,'parked recovery failed')
        if 'rviz2' in e:start('rviz2')
        check();print('PARKED STACK RESTORED | DRIVE AUTHORIZED: NO | NEW ROUTE REQUIRED');return 0
    except BaseException:
        try:print('PAUSE ACK:',pause())
        except Exception:pass
        print('KEEP VISIBLY PAUSED. No automatic retry or kill. Logs:',out);raise
    finally:n.destroy_node();rclpy.try_shutdown();channel.close()
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=('prepare','boot'));a=p.parse_args()
    if a.action=='prepare':return prepare()
    fd=os.open(str(C/'restart_boot.lock'),os.O_CREAT|os.O_RDWR,0o600)
    try:fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB);return boot()
    finally:os.close(fd)
if __name__=='__main__':
    try:sys.exit(main())
    except Exception as e:print('RESTART STOPPED:',e,file=sys.stderr);sys.exit(1)
