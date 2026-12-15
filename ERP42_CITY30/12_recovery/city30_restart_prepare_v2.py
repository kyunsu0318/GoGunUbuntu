#!/usr/bin/env python3
"""CITY30 same-host staged restart; simulator only; never enables driving.
prepare: inspect running/recorded process tree, save a launch plan. No ROS writes.
This revision is prepare-only; it does not start processes.
Does not restore deleted installations, old PIDs, leases, or motion approvals.
"""
import argparse, hashlib, json, os, shlex, subprocess, sys, time, fcntl, shutil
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
def reviewed_containers(now):
    """Recognize the five observed containers by exact namespace and launch ancestry."""
    expected={
        '/sensing/lidar/top/pointcloud_preprocessor':'tier4_sensing_component.launch.xml',
        '/sensing/lidar/left/pointcloud_preprocessor':'tier4_sensing_component.launch.xml',
        '/sensing/lidar/right/pointcloud_preprocessor':'tier4_sensing_component.launch.xml',
        '/sensing/lidar/rear/pointcloud_preprocessor':'tier4_sensing_component.launch.xml',
        '/':'autoware.launch.xml',
    }
    by={r['pid']:r for r in now}
    owners={}
    for k in set(expected.values()):
        candidates=[r for r in now if k in names(r) and 'launch' in r['argv'] and 'ros2' in names(r)]
        if len(candidates)!=1:return [],[f'{k}: live owner count {len(candidates)}']
        owners[k]=candidates[0]['pid']
    containers=[r for r in now if Path(r['exe']).name.startswith('component_container') and any('pointcloud_container' in a for a in r['argv'])]
    found={}; issues=[]
    for r in containers:
        ns=[a.split(':=',1)[1] for a in r['argv'] if a.startswith('__ns:=')]
        node=[a.split(':=',1)[1] for a in r['argv'] if a.startswith('__node:=')]
        if len(ns)!=1 or ns[0] not in expected or node!=['pointcloud_container']:
            issues.append(f'unreviewed container PID {r["pid"]}: namespace/name');continue
        n=ns[0]
        if n in found:issues.append(f'duplicate namespace {n}');continue
        if not child(r,{owners[expected[n]]},by):
            issues.append(f'{n}: unexpected launch ancestry');continue
        found[n]=dict(namespace=n,pid=r['pid'],owner=expected[n],owner_pid=owners[expected[n]])
    for n in expected.keys()-found.keys():issues.append(f'missing reviewed container {n}')
    if len(containers)!=5:issues.append(f'expected five reviewed containers; found {len(containers)}')
    return list(found.values()),issues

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
    reviewed, container_issues=reviewed_containers(now)
    issues.extend(container_issues)
    print('POINTCLOUD CHILDREN:',len(reviewed),'ISSUES:',container_issues)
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
    plan['pointcloud_review']={'children':reviewed,'standalone_required':False if not container_issues else None}
    if P.exists():
        prior=P.with_name('restart_plan_v1.before_container_review_'+str(time.time_ns())+'.json')
        shutil.copy2(P,prior);os.chmod(prior,0o600);print('PREVIOUS PLAN SAVED:',prior)
    temp=P.with_name('.restart_plan_'+str(time.time_ns())+'.tmp')
    temp.write_text(json.dumps(plan,indent=2)+'\n');os.chmod(temp,0o600);os.replace(temp,P)
    print('PLAN:',P); print('RECORDED ROOTS:',len(roots),'EXTRAS:',[x['key'] for x in extras]);print('REVIEW:',issues)
    for x in entries:print(x['key'],':',shlex.join(x['argv']))
    print('PREPARE COMPLETE | NO PROCESS STARTED | NO VEHICLE COMMAND')
    return 0
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=('prepare','boot'));a=p.parse_args()
    if a.action=='prepare':return prepare()
    raise RuntimeError('This v2 is prepare-only. Cold boot and scene restoration are not yet validated.')
if __name__=='__main__':
    try:sys.exit(main())
    except Exception as e:print('RESTART STOPPED:',e,file=sys.stderr);sys.exit(1)
