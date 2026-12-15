#!/usr/bin/env python3
"""Local checkpoint and restart inventory. No ROS writes, no process launch/kill.
Run on the Ubuntu MORAI host with its ROS environment sourced.
"""
import argparse, concurrent.futures, datetime, hashlib, json, os, re, shlex, shutil, subprocess, sys
from pathlib import Path
H=Path.home(); WS=H/'morai_ws'; ROOT=H/'city30_checkpoints'
ENV_KEYS=('ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','RMW_IMPLEMENTATION','CYCLONEDDS_URI','ROS_DISTRO','ROS_NAMESPACE','ROS_IP','ROS_HOSTNAME','DISPLAY','QT_QPA_PLATFORM','LIBGL_ALWAYS_SOFTWARE')
SKIP={'.git','__pycache__','build','install','log','logs','node_modules','.venv','venv','gear_bridge_venv','morai_grpc_venv','.cache','rosbag2','bags'}
EXT={'.py','.sh','.xml','.yaml','.yml','.json','.rviz','.launch','.cpp','.hpp','.h','.c','.cmake','.txt','.patch','.urdf','.xacro','.msg','.srv','.proto','.toml','.ini','.cfg','.md','.csv','.osm'}
CRITICAL=[H/'Downloads'/x for x in ('city30_autoware_continuous_destination.py','city30_commissioning_handoff_v4.py','city30_virtual_charge_at_goal.py','city30_restore_parked_autoware_v2.py','city30_autoware_commissioning.py','city30_parked_pause_service.py')]+[WS/'tools'/x for x in ('morai_command_converter.py','morai_vehicle_interface_v5_city30_parked_producer.py','morai_grpc_gear_bridge.py')]+[WS/'config/cyclonedds_city30.xml',WS/'state/kcity_independent_stop_latch_v1.json',WS/'tools/kcity_city/city30_final_review_1797142625121323453/city30_release_1797146685363937348.json']
HASHES={'city30_autoware_continuous_destination.py':'8d34005e753368e596df9f83d8dbe9bd41beae0f99dfa90fdd9f47f69c08f612','city30_commissioning_handoff_v4.py':'f9d545875c5d7dcc0307d1c15aedc18b241520348bab258342f62ede392f5edc'}

def dump(p,obj): p.write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n')
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()
def capture(args,limit=8):
    try:
        p=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=limit,text=True,errors='replace')
        return {'returncode':p.returncode,'output':p.stdout}
    except subprocess.TimeoutExpired as e:
        o=e.stdout or '';return {'returncode':124,'output':o.decode(errors='replace') if isinstance(o,bytes) else o}
    except OSError as e:return {'returncode':127,'output':str(e)}

def process_inventory():
    rows=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:
            if p.stat().st_uid!=os.getuid():continue
            a=[os.fsdecode(x) for x in (p/'cmdline').read_bytes().split(b'\0') if x]
            if not a:continue
            exe=str((p/'exe').resolve(strict=True)); cwd=str((p/'cwd').resolve(strict=True)); base=Path(exe).name
            joined=' '.join(a)
            if not (base in ('Simulator.x86_64','MoraiLauncher_Lin.x86_64','rviz2') or 'ros2 launch' in joined or any(str(r)+'/' in joined for r in (WS,H/'autoware',H/'city30_integration_stage',H/'city30_recovery_stage')) or any(Path(x).name.startswith('city30_') and x.endswith('.py') for x in a)) or any(Path(x).name=='city30_checkpoint.py' for x in a):continue
            env={}
            for item in (p/'environ').read_bytes().split(b'\0'):
                k,sep,v=item.partition(b'=');key=os.fsdecode(k)
                if sep and key in ENV_KEYS:env[key]=os.fsdecode(v)
            status=(p/'status').read_text();ppid=int(re.search(r'^PPid:\s*(\d+)',status,re.M).group(1))
            rows.append(dict(pid=int(p.name),ppid=ppid,exe=exe,cwd=cwd,argv=a,env=env))
        except (OSError,ValueError,AttributeError):pass
    return sorted(rows,key=lambda r:r['pid'])

def roles(r):
    a=r['argv']; names={Path(x).name for x in a}; j=' '.join(a)
    if Path(r['exe']).name=='Simulator.x86_64':return 'MORAI GUI'
    if 'launch' in a and 'ros2' in names:return 'ROS launch root'
    if 'morai_grpc_gear_bridge.py' in names:return 'Gear Bridge'
    if 'city30_parked_single_writer.py' in names:return 'Parked Writer'
    if 'city30_parked_pause_service.py' in names and '--parked-only' in a:return 'Parked monitor'
    if 'morai_vehicle_interface_v5_city30_parked_producer.py' in names:return 'Parked V5'
    if 'kcity_independent_stop_guard_v1.py' in names:return 'Guard'
    if 'kcity_safety_supervisor_v1.py' in names:return 'Supervisor'
    if 'start_kcity_bridges.sh' in names:return 'Bridge launcher'
    if any(x.startswith('morai_') and x.endswith('.py') for x in names):return 'Other bridge / inspect'
    return None

def backup():
    if not shutil.which('ros2'):raise RuntimeError('source ROS environment first')
    ROOT.mkdir(mode=0o700,exist_ok=True); stamp=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'); d=ROOT/stamp;d.mkdir(mode=0o700);data=d/'files';data.mkdir();e=d/'evidence';e.mkdir();errors=[];copied={};skipped=[]
    rows=process_inventory();dump(e/'processes.json',rows)
    def copy(p,full=False):
        try:
            p=Path(p)
            if not p.exists() or not p.is_file():return
            rel=p.relative_to(H); dst=data/rel
            if str(rel) in copied:return
            # Evidence is a file copy, not a live restore. Resolve links for portable file bytes.
            if not full and p.stat().st_size>32*1024**2:skipped.append(str(rel)+' (over 32 MiB)');return
            dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst)
            digest=sha(dst)
            if digest!=sha(p):errors.append(str(rel)+' changed during copy')
            copied[str(rel)]={'bytes':dst.stat().st_size,'sha256':digest}
        except (OSError,ValueError) as ex:errors.append(str(p)+': '+str(ex))
    def tree(root,full=False):
        if not root.is_dir():return
        for base,dirs,files in os.walk(root,followlinks=False):
            dirs[:]=[x for x in dirs if x not in SKIP and not x.startswith('.')] if not full else [x for x in dirs if not x.startswith('.')]
            for name in files:
                p=Path(base)/name
                if p.is_symlink() and (not p.exists() or not p.resolve().is_relative_to(H)):continue
                if full or (p.suffix.lower() in EXT and not re.search(r'(password|credential|token|secret|\.pem$|\.key$)',name,re.I)):copy(p,full)
    for r in (WS/'tools',WS/'config',WS/'src',H/'city30_integration_stage',H/'city30_recovery_stage',H/'.rviz2'):
        tree(r)
    for share in (H/'autoware/install').glob('*/share/*'):
        if share.name in {'autoware_launch','tier4_control_launch','tier4_planning_launch','autoware_mpc_lateral_controller','autoware_pid_longitudinal_controller','autoware_velocity_smoother','autoware_vehicle_cmd_gate','sample_vehicle_description','sample_sensor_kit_description'}:
            for name in ('config','launch','param'):tree(share/name)
    for p in (H/'Downloads').glob('city30_*'):
        if p.suffix in EXT:copy(p)
    for p in H.glob('city30_*.json'):copy(p)
    for p in CRITICAL:copy(p)
    # Only active persistent safety state; no locks/leases, no runtime status replay.
    for p in (WS/'state').glob('*.json'):copy(p)
    for p in (WS/'state/city30_parked_pause_service').glob('*.json'):copy(p)
    maps=set()
    for r in rows:
        for arg in r['argv']:
            if arg.startswith('map_path:='):
                p=Path(os.path.expanduser(arg.split(':=',1)[1]));p=p if p.is_absolute() else Path(r['cwd'])/p
                if p.is_dir() and p.is_relative_to(H):maps.add(p)
            p=Path(os.path.expanduser(arg));p=p if p.is_absolute() else Path(r['cwd'])/p
            if p.is_relative_to(H) and p.suffix in EXT and p.is_file():copy(p)
    # Copy map assets, including PCD. If launch args don't identify a map, do not guess.
    for m in sorted(maps):
        size=sum(p.stat().st_size for p in m.rglob('*') if p.is_file())
        if shutil.disk_usage(d).free<size+512*1024**2:errors.append('insufficient space for map '+str(m));continue
        print('COPY MAP:',m,flush=True);tree(m,True)
    for p in (H/'MORAI/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/SaveFile/MapInitSetting/R_KR_PG_K-City',):
        if p.is_dir():tree(p)
        elif p.is_file():copy(p)
    # Capture ROS read-only evidence, and installed node parameter dumps, in parallel.
    jobs={'nodes':['ros2','node','list'],'topics':['ros2','topic','list','-t'],'ctrl_graph':['ros2','topic','info','/ctrl_cmd','-v'],'trial_graph':['ros2','topic','info','/city30_commissioning/ctrl_cmd','-v'],'route':['ros2','topic','echo','/planning/mission_planning/route','--once','--qos-durability','transient_local'],'routing':['ros2','topic','echo','/api/routing/state','--once','--qos-durability','transient_local'],'pose':['ros2','topic','echo','/localization/kinematic_state','--once'],'ego':['ros2','topic','echo','/ego_vehicle_status','--once','--qos-reliability','best_effort'],'limit':['ros2','topic','echo','/planning/scenario_planning/current_max_velocity','--once','--qos-durability','transient_local'],'operation':['ros2','topic','echo','/api/operation_mode/state','--once'],'remaining':['ros2','topic','echo','/planning/mission_remaining_distance_time','--once'],'controller':['ros2','param','dump','/control/trajectory_follower/controller_node_exe']}
    def run_job(item):
        k,a=item;r=capture(a);(e/(k+'.txt')).write_text(r['output']);return k,r['returncode']
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:rc=dict(pool.map(run_job,jobs.items()))
    nodes=(e/'nodes.txt').read_text().splitlines()
    selected=[x for x in sorted(set(nodes)) if x.startswith('/') and re.search(r'vehicle_cmd_gate|velocity_smoother|trajectory_follower|operation_mode_transition_manager',x)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:rc.update(dict(pool.map(run_job,[(f'param_{i:02d}_{n.replace("/","_")}', ['ros2','param','dump',n]) for i,n in enumerate(selected)])))
    # git version/diffs, not an entire Autoware rebuild image. No network.
    repos=[]
    for p in (H/'autoware',WS,*list((H/'autoware/src').glob('*'))):
        if p.is_dir() and (p/'.git').exists():repos.append(p)
    for i,p in enumerate(repos):
        info={k:capture(['git','-C',str(p),*a],12) for k,a in {'head':['rev-parse','HEAD'],'status':['status','--short'],'diff':['diff','HEAD','--binary','--no-ext-diff']}.items()}
        (e/f'git_{i:02d}.txt').write_text(str(p)+'\n'+json.dumps(info,ensure_ascii=False,indent=2))
        changed=capture(['git','-C',str(p),'ls-files','-z','--modified','--others','--exclude-standard'],12)
        if changed['returncode']==0:
            for name in changed['output'].split('\0'):
                f=p/name
                if name and f.is_file() and f.suffix.lower() in EXT and not re.search(r'(password|credential|token|secret|\.pem$|\.key$)',f.name,re.I):copy(f)
        else:errors.append('git changed-file inventory failed: '+str(p))
    missing=[str(x) for x in CRITICAL if str(x.relative_to(H)) not in copied]
    mismatches=[str(x) for x in CRITICAL if x.name in HASHES and x.is_file() and sha(x)!=HASHES[x.name]]
    arr=[]
    for p in sorted(H.glob('city30_autoware_commissioning_*.json'),reverse=True):
        try:
            r=json.loads(p.read_text());m=r.get('measurements',{})
            if r.get('version')=='14-continuous-destination-sim' and r.get('destination_arrived') is True and r.get('parked_restored') is True and m.get('routing_state')=='ARRIVED':arr.append(str(p))
        except (OSError,ValueError):pass
    recipe=['# CITY30 RESTART INVENTORY — DO NOT execute as one shell script.','Manually launch MORAI, load the saved K-City scenario/map and ERP42, keep visibly paused.','Connect original /ctrl_cmd; no commissioning topic on boot.','Source ROS setup and use recorded launch roots/bridge commands individually.','Do not replay stale PIDs, locks, monitor status, or old motion approvals.','Order: MORAI -> bridges / Gear Bridge -> Autoware launch roots -> parked guard/supervisor/writer/V5 -> monitor (after brake and graph ready). Exact dependencies require checking on host.','If a command launches other listed processes, do not launch the children separately.','Do not start any commissioning trial on reboot; choose a fresh reviewed route while stopped.','']
    for r in rows:
        role=roles(r)
        if role:recipe += [f'[{role}] old PID {r["pid"]}, parent {r["ppid"]}', 'cd '+shlex.quote(r['cwd']), ' '.join(shlex.quote(x) for x in r['argv']), '']
    (d/'RESTART_COMMANDS.txt').write_text('\n'.join(recipe)+'\n')
    manifest=dict(created=stamp,files=copied,missing_critical=missing,hash_mismatches=mismatches,copy_errors=errors,skipped=skipped,active_maps=[str(x) for x in sorted(maps)],ros_read_returncodes=rc,arrival_reports=arr,process_count=len(rows),roles=[roles(x) for x in rows if roles(x)],limitations=['not disk image; installed binaries/venvs retained on original host','live ROS state cannot be restored by copying','MORAI scene must be saved through GUI separately','source configuration may omit untracked Autoware files; git diff is evidence only','no automatic process launch or safety release'])
    dump(d/'manifest.json',manifest)
    problems=bool(missing or mismatches or errors or not maps or not arr or any(rc[k]!=0 for k in ('nodes','ctrl_graph','route','pose','controller')))
    print('CHECKPOINT:',d);print('FILES:',len(copied),'BYTES:',sum(x['bytes'] for x in copied.values()));print('ACTIVE_MAPS:',len(maps),'ARRIVAL_REPORTS:',len(arr));print('ROLES:',manifest['roles']);print('MISSING_CRITICAL:',missing);print('HASH_MISMATCHES:',mismatches);print('COPY_ERRORS:',errors);print('ROS_READ_FAILURES:',[k for k,v in rc.items() if v]);print('CHECKPOINT_PARTIAL' if problems else 'CHECKPOINT_FILES_SAVED');print('No vehicle command sent. Save MORAI scene separately; restart not yet tested.')
    return 2 if problems else 0

def latest():
    ds=sorted(p for p in ROOT.glob('*') if (p/'manifest.json').is_file());
    if not ds:raise RuntimeError('no checkpoint found')
    return ds[-1]
def verify(d):
    m=json.loads((d/'manifest.json').read_text());bad=[]
    for rel,record in m['files'].items():
        p=d/'files'/rel
        if not p.is_file() or sha(p)!=record['sha256']:bad.append(rel)
    print('CHECKPOINT:',d,'\nVERIFIED FILES:',len(m['files'])-len(bad),'\nBAD:',bad);return bool(bad)
def main():
    p=argparse.ArgumentParser();p.add_argument('action',choices=['backup','resume','verify','check']);a=p.parse_args()
    if a.action=='backup':return backup()
    if a.action=='verify':return int(verify(latest()))
    if a.action=='resume':
        d=latest();print('CHECKPOINT:',d);print((d/'RESTART_COMMANDS.txt').read_text());return 0
    for args in (['ros2','node','list'],['ros2','topic','info','/ctrl_cmd','-v'],['ros2','topic','info','/city30_commissioning/ctrl_cmd','-v'],['ros2','topic','echo','/ego_vehicle_status','--once','--qos-reliability','best_effort'],['ros2','topic','echo','/api/routing/state','--once','--qos-durability','transient_local']):
        r=capture(args,5);print(' '.join(args),r['returncode'],r['output'])
    print('Read-only inventory; does not authorize motion or certify readiness.');return 0
if __name__=='__main__':
    try:sys.exit(main())
    except (OSError,RuntimeError,ValueError) as e:print('CHECKPOINT ERROR:',e,file=sys.stderr);sys.exit(1)
