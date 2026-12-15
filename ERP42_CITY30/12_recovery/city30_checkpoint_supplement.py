#!/usr/bin/env python3
"""Read-only ROS evidence supplement; original checkpoint is never overwritten."""
import argparse, datetime, hashlib, json, os, shutil, subprocess, sys
from pathlib import Path
H=Path.home()
EXPECTED='7a0c278ee1d846666bd9a3c449375e135891f3935a9d99733ef6519201f34c09'
NAME='city30_virtual_charge_at_goal.py'

def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''): h.update(b)
    return h.hexdigest()

def capture(a,t=12):
    try:
        r=subprocess.run(a,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=t,text=True,errors='replace')
        return r.returncode,r.stdout
    except subprocess.TimeoutExpired as e:
        v=e.stdout or '';return 124,v.decode(errors='replace') if isinstance(v,bytes) else v
    except OSError as e:return 127,str(e)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('checkpoint',type=Path); a=ap.parse_args()
    d=a.checkpoint.expanduser().resolve(); m=json.loads((d/'manifest.json').read_text())
    if not shutil.which('ros2'):raise RuntimeError('source ROS environment first')
    src=H/'Downloads'/NAME
    if not src.is_file() or sha(src)!=EXPECTED:raise RuntimeError('download the original '+NAME+' first; missing or SHA256 mismatch')
    bad=[]
    for rel,v in m['files'].items():
        p=d/'files'/rel
        if not p.is_file() or sha(p)!=v['sha256']:bad.append(rel)
    print('ORIGINAL VERIFIED:',len(m['files'])-len(bad),'BAD:',bad,flush=True)
    if bad:raise RuntimeError('original backup failed integrity check; no supplement written')
    s=d/'supplements'/datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f');s.mkdir(parents=True,mode=0o700)
    p=s/'files'/'Downloads'/NAME;p.parent.mkdir(parents=True);shutil.copy2(src,p)
    if sha(p)!=EXPECTED:raise RuntimeError('charge copy hash mismatch')
    e=s/'evidence';e.mkdir();result={}
    def save(k,args,t=12):
        rc,out=capture(args,t);(e/(k+'.txt')).write_text(out);result[k]={'returncode':rc,'sha256':sha(e/(k+'.txt'))};print(k,rc,flush=True);return rc,out
    rc,topics=save('topics',['ros2','topic','list','-t']);topic_names={x.split()[0] for x in topics.splitlines() if x.startswith('/')}
    trial='/city30_commissioning/ctrl_cmd'
    trial_state='UNKNOWN' if rc else ('PRESENT_REVIEW_REQUIRED' if trial in topic_names else 'ABSENT_EXPECTED_WHILE_PARKED')
    if trial_state!='ABSENT_EXPECTED_WHILE_PARKED':save('trial_graph',['ros2','topic','info',trial,'-v'])
    save('ctrl_graph',['ros2','topic','info','/ctrl_cmd','-v'])
    for k,t in [('route','/planning/mission_planning/route'),('routing','/api/routing/state'),('limit','/planning/scenario_planning/current_max_velocity')]:
        save(k+'_qos',['ros2','topic','info',t,'-v'])
        save(k,['ros2','topic','echo',t,'--once','--qos-durability','transient_local','--qos-reliability','reliable'],15)
    rc,nodes=save('nodes',['ros2','node','list']);smooth=[]
    if rc==0:
        smooth=sorted({n.strip() for n in nodes.splitlines() if n.startswith('/') and 'velocity_smoother' in n and not n.endswith('_container')})
    for i,n in enumerate(smooth):save('smoother_'+str(i),['ros2','param','dump',n])
    remaining=[k for k in ('route','routing','limit') if result[k]['returncode']!=0]
    smooth_ok=bool(smooth) and all(result['smoother_'+str(i)]['returncode']==0 for i in range(len(smooth)))
    unresolved=[x for x in m['missing_critical'] if x!=str(src)]
    if not smooth_ok:remaining.append('velocity_smoother_parameter_dump')
    if trial_state!='ABSENT_EXPECTED_WHILE_PARKED':remaining.append('trial_graph_review')
    if result['ctrl_graph']['returncode']!=0:remaining.append('ctrl_graph')
    info={'original_checkpoint':str(d),'original_manifest_sha256':sha(d/'manifest.json'),'original_verified_files':len(m['files']),'added_file':{'path':str(p.relative_to(s)),'sha256':EXPECTED},'remaining_missing_critical':unresolved,'ros_evidence':result,'trial_graph_status':trial_state,'velocity_smoother_nodes':smooth,'unresolved_ros':remaining,'note':'Supplement only. Original manifest and files unchanged. GUI scene save and cold restart not verified. No vehicle command or ROS writes.'}
    (s/'supplement.json').write_text(json.dumps(info,indent=2)+'\n')
    print('SUPPLEMENT:',s,'\nMISSING_CRITICAL_REMAINING:',unresolved,'\nTRIAL_GRAPH:',trial_state,'\nROS_UNRESOLVED:',remaining,'\nGUI_SCENE_AND_RESTART: NOT_VERIFIED',flush=True)
    return 2 if unresolved or remaining else 0
if __name__=='__main__':
    try:sys.exit(main())
    except (OSError,ValueError,RuntimeError,KeyError) as ex:print('SUPPLEMENT ERROR:',ex,file=sys.stderr);sys.exit(1)
