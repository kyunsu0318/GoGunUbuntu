#!/usr/bin/env python3
"""Read-only MORAI virtual SOC demo at the reviewed mission goal.
No vehicle commands, service calls, route changes, or safety release. No physical charging.
Keep the existing parked monitor and simulator Pause intact.
"""
import argparse
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import time

HOME=Path.home()
MODULE=HOME/'Downloads/city30_autoware_continuous_destination.py'
SHA='8d34005e753368e596df9f83d8dbe9bd41beae0f99dfa90fdd9f47f69c08f612'
GOAL=(-33.519830207891076,-252.32047135890633)
VERSION='14-continuous-destination-sim'
STATUS=HOME/'morai_ws/state/city30_parked_pause_service/status.json'
RADIUS=1.0

def require(ok,msg):
    if not ok: raise RuntimeError(msg)

def report_ok(r):
    try:
        m=r['measurements']; p=m['map_end']; rem=r['final_remaining']; vals=[float(m[k]) for k in ('speed','brake','path_length_m','max_path_error_m','peak')]
        speed,brake,length,error,peak=vals
        return (r['version']==VERSION and all(r.get(k) is True for k in ('trial_pass','destination_arrived','parked_restored','hold_confirmed','official_stop_restored','pause_ack','producer_restored','original_latch_preserved'))
                and r.get('production_drive_authorized') is False and r.get('relay_death_brake_verified') is False and r.get('writer_exitcode')==0 and not r.get('fault')
                and m['state']=='STOPPED' and m['reason']=='ok' and m['stop_trigger']=='GOAL_ARRIVED' and m['routing_state']=='ARRIVED' and m['arrival_confirmed'] is True
                and all(map(math.isfinite,vals)) and 0<=speed<.05 and .9<=brake<=1 and 0<length<=4400 and 0<=error<=1 and 0<=peak<=30
                and p['frame']=='map' and math.dist(p['goal_xy'],GOAL)<=.05 and math.dist(p['xy'],GOAL)<=RADIUS
                and 0<=float(rem['distance_m'])<=RADIUS)
    except (KeyError,TypeError,ValueError,OverflowError): return False

def arrival_report():
    # Only the most recent commissioning report is accepted; never use old success after a newer run.
    paths=sorted(HOME.glob('city30_autoware_commissioning_*.json'),key=lambda p:p.name,reverse=True)
    require(bool(paths),'no commissioning report')
    p=paths[0]; r=json.loads(p.read_text()); require(report_ok(r),'latest report is not a confirmed restored arrival: '+str(p))
    return p,r

def load():
    require(MODULE.is_file() and hashlib.sha256(MODULE.read_bytes()).hexdigest()==SHA,'continuous script missing or changed')
    spec=importlib.util.spec_from_file_location('city30_charge_dependency',MODULE)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod);return mod

def advance(soc,dt,healthy,rate,target):
    require(healthy is True,'park/arrival condition lost')
    require(all(map(math.isfinite,(soc,dt,rate,target))) and 0<dt<=.5 and 0<=soc<=target<=100 and rate>0,'invalid or stale charge update')
    return min(target,soc+dt*rate)

def monitor_token(v4):
    s=json.loads(STATUS.read_text()); pid=int(s['pid']); p=Path('/proc')/str(pid)
    token=v4.Handoff.token(pid)
    require(token and p.stat().st_uid==os.getuid(),'parked monitor not alive')
    argv=[os.fsdecode(x) for x in (p/'cmdline').read_bytes().split(b'\0') if x]
    require('--parked-only' in argv and any(Path(x).name=='city30_parked_pause_service.py' for x in argv),'unexpected monitor process')
    require(s['state']=='MONITORING_PARKED' and s['fault'] is None and s['parked_only'] is True and s['drive_authorized'] is False and 0<=time.monotonic()-float(s['monotonic'])<2,'parked monitor unhealthy')
    return pid,token

def run(a):
    require(all(map(math.isfinite,(a.initial_soc,a.target_soc,a.rate))) and 0<=a.initial_soc<a.target_soc<=100 and .1<=a.rate<=10,'invalid virtual SOC settings')
    path,arr=arrival_report(); mod=load(); v4=mod.module_v4(); latch,original=v4.check_environment()
    identity=monitor_token(v4)
    print('ARRIVAL REPORT VERIFIED:',path,flush=True)
    print('Keep MORAI visibly paused, /ctrl_cmd connected. Confirm displayed position is the intended simulation charging location. If not, type CANCEL.',flush=True)
    print('Virtual SOC only; no hardware or simulator battery update. Type VIRTUAL CHARGE ZONE to confirm, or CANCEL.',flush=True)
    require(input().strip()=='VIRTUAL CHARGE ZONE','operator did not confirm charging location')
    require(monitor_token(v4)==identity and latch.read_bytes()==original,'parked state changed during confirmation')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from morai_ros2_msgs.msg import CtrlCmd
    rclpy.init(args=[]); n=None; result=dict(scope='virtual SOC only; no actuator or route commands',arrival_report=str(path),goal_xy=list(GOAL),operator_confirmed_virtual_zone=True,initial_soc=a.initial_soc,target_soc=a.target_soc,charge_rate_pct_s=a.rate,virtual_soc=a.initial_soc,charge_complete=False,return_authorized=False,production_drive_authorized=False)
    try:
        n=Node('city30_virtual_charge_observer',enable_rosout=False,start_parameter_services=False)
        inputs=mod.Inputs(n,['ego','odom','route','routing_state','op','gate','pause','api_mode','mrm','emergency','holding'])
        sample={}; sub=n.create_subscription(CtrlCmd,'/ctrl_cmd',lambda m:sample.update(t=time.monotonic(),m=m),qos_profile_sensor_data)
        def snapshot():
            now=time.monotonic(); require(monitor_token(v4)==identity and latch.read_bytes()==original,'monitor or latch changed')
            ep=mod.endpoint_names; sim=('/','moraisimnode')
            require(ep(n,'/ctrl_cmd')==[('/','city30_parked_single_writer')] and ep(n,'/ctrl_cmd',True).count(sim)==1 and ep(n,mod.CMD)==[] and sim not in ep(n,mod.CMD,True) and ep(n,'/ego_vehicle_status')==[sim],'unexpected actuator graph')
            c=sample.get('m'); e=inputs.get('ego',.5); od=inputs.get('odom',.5); mp=mod.map_position_and_goal(inputs)
            require(c is not None and 0<=now-sample['t']<.4 and c.longl_cmd_type==1 and c.brake==1 and all(getattr(c,k)==0 for k in ('velocity','accel','acceleration','front_steer','rear_steer')),'parked command missing/invalid')
            require(e is not None and od is not None and mod.stationary(e) and mod.arrival_location_ok(mp) and mod.route_state_name(inputs.get('routing_state'))=='ARRIVED','arrival/standstill feedback missing/invalid')
            p=inputs.get('pause'); api=inputs.get('api_mode'); mrm=inputs.get('mrm',.5); em=inputs.get('emergency',.5); hold=inputs.get('holding',.5)
            require(inputs.mode(1,False) and api is not None and api.mode==1 and not api.is_autoware_control_enabled and not api.is_in_transition and p is not None and bool(p.data),'official STOP not confirmed')
            require(mrm is not None and mrm.state==mrm.NORMAL and mrm.behavior==mrm.NONE and em is not None and not em.emergency and hold is not None and not hold.is_holding,'safety state missing/abnormal')
            return dict(xy=mp['xy'],goal_error_m=mp['straight_line_to_goal_m'],speed_kmh=mod.speed(e),brake=float(e.brake),ego_rx=inputs.data['ego'][0],odom_rx=inputs.data['odom'][0])
        end=time.monotonic()+8; since=None; why=None
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.025);inputs.discover()
            try: s=snapshot()
            except Exception as ex: since=None;why=str(ex);continue
            now=time.monotonic();since=now if since is None else since
            if now-since>=2: break
        else:raise RuntimeError('parked charge precondition not confirmed: '+str(why))
        print('VIRTUAL CHARGING START | FULL BRAKE | NO VEHICLE COMMANDS',flush=True)
        last=time.monotonic(); last_print=last-5; soc=a.initial_soc; last_sample=s
        while soc<a.target_soc:
            rclpy.spin_once(n,timeout_sec=.025); now=time.monotonic()
            s=snapshot()
            if s['ego_rx']<=last_sample['ego_rx'] or s['odom_rx']<=last_sample['odom_rx']:
                require(now-last<=.5,'no fresh paired feedback'); continue
            soc=advance(soc,now-last,True,a.rate,a.target_soc);last=now;last_sample=s
            result['virtual_soc']=soc
            if now-last_print>=5 or soc>=a.target_soc:
                print('VIRTUAL SOC: %.2f%% | speed %.6f km/h | brake %.2f | goal error %.3f m'%(soc,s['speed_kmh'],s['brake'],s['goal_error_m']),flush=True);last_print=now
        result.update(charge_complete=True,final_feedback=s)
        print('VIRTUAL CHARGE COMPLETE | NO RETURN AUTHORIZATION',flush=True)
    except BaseException as ex:
        result['fault']=repr(ex);print('VIRTUAL CHARGE ABORTED:',repr(ex),flush=True)
    finally:
        if n is not None:n.destroy_node()
        rclpy.try_shutdown()
        result['original_latch_preserved']=latch.is_file() and latch.read_bytes()==original
        out=HOME/f'city30_virtual_charge_{time.time_ns()}.json';out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print('REPORT:',out);print(json.dumps(result,indent=2),flush=True)
    return 0 if result['charge_complete'] and result['original_latch_preserved'] else 1

def selftest():
    import copy
    m=dict(state='STOPPED',reason='ok',stop_trigger='GOAL_ARRIVED',routing_state='ARRIVED',arrival_confirmed=True,speed=.0001,brake=1.,path_length_m=3117.54,max_path_error_m=.5,peak=20.5,map_end=dict(frame='map',goal_xy=GOAL,xy=(-33.51738357543945,-252.4382781982422)))
    r=dict(version=VERSION,**dict.fromkeys(('trial_pass','destination_arrived','parked_restored','hold_confirmed','official_stop_restored','pause_ack','producer_restored','original_latch_preserved'),True),production_drive_authorized=False,relay_death_brake_verified=False,writer_exitcode=0,measurements=m,final_remaining=dict(distance_m=.102))
    assert report_ok(r); print('PASS: arrival report example')
    for k,v in [('parked_restored',False),('destination_arrived',False),('production_drive_authorized',True),('writer_exitcode',1)]:
        q=copy.deepcopy(r);q[k]=v;assert not report_ok(q);print('PASS: reject',k)
    for k,v in [('routing_state','SET'),('speed',.5),('brake',0.),('map_end',dict(frame='map',goal_xy=GOAL,xy=(0.,0.)))]:
        q=copy.deepcopy(r);q['measurements'][k]=v;assert not report_ok(q);print('PASS: reject',k)
    assert advance(30,.25,True,1,80)==30.25;assert advance(79.9,.25,True,1,80)==80;print('PASS: virtual SOC increment and cap')
    for dt,healthy in [(.6,True),(.1,False),(0.,True)]:
        try:advance(30,dt,healthy,1,80)
        except RuntimeError:print('PASS: reject unsafe/stale update',dt,healthy)
        else:raise AssertionError('accepted unsafe update')
    print('13 offline checks passed; no ROS or MORAI calls')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__); g=p.add_mutually_exclusive_group(required=True);g.add_argument('--self-test',action='store_true');g.add_argument('--virtual-charge',action='store_true');p.add_argument('--initial-soc',type=float,default=30.);p.add_argument('--target-soc',type=float,default=80.);p.add_argument('--rate',type=float,default=1.);a=p.parse_args()
    if a.self_test:selftest()
    else:
        try:sys.exit(run(a))
        except Exception as e:sys.exit('NOT STARTED: '+repr(e))
