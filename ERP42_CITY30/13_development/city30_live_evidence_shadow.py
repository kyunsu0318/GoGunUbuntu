#!/usr/bin/env python3
"""Read-only parked MORAI evidence adapter. Not a safety monitor or release path.
No ROS publishers/services/parameter writes, gRPC, or latch/lock changes.
Never supplies synthetic proofs to a live decision.
"""
import argparse
import hashlib
import importlib.util
import json
import math
import os
import sys
import time
from pathlib import Path

OWNER = 'city30_parked_single_writer'
GUARD_HASH = 'bc542dcce518e06b4bf217ffe0f9f894fddc70879400ed250a56f58316125ea0'

def parked_cmd(m):
    return m is not None and m.longl_cmd_type == 1 and m.brake == 1.0 and all(getattr(m,k)==0.0 for k in ('velocity','accel','acceleration','front_steer','rear_steer'))

def load_verified(path, sha=None):
    if sha and hashlib.sha256(path.read_bytes()).hexdigest()!=sha:
        raise RuntimeError('SOURCE HASH CHANGED: '+str(path))
    spec=importlib.util.spec_from_file_location('_shadow_'+path.stem,path)
    mod=importlib.util.module_from_spec(spec);sys.modules[spec.name]=mod
    spec.loader.exec_module(mod)
    return mod

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds',type=float,default=5.)
    a=p.parse_args()
    if not 2<=a.seconds<=10: p.error('seconds 2..10')
    if os.getenv('ROS_DOMAIN_ID')!='0' or os.getenv('ROS_LOCALHOST_ONLY')!='0':
        raise SystemExit('ABORT: expected simulator domain 0')
    home=Path.home(); latch=home/'morai_ws/state/kcity_independent_stop_latch_v1.json'
    before=latch.read_bytes()
    if json.loads(before).get('blocked') is not True:
        raise SystemExit('ABORT: expected parked latch; do not resume')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import Bool,String,UInt64
    from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
    from autoware_control_msgs.msg import Control
    from autoware_vehicle_msgs.msg import GearReport,ControlModeReport
    from autoware_adapi_v1_msgs.msg import MrmState,OperationModeState
    from tier4_control_msgs.msg import IsPaused
    original=load_verified(home/'morai_ws/tools/morai_safety_guard.py',GUARD_HASH)
    lab=load_verified(home/'Downloads/city30_session_v3_lab.py','1acc1b9bede32d9aa023c3cfc390f73bdef344d72deb6d5c765f271be25b2a32')
    # Verify actual legacy core functions from the existing source export, as in prior V3 test.
    sources,_=lab.read_sources(home/'Downloads/city30_release_dependencies.txt')
    _,core=lab.load_old(sources,CtrlCmd)
    rclpy.init(args=[]); n=None
    try:
        n=Node('city30_readonly_evidence_shadow'); samples={}; counts={}; peaks=[]
        q=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        topics={
          'ctrl':(CtrlCmd,'/ctrl_cmd',qos_profile_sensor_data),
          'private':(CtrlCmd,'/morai/city30/validated_final_cmd',qos_profile_sensor_data),
          'candidate':(CtrlCmd,'/morai/v5/candidate_ctrl_cmd',10),
          'ego':(EgoVehicleStatus,'/ego_vehicle_status',qos_profile_sensor_data),
          'gear':(GearReport,'/vehicle/status/gear_status',10),
          'gate':(IsPaused,'/control/vehicle_cmd_gate/is_paused',q),
          'operation':(OperationModeState,'/system/operation_mode/state',q),
          'mrm':(MrmState,'/system/fail_safe/mrm_state',10),
          'v5':(ControlModeReport,'/vehicle/status/control_mode',10),
          'cmd':(Control,'/control/command/control_cmd',10),
          'stop':(Bool,'/morai/kcity/independent_stop_request',q),
          'supervisor':(String,'/morai/kcity/safety_supervisor/status',10),
          'watchdog':(String,'/morai/watchdog/status',10),
          'relay_hb':(UInt64,'/morai/guard_relay/heartbeat',10),
          'guard_hb':(UInt64,'/morai/safety_guard/heartbeat',10),
        }
        def recv(k,m):
            samples[k]=(time.monotonic(),m);counts[k]=counts.get(k,0)+1
            if k=='ego': peaks.append(math.hypot(m.velocity.x,m.velocity.y,m.velocity.z)*3.6)
        subs=[n.create_subscription(cls,t,lambda m,k=k:recv(k,m),qos) for k,(cls,t,qos) in topics.items()]
        end=time.monotonic()+a.seconds
        while time.monotonic()<end and rclpy.ok(): rclpy.spin_once(n,timeout_sec=.03)
        now=time.monotonic()
        def msg(k): return samples[k][1] if k in samples else None
        def fresh(k,limit): return k in samples and 0<=now-samples[k][0]<limit
        def names(k): return [e.node_namespace.rstrip('/')+'/'+e.node_name for e in n.get_publishers_info_by_topic(topics[k][1])]
        def sim_sub(): return [e.node_namespace.rstrip('/')+'/'+e.node_name for e in n.get_subscriptions_info_by_topic('/ctrl_cmd') if e.node_name.lower()=='moraisimnode']
        def one(k,name): return names(k)==['/'+name]
        def speed():
            e=msg('ego');return math.hypot(e.velocity.x,e.velocity.y,e.velocity.z)*3.6 if e is not None else math.nan
        class View:
            data={k:m for k,(t,m) in samples.items()}
            def fresh(self,k,s): return fresh(k,s)
            def count_publishers(self,t):return n.count_publishers(t)
        old_reason=original.MoraiSafetyGuard.check(View())
        sup=msg('supervisor'); stop=msg('stop'); ego=msg('ego'); gate=msg('gate'); op=msg('operation'); gear=msg('gear'); mrm=msg('mrm')
        latch_same=latch.exists() and latch.read_bytes()==before
        owner_graph=one('ctrl',OWNER) and sim_sub()==['/MoraiSimNode']
        # Graph identity is not independent OS lock/authorization proof.
        observed={'latch_preserved':latch_same,'single_expected_graph_owner':owner_graph,
          'brake_command_fresh':fresh('ctrl',.4) and parked_cmd(msg('ctrl')),
          'private_brake_fresh':fresh('private',.5) and parked_cmd(msg('private')) and one('private','morai_vehicle_interface_v5'),
          'parked_feedback_fresh':fresh('ego',.5) and math.isfinite(speed()) and speed()<.18 and ego is not None and .9<=ego.brake<=1.,
          'guard_stop_asserted':fresh('stop',.6) and one('stop','kcity_independent_stop_guard_v1') and stop.data is True,
          'supervisor_blocked':fresh('supervisor',.6) and one('supervisor','kcity_safety_supervisor_v1') and sup.data.split('|',1)[0].strip()=='BLOCKED'}
        # Populate observable V3 fields only. Deliberately keep missing proofs False.
        e=lab.Evidence(persistent_latch=latch.exists(),ctrl_publishers=len(names('ctrl')),
            ego_fresh=fresh('ego',.5),gear_drive=fresh('gear',1.) and gear.report==GearReport.DRIVE,
            mrm_normal=fresh('mrm',1.) and mrm.state==MrmState.NORMAL and mrm.behavior==MrmState.NONE,
            gate_paused=not fresh('gate',2.) or bool(gate.data),
            op_stopped=not fresh('operation',2.) or op.mode==1,
            op_autonomous=fresh('operation',2.) and op.mode==2 and op.is_autoware_control_enabled and not op.is_in_transition,
            stop_requested=not fresh('stop',.6) or bool(stop.data),
            supervisor_ready=fresh('supervisor',.6) and one('supervisor','kcity_safety_supervisor_v1') and sup.data.split('|',1)[0].strip()=='READY',
            speed_kmh=speed(),brake_feedback=float(ego.brake) if ego is not None else 0.,candidate_fresh=fresh('candidate',.5))
        print('===== LIVE READ-ONLY EVIDENCE =====')
        for k,ok in observed.items():print(k+':', 'OBSERVED' if ok else 'NOT_CONFIRMED')
        print('SPEED_KMH:',speed(),'MAX_SAMPLED_KMH:',max(peaks) if peaks else None,'EGO_BRAKE:',getattr(ego,'brake',None))
        print('CTRL_OWNERS:',names('ctrl'),'MORAI_SUBSCRIBERS:',sim_sub())
        print('LEGACY_GUARD:',old_reason)
        print('SUPERVISOR:',getattr(sup,'data',None))
        print('GATE_PAUSED:',getattr(gate,'data',None),'OPERATION_MODE:',getattr(op,'mode',None))
        print('WATCHDOG:',getattr(msg('watchdog'),'data',None),'RELAY_HB_SAMPLES:',counts.get('relay_hb',0),'GUARD_HB_SAMPLES:',counts.get('guard_hb',0))
        print('V3_PREPARE_SHADOW:',lab.ready_parked(e),'V3_ACTIVE_SHADOW:',lab.active_ok(e,msg('candidate'),core))
        print('UNPROVEN: moving_brake_verified, independent_monitor_ready, owner_verified, session_verified, sim_verified, operator_ack, safety_fresh, stop_latch_release')
        print('PARKED_SNAPSHOT:', 'OBSERVED' if all(observed.values()) else 'INCOMPLETE')
        print('LIVE DRIVE AUTHORIZED: NO | NO COMMANDS SENT | LATCH_UNCHANGED:',latch_same)
        return 0 if all(observed.values()) else 2
    finally:
        if n is not None: n.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':sys.exit(main())
