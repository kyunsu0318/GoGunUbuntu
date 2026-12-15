#!/usr/bin/env python3
"""Offline session-policy prototype; optional isolated ROS 2 message replay.
NEVER a live release path. No MORAI/gRPC, no live topics or latch/lock writes.
Evidence and motion in the lab are synthetic, not safety certification.
"""
import argparse
import ast
import hashlib
import math
import os
import re
import sys
import time
import types
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace as N


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def read_sources(path):
    text = path.read_text()
    matches = list(re.finditer(r'^===== SOURCE: (.+?) =====\n([0-9a-f]{64})  .+?\n', text, re.M))
    end = text.index('===== HISTORICAL STOP RECORDS =====')
    sources = {}
    for i, match in enumerate(matches):
        body = text[match.end():matches[i+1].start() if i+1 < len(matches) else end]
        require(body.endswith('\n'), 'export separator missing')
        body = body[:-1]
        require(hashlib.sha256(body.encode()).hexdigest() == match[2], 'hash mismatch: '+match[1])
        sources[match[1]] = body
    require(set(sources)=={'morai_safety_guard.py','kcity_session_policy_v2.py','kcity_actuator_core_v1.py','kcity_output_lease_v1.py'}, 'missing dependencies')
    return sources, text[end:].split('\n',1)[1].strip()


class FakeCmd:
    def __init__(self):
        self.longl_cmd_type=0
        self.velocity=self.accel=self.acceleration=self.brake=self.front_steer=self.rear_steer=0.


def load_old(sources, cmd_type):
    # The original policy has no ROS imports. The actuator core is loaded from
    # its actual functions only, with injected message type. No mains are run.
    policy = types.ModuleType('_city30_v2_fixture')
    sys.modules[policy.__name__] = policy
    exec(compile(sources['kcity_session_policy_v2.py'], policy.__name__, 'exec'), policy.__dict__)
    tree = ast.parse(sources['kcity_actuator_core_v1.py'])
    wanted={'safe_brake','valid_candidate','select_command'}
    nodes=[x for x in tree.body if isinstance(x,ast.FunctionDef) and x.name in wanted]
    require({x.name for x in nodes}==wanted,'core functions missing')
    ns={'math':math,'CtrlCmd':cmd_type}
    exec(compile(ast.Module(body=nodes,type_ignores=[]),'actual_core_fixture','exec'),ns)
    return policy,ns


@dataclass(frozen=True)
class Evidence:
    # Defaults are denied. All nondefault proofs in this lab are synthetic.
    sim_verified: bool=False
    operator_ack: bool=False
    session_verified: bool=False
    moving_brake_verified: bool=False
    independent_monitor_ready: bool=False
    owner_verified: bool=False
    ctrl_publishers: int=0
    safety_fresh: bool=False
    ego_fresh: bool=False
    gear_drive: bool=False
    mrm_normal: bool=False
    gate_paused: bool=True
    op_stopped: bool=True
    op_autonomous: bool=False
    stop_requested: bool=True
    stop_latched: bool=True
    supervisor_ready: bool=False
    persistent_latch: bool=True
    speed_kmh: float=0.
    brake_feedback: float=0.
    candidate_fresh: bool=False


def common(e):
    # Retain the original actual-speed guard limit of 1.5 km/h.
    return all((e.sim_verified,e.operator_ack,e.session_verified,
                e.moving_brake_verified,e.independent_monitor_ready,
                e.owner_verified,e.ctrl_publishers==1,e.safety_fresh,
                e.ego_fresh,e.gear_drive,e.mrm_normal,not e.persistent_latch,
                math.isfinite(e.speed_kmh),0<=e.speed_kmh<=1.5))


def stationary(e):
    return math.isfinite(e.speed_kmh) and 0<=e.speed_kmh<.1


def ready_parked(e):
    return (common(e) and stationary(e) and e.gate_paused and e.op_stopped
            and not e.op_autonomous and e.stop_requested and e.stop_latched
            and not e.supervisor_ready and math.isfinite(e.brake_feedback)
            and .9<=e.brake_feedback<=1.)


def candidate_ok(c, core):
    # Actual legacy 1 km/h cap remains; lab does not expand limits.
    return (core['valid_candidate'](c) and c.acceleration==0.
            and c.rear_steer==0. and (c.longl_cmd_type!=1 or c.front_steer==0.))


def active_ok(e,c,core):
    return (common(e) and not e.gate_paused and not e.op_stopped
            and e.op_autonomous and not e.stop_requested and not e.stop_latched
            and e.supervisor_ready and e.candidate_fresh and candidate_ok(c,core))


class SessionLab:
    """Advisory state machine, only consumed by the isolated test harness."""
    def __init__(self):
        self.phase='BLOCKED'; self.reason='INIT'; self.handoff_at=None
    def step(self,event,e,c,core,now):
        if self.phase=='FAULT_LATCHED':
            return 'BRAKE_AND_PAUSE_FIXTURE'
        if e.persistent_latch or event=='ABORT':
            self.phase='FAULT_LATCHED'; self.reason='PERSISTENT_LATCH_OR_ABORT'
            return 'BRAKE_AND_PAUSE_FIXTURE'
        if self.phase=='BLOCKED':
            if event=='PREPARE' and ready_parked(e):
                self.phase='PREPARED'; self.reason='PARKED_PROOFS_FIXTURE'
            return 'BRAKE_FIXTURE'
        if self.phase=='PREPARED':
            if not ready_parked(e):
                return self.trip('PREPARE_PROOFS_LOST')
            if event=='REQUEST_HANDOFF':
                self.phase='HANDOFF_PENDING'; self.handoff_at=now
            elif event!='TICK':
                return self.trip('UNEXPECTED_PREPARE_EVENT')
            return 'BRAKE_FIXTURE'
        if self.phase=='HANDOFF_PENDING':
            if not common(e) or not stationary(e) or now-self.handoff_at>=3.:
                return self.trip('HANDOFF_PROOFS_OR_TIMEOUT')
            if event=='CONFIRM_HANDOFF':
                if not active_ok(e,c,core):
                    return self.trip('CONFIRM_DENIED')
                self.phase='ACTIVE_FIXTURE'; self.reason='SYNTHETIC_CONFIRM_ONLY'
                return 'BRAKE_FIXTURE' # no command forwarding on transition tick
            if event!='TICK' or not ready_parked(e):
                return self.trip('HANDOFF_UNEXPECTED_CHANGE')
            return 'BRAKE_FIXTURE'
        if self.phase=='ACTIVE_FIXTURE':
            if event!='TICK' or not active_ok(e,c,core):
                return self.trip('ACTIVE_SAFETY_LOST')
            return 'CANDIDATE_FIXTURE' # not an actuator permission
        return self.trip('UNKNOWN_PHASE')
    def trip(self, reason):
        self.phase='FAULT_LATCHED'; self.reason=reason
        return 'BRAKE_AND_PAUSE_FIXTURE'


def drive(core, speed=.5):
    c=core['safe_brake']();c.longl_cmd_type=2;c.velocity=speed;c.brake=0.
    return c


def fixtures():
    parked=Evidence(sim_verified=True,operator_ack=True,session_verified=True,
        moving_brake_verified=True,independent_monitor_ready=True,owner_verified=True,
        ctrl_publishers=1,safety_fresh=True,ego_fresh=True,gear_drive=True,mrm_normal=True,
        persistent_latch=False,brake_feedback=1.)
    active=replace(parked,gate_paused=False,op_stopped=False,op_autonomous=True,
                   stop_requested=False,stop_latched=False,supervisor_ready=True,candidate_fresh=True)
    return parked,active


def activate(core):
    p,a=fixtures(); s=SessionLab();c=drive(core)
    require(s.step('PREPARE',p,c,core,0.)=='BRAKE_FIXTURE' and s.phase=='PREPARED','prepare')
    require(s.step('REQUEST_HANDOFF',p,c,core,.1)=='BRAKE_FIXTURE' and s.phase=='HANDOFF_PENDING','request')
    require(s.step('CONFIRM_HANDOFF',a,c,core,.2)=='BRAKE_FIXTURE' and s.phase=='ACTIVE_FIXTURE','confirm')
    return s,p,a,c


def offline(sources):
    old,core=load_old(sources,FakeCmd); count=0
    def check(label,ok):
        nonlocal count
        require(ok,label); count+=1; print('PASS:',label)
    x=old.Inputs(**{k:True for k in ('simulated_environment_verified','operator_ack','stationary','gear_drive','gate_paused','operation_stopped','gate_fresh','operation_fresh','stop_requested','stop_fresh','stop_latched','watchdog_alive_fresh','guard_alive_fresh','candidate_fresh_valid','exclusive_writer_verified','brake_fallback_verified','session_id_verified')},ctrl_publishers=1)
    check('actual V2 denies prepare with one existing owner',not old.prepare_ok(x))
    x=replace(x,gate_paused=False,operation_stopped=False,stop_requested=False,stop_latched=False,stationary=False)
    check('actual V2 trips moving active state',old.step(old.Phase.SIM_ACTIVE,'TICK',x).phase==old.Phase.FAULT_LATCHED)
    check('actual actuator rejects 3 km/h candidate',not core['valid_candidate'](drive(core,3.)))
    s,p,a,c=activate(core)
    check('new fixture keeps same owner through prepare and confirm',s.phase=='ACTIVE_FIXTURE')
    check('new fixture handles moving tick',s.step('TICK',replace(a,speed_kmh=.5),c,core,.3)=='CANDIDATE_FIXTURE')
    check('normal brake does not latch',s.step('TICK',a,core['safe_brake'](),core,.4)=='CANDIDATE_FIXTURE' and s.phase=='ACTIVE_FIXTURE')
    check('normal motion can follow normal brake',s.step('TICK',a,c,core,.5)=='CANDIDATE_FIXTURE')
    for key,value in [('persistent_latch',True),('moving_brake_verified',False),('independent_monitor_ready',False),('owner_verified',False),('ctrl_publishers',0),('ctrl_publishers',2),('safety_fresh',False),('ego_fresh',False),('gear_drive',False),('mrm_normal',False),('gate_paused',True),('op_stopped',True),('op_autonomous',False),('stop_requested',True),('stop_latched',True),('supervisor_ready',False),('candidate_fresh',False),('speed_kmh',1.51),('speed_kmh',float('nan')),('session_verified',False),('operator_ack',False),('sim_verified',False)]:
        s,p,a,c=activate(core)
        check('sticky fixture fault '+key+'='+str(value),s.step('TICK',replace(a,**{key:value}),c,core,.3)=='BRAKE_AND_PAUSE_FIXTURE' and s.step('TICK',a,c,core,.4)=='BRAKE_AND_PAUSE_FIXTURE')
    s,p,a,c=activate(core)
    check('3 km/h remains denied in new fixture',s.step('TICK',a,drive(core,3.),core,.3)=='BRAKE_AND_PAUSE_FIXTURE')
    s=SessionLab();s.step('PREPARE',p,c,core,0.);s.step('REQUEST_HANDOFF',p,c,core,.1)
    check('handoff timeout latches',s.step('TICK',p,c,core,3.1)=='BRAKE_AND_PAUSE_FIXTURE')
    s=SessionLab();s.step('PREPARE',p,c,core,0.);s.step('REQUEST_HANDOFF',p,c,core,.1)
    check('moving at confirm denied',s.step('CONFIRM_HANDOFF',replace(a,speed_kmh=.2),c,core,.2)=='BRAKE_AND_PAUSE_FIXTURE')
    s=SessionLab()
    check('default evidence cannot prepare',s.step('PREPARE',Evidence(),c,core,0.)=='BRAKE_AND_PAUSE_FIXTURE')
    s=SessionLab()
    check('missing moving brake proof cannot prepare',s.step('PREPARE',replace(p,moving_brake_verified=False),c,core,0.)=='BRAKE_FIXTURE' and s.phase=='BLOCKED')
    print('OFFLINE_SESSION:',count,'PASS')


def ros_lab(sources):
    require(os.getenv('ROS_DOMAIN_ID')=='91' and os.getenv('ROS_LOCALHOST_ONLY')=='1' and not os.getenv('CYCLONEDDS_URI'),'ISOLATED LAB ONLY')
    import rclpy
    from rclpy.node import Node
    from morai_ros2_msgs.msg import CtrlCmd
    _,core=load_old(sources,CtrlCmd)
    rclpy.init(args=[]); pub_node=Node('city30_v3_fixture_owner'); obs=Node('city30_v3_fixture_observer')
    topic='/city30_session_v3_lab/fixture_output'; received=[]
    pub=pub_node.create_publisher(CtrlCmd,topic,10)
    sub=obs.create_subscription(CtrlCmd,topic,received.append,10)
    try:
        end=time.monotonic()+4
        while time.monotonic()<end and (pub.get_subscription_count()!=1 or obs.count_publishers(topic)!=1):
            rclpy.spin_once(obs,timeout_sec=.05)
        require(pub.get_subscription_count()==1 and obs.count_publishers(topic)==1,'fixture graph unavailable')
        s=SessionLab();p,a=fixtures();c=drive(core)
        tests=[('prepare','PREPARE',p,c,1),('request','REQUEST_HANDOFF',p,c,1),('confirm','CONFIRM_HANDOFF',a,c,1),('moving','TICK',replace(a,speed_kmh=.5),c,2),('normal stop','TICK',a,core['safe_brake'](),1),('normal resume','TICK',a,c,2),('stale','TICK',replace(a,candidate_fresh=False),c,1),('recovered stays latched','TICK',a,c,1)]
        for i,(label,event,e,candidate,expected) in enumerate(tests):
            result=s.step(event,e,candidate,core,i*.1)
            out=core['safe_brake']()
            if result=='CANDIDATE_FIXTURE':
                out,why=core['select_command'](candidate,stop_requested=False,watchdog_ok=True,guard_ready=True,authority_approved=True,candidate_fresh=True,exclusive_owner=True)
                require(why=='VALID_CANDIDATE','legacy core rejected fixture')
            old_count=len(received);pub.publish(out)
            end=time.monotonic()+1
            while len(received)==old_count and time.monotonic()<end:
                rclpy.spin_once(obs,timeout_sec=.05)
            require(len(received)>old_count,'fixture output timeout')
            m=received[-1]
            require(obs.count_publishers(topic)==1 and m.longl_cmd_type==expected,'fixture mismatch: '+label)
            require((m.brake==1. and m.velocity==0.) if expected==1 else (m.brake==0. and abs(m.velocity-.5)<1e-6),'fixture value mismatch')
            print('PASS: ROS FIXTURE',label,s.phase,flush=True)
        print('ROS_SESSION_REPLAY: 8/8 PASS | SAME PRIVATE TOPIC OWNER')
    finally:
        obs.destroy_node();pub_node.destroy_node();rclpy.try_shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path,required=True);p.add_argument('--ros-lab',action='store_true');args=p.parse_args()
    sources,history=read_sources(args.source)
    print('DEPENDENCY_HASHES: 4/4 MATCH')
    print('HISTORICAL_EXPORT:', 'NONEMPTY' if history else 'EMPTY; ROOT CAUSE UNKNOWN')
    offline(sources)
    if args.ros_lab:ros_lab(sources)
    print('LIVE DRIVE AUTHORIZED: NO | LIVE FILES CHANGED: NO | MOVING BRAKE VERIFIED: NO')

if __name__=='__main__':main()
