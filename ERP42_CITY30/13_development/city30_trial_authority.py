#!/usr/bin/env python3
"""Pure policy for a bounded MORAI-only motion trial. NOT a ROS node or live release.
No actuator I/O, no file writes, no latch deletion. A future adapter must bind
all fields to verified observations and enforce the returned decision at the
single actuator owner. Do not use booleans supplied by an operator as evidence.
"""
from dataclasses import dataclass, replace
from enum import Enum, auto
import math

class State(Enum):
    IDLE = auto()
    ARMED = auto()
    ACTIVE = auto()
    STOPPING = auto()
    COMPLETE = auto()
    FAULT = auto()

@dataclass(frozen=True)
class Observation:
    # Values must come from independent, freshness-checked sources.
    now: float
    speed_kmh: float
    distance_m: float  # cumulative path distance since arm, never displacement
    brake: float
    sim_only: bool
    graph_ok: bool
    ego_fresh: bool
    cmd_fresh: bool
    guard_fresh: bool
    supervisor_fresh: bool
    relay_fresh: bool
    producer_fresh: bool
    mrm_normal: bool
    emergency_clear: bool
    holding_clear: bool
    availability_ok: bool
    gear_drive: bool
    fallback_verified: bool  # independent of the single writer; not yet verified
    trial_permit: bool  # separate genuine guard-authorized trial permit, NOT normal READY
    operator_stop: bool
    stationary_mode: bool  # STOP, disabled, paused
    autonomous_mode: bool  # AUTO, enabled, unpaused, gate and system agree
    brake_feedback_fresh: bool
    command_kind: str  # classified final V5 command, not raw preview
    command_speed_kmh: float

@dataclass(frozen=True)
class Decision:
    state: State
    allow_drive: bool
    reason: str

class TrialAuthority:
    MAX_COMMAND_KMH = 1.0
    HARD_SPEED_KMH = 1.5
    MAX_DISTANCE_M = 0.6
    ARM_SECONDS = 5.0
    ACTIVE_SECONDS = 3.0
    STOP_SECONDS = 2.0
    STATIONARY_KMH = 0.18
    def __init__(self):
        self.state = State.IDLE
        self.arm_at = self.active_at = self.stop_at = None
        self.last_time = self.last_distance = None
    def result(self, allow=False, reason=''):
        return Decision(self.state, allow, reason)
    def fault(self, reason):
        self.state = State.FAULT
        return self.result(False, reason)
    def common(self, o):
        if not all(math.isfinite(v) for v in (o.now,o.speed_kmh,o.distance_m,o.brake,o.command_speed_kmh)):
            return 'NONFINITE'
        if min(o.speed_kmh,o.distance_m,o.command_speed_kmh,o.brake)<0 or o.brake>1:
            return 'INVALID_RANGE'
        if self.last_time is not None and o.now<self.last_time:
            return 'CLOCK_REVERSED'
        if self.last_distance is not None and o.distance_m<self.last_distance:
            return 'DISTANCE_REVERSED'
        for name in ('sim_only','graph_ok','ego_fresh','cmd_fresh','guard_fresh','supervisor_fresh','relay_fresh','producer_fresh','mrm_normal','emergency_clear','holding_clear','availability_ok','gear_drive','fallback_verified','trial_permit','brake_feedback_fresh'):
            if getattr(o,name) is not True: return name.upper()
        if o.operator_stop: return 'OPERATOR_STOP'
        if o.speed_kmh>self.HARD_SPEED_KMH: return 'OVERSPEED'
        if o.command_kind not in ('NORMAL_BRAKE','DRIVE'): return 'INVALID_COMMAND'
        if o.command_kind=='DRIVE' and not 0<o.command_speed_kmh<=self.MAX_COMMAND_KMH: return 'COMMAND_SPEED_LIMIT'
        if o.command_kind=='NORMAL_BRAKE' and o.command_speed_kmh!=0: return 'INVALID_BRAKE'
        return None
    def arm(self,o,*,explicit_single_use_request):
        if self.state is not State.IDLE: return self.result(False,'NO_REARM')
        if explicit_single_use_request is not True: return self.result(False,'NO_EXPLICIT_REQUEST')
        reason=self.common(o)
        if reason: return self.fault(reason)
        if not o.stationary_mode or o.autonomous_mode or o.speed_kmh>self.STATIONARY_KMH or o.brake<.9 or o.command_kind!='NORMAL_BRAKE' or o.distance_m!=0:
            return self.fault('ARM_REQUIRES_PARKED_BRAKE')
        self.state=State.ARMED; self.arm_at=o.now; self.last_time=o.now;self.last_distance=o.distance_m
        return self.result(False,'ARMED_NOT_DRIVING')
    def step(self,o):
        if self.state in (State.IDLE,State.FAULT,State.COMPLETE): return self.result(False,'TERMINAL_OR_IDLE')
        reason=self.common(o)
        if reason: return self.fault(reason)
        self.last_time=o.now; self.last_distance=o.distance_m
        if self.state is State.ARMED:
            if o.now-self.arm_at>=self.ARM_SECONDS: return self.fault('ARM_TIMEOUT')
            if o.speed_kmh>self.STATIONARY_KMH or o.distance_m>.05 or o.brake<.9: return self.fault('MOTION_BEFORE_START')
            if not o.autonomous_mode: return self.result(False,'WAIT_AUTO')
            if o.stationary_mode: return self.fault('MODE_CONFLICT')
            if o.command_kind=='NORMAL_BRAKE': return self.result(False,'WAIT_DRIVE')
            self.state=State.ACTIVE;self.active_at=o.now
        if self.state is State.ACTIVE:
            if not o.autonomous_mode or o.stationary_mode: return self.fault('AUTO_LOST')
            if o.now-self.active_at>=self.ACTIVE_SECONDS or o.distance_m>=self.MAX_DISTANCE_M:
                self.state=State.STOPPING; self.stop_at=o.now
                return self.result(False,'TRIAL_BOUND_REACHED')
            if o.command_kind=='NORMAL_BRAKE':
                self.state=State.STOPPING;self.stop_at=o.now
                return self.result(False,'NORMAL_STOP_ENDS_TRIAL')
            return self.result(True,'BOUNDED_TRIAL_DRIVE')
        if self.state is State.STOPPING:
            if o.speed_kmh<=self.STATIONARY_KMH and o.brake>=.9:
                self.state=State.COMPLETE;return self.result(False,'STOP_CONFIRMED')
            if o.now-self.stop_at>=self.STOP_SECONDS: return self.fault('STOP_NOT_CONFIRMED')
            return self.result(False,'WAIT_BRAKE_FEEDBACK')
        return self.fault('UNKNOWN_STATE')

def self_test():
    o=Observation(now=100.,speed_kmh=0.,distance_m=0.,brake=1.,sim_only=True,graph_ok=True,ego_fresh=True,cmd_fresh=True,guard_fresh=True,supervisor_fresh=True,relay_fresh=True,producer_fresh=True,mrm_normal=True,emergency_clear=True,holding_clear=True,availability_ok=True,gear_drive=True,fallback_verified=True,trial_permit=True,operator_stop=False,stationary_mode=True,autonomous_mode=False,brake_feedback_fresh=True,command_kind='NORMAL_BRAKE',command_speed_kmh=0.)
    active=replace(o,now=101.,stationary_mode=False,autonomous_mode=True,command_kind='DRIVE',command_speed_kmh=.9)
    count=0
    def check(condition):
        nonlocal count
        assert condition
        count+=1
    def armed():
        p=TrialAuthority();assert p.arm(o,explicit_single_use_request=True).state is State.ARMED;return p
    check(not TrialAuthority().step(active).allow_drive)
    check(not TrialAuthority().arm(o,explicit_single_use_request=False).allow_drive)
    for key in ('sim_only','graph_ok','ego_fresh','cmd_fresh','guard_fresh','supervisor_fresh','relay_fresh','producer_fresh','mrm_normal','emergency_clear','holding_clear','availability_ok','gear_drive','fallback_verified','trial_permit','brake_feedback_fresh'):
        p=TrialAuthority();check(p.arm(replace(o,**{key:False}),explicit_single_use_request=True).state is State.FAULT)
        p=armed();check(p.step(active).allow_drive);check(p.step(replace(active,now=101.1,**{key:False})).state is State.FAULT)
        check(not p.step(replace(active,now=101.2)).allow_drive)
    p=armed();check(not p.step(replace(o,now=100.1)).allow_drive);check(p.step(active).allow_drive)
    check(p.step(replace(active,now=104.)).state is State.STOPPING)
    check(p.step(replace(o,now=104.2)).state is State.COMPLETE);check(not p.arm(o,explicit_single_use_request=True).allow_drive)
    for kw in ({'speed_kmh':1.51},{'command_speed_kmh':1.01},{'operator_stop':True},{'now':99.},{'distance_m':-1.},{'brake':float('nan')},{'autonomous_mode':False}):
        p=armed();check(p.step(active).allow_drive);check(p.step(replace(active,**kw)).state is State.FAULT)
    p=armed();check(p.step(active).allow_drive);check(p.step(replace(active,now=101.2,distance_m=.6)).state is State.STOPPING)
    check(p.step(replace(active,now=103.3,distance_m=.6,speed_kmh=.5,brake=0.)).state is State.FAULT)
    p=armed();check(p.step(active).allow_drive);check(p.step(replace(active,now=101.2,command_kind='NORMAL_BRAKE',command_speed_kmh=0.)).state is State.STOPPING)
    print(f'PURE POLICY CHECKS: {count} PASS; SYNTHETIC OBSERVATIONS ONLY; LIVE RELEASE: NOT IMPLEMENTED')

if __name__=='__main__': self_test()
