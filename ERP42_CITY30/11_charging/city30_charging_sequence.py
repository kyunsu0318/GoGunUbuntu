#!/usr/bin/env python3
"""K-City simulated charging sequence core. No ROS, hardware or actuator I/O.
Coordinates, SOC targets and timing are configuration, not verified K-City data.
All inputs must be supplied by a future trusted integration layer. Return intent
is not drive authority. The demo is synthetic, not a MORAI result.
"""
from dataclasses import dataclass
from enum import Enum
import argparse
import math

class Phase(str, Enum):
    OUTBOUND='OUTBOUND'
    CHARGING='CHARGING'
    CHARGE_COMPLETE='CHARGE_COMPLETE'
    RETURNING='RETURNING'
    COMPLETE='COMPLETE'
    FAULT='FAULT'

@dataclass(frozen=True)
class Config:
    pad_xy: tuple[float,float]
    home_xy: tuple[float,float]
    arrival_radius_m: float
    initial_soc: float
    target_soc: float
    charge_rate_pct_s: float
    dwell_s: float=2.0
    max_gap_s: float=0.5
    def __post_init__(self):
        if not all(math.isfinite(v) for v in (*self.pad_xy,*self.home_xy,self.arrival_radius_m,self.initial_soc,self.target_soc,self.charge_rate_pct_s,self.dwell_s,self.max_gap_s)):
            raise ValueError('nonfinite config')
        if len(self.pad_xy)!=2 or len(self.home_xy)!=2 or not (0<=self.initial_soc<self.target_soc<=100 and min(self.arrival_radius_m,self.charge_rate_pct_s,self.dwell_s,self.max_gap_s)>0):
            raise ValueError('invalid config')
        if math.dist(self.pad_xy,self.home_xy)<=2*self.arrival_radius_m:
            raise ValueError('overlapping goal zones')

@dataclass(frozen=True)
class Feedback:
    t: float
    x: float
    y: float
    speed_kmh: float
    brake: float
    gate_paused: bool
    control_disabled: bool
    arrival_confirmed: bool
    healthy: bool

class Sequence:
    def __init__(self,cfg):
        self.cfg=cfg;self.phase=Phase.OUTBOUND;self.soc=cfg.initial_soc
        self.last=None;self.dwell=0.;self.reason=None
    def fault(self,reason):
        self.phase=Phase.FAULT;self.reason=reason;return self.phase
    def parked(self,s,goal):
        return (math.dist((s.x,s.y),goal)<=self.cfg.arrival_radius_m and 0<=s.speed_kmh<.18
                and .9<=s.brake<=1 and s.gate_paused is True and s.control_disabled is True and s.arrival_confirmed is True)
    def update(self,s):
        if self.phase in (Phase.FAULT,Phase.COMPLETE):return self.phase
        if not all(math.isfinite(v) for v in (s.t,s.x,s.y,s.speed_kmh,s.brake)) or not (s.speed_kmh>=0 and 0<=s.brake<=1):return self.fault('INVALID_FEEDBACK')
        if s.healthy is not True:return self.fault('UNHEALTHY_FEEDBACK')
        dt=0. if self.last is None else s.t-self.last.t
        if self.last is not None and not 0<dt<=self.cfg.max_gap_s:return self.fault('STALE_OR_NONMONOTONIC_FEEDBACK')
        prev=self.last;self.last=s
        if self.phase in (Phase.OUTBOUND,Phase.RETURNING):
            goal=self.cfg.pad_xy if self.phase==Phase.OUTBOUND else self.cfg.home_xy
            parked=self.parked(s,goal)
            self.dwell=self.dwell+dt if parked and prev is not None and self.parked(prev,goal) else 0.
            if self.dwell>=self.cfg.dwell_s:
                self.phase=Phase.CHARGING if self.phase==Phase.OUTBOUND else Phase.COMPLETE;self.dwell=0.
        elif self.phase in (Phase.CHARGING,Phase.CHARGE_COMPLETE):
            if not self.parked(s,self.cfg.pad_xy):return self.fault('CHARGING_PARK_CONDITION_LOST')
            if self.phase==Phase.CHARGING:
                self.soc=min(self.cfg.target_soc,self.soc+dt*self.cfg.charge_rate_pct_s)
                if self.soc>=self.cfg.target_soc:self.phase=Phase.CHARGE_COMPLETE
        return self.phase
    def return_intent(self,*,now,return_route_confirmed,normal_release_approved):
        # This is bookkeeping only, not a service call or authority generator.
        if self.phase!=Phase.CHARGE_COMPLETE:return False
        if self.last is None or not math.isfinite(now) or not 0<=now-self.last.t<=self.cfg.max_gap_s:return False
        if not self.parked(self.last,self.cfg.pad_xy):return False
        if return_route_confirmed is not True or normal_release_approved is not True:return False
        self.phase=Phase.RETURNING;self.dwell=0.;return True
    def report(self):
        return dict(phase=self.phase.value,virtual_soc=self.soc,fault=self.reason,actuator_io=False)

def selftest():
    # Explicitly fictional coordinates and SOC. No actual K-City claims.
    cfg=Config((10.,0.),(0.,0.),.5,20.,40.,10.)
    def fb(t,x=10.,speed=0.,brake=1.,paused=True,disabled=True,arrived=True,healthy=True):
        return Feedback(t,x,0.,speed,brake,paused,disabled,arrived,healthy)
    def advance(q,start,end,**kw):
        for i in range(start,end+1):q.update(fb(i*.25,**kw))
    def at_charge():
        q=Sequence(cfg);advance(q,0,8);assert q.phase==Phase.CHARGING;return q
    q=at_charge();advance(q,9,16);assert q.phase==Phase.CHARGE_COMPLETE and q.soc==40.;print('PASS arrival dwell + virtual charge')
    assert not q.return_intent(now=4.,return_route_confirmed=True,normal_release_approved=False);print('PASS deny return without normal release')
    assert not q.return_intent(now=5.,return_route_confirmed=True,normal_release_approved=True);print('PASS deny return on stale feedback')
    assert q.return_intent(now=4.,return_route_confirmed=True,normal_release_approved=True);advance(q,17,25,x=0.);assert q.phase==Phase.COMPLETE;print('PASS return intent + home arrival')
    q=at_charge();q.update(fb(2.25,speed=.5));assert q.phase==Phase.FAULT and q.soc==20.;print('PASS movement aborts charge')
    q=at_charge();q.update(fb(3.));assert q.phase==Phase.FAULT;print('PASS stale feedback aborts charge')
    q=Sequence(cfg);advance(q,0,16,x=9.);assert q.phase==Phase.OUTBOUND;print('PASS reject wrong location')
    q=Sequence(cfg);advance(q,0,16,arrived=False);assert q.phase==Phase.OUTBOUND;print('PASS reject unconfirmed arrival')
    q=at_charge();q.update(fb(2.25,healthy=False));assert q.phase==Phase.FAULT;print('PASS unhealthy feedback aborts charge')
    print('9/9 SYNTHETIC TESTS PASSED | NO ROS OR MORAI COMMANDS')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--self-test',action='store_true',required=True);p.parse_args();selftest()
