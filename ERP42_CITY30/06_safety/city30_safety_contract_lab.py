#!/usr/bin/env python3
"""Source-derived, offline safety contract lab. No ROS, gRPC, live files, or drive authorization.
All messages, endpoint identities, and future-ready conditions below are synthetic fixtures.
"""
import argparse
import ast
import hashlib
import json
import math
import re
from pathlib import Path
from types import SimpleNamespace as N
from dataclasses import dataclass


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def read_safety(path):
    text = path.read_text()
    sources = {}
    for m in re.finditer(r'^===== SOURCE: (.+?) =====\n([0-9a-f]{64})  .+?\n', text, re.M):
        body = text[m.end():].split('\n===== ', 1)[0]
        require(hashlib.sha256(body.encode()).hexdigest() == m.group(2), 'hash mismatch: '+m.group(1))
        sources[m.group(1)] = body
    require(set(sources) == {'kcity_independent_stop_guard_v1.py', 'kcity_safety_supervisor_v1.py'}, 'missing safety sources')
    latch = json.loads(text.split('===== PERSISTENT STOP LATCH =====\n', 1)[1])
    require(latch.get('blocked') is True, 'expected historical blocked latch')
    return sources, latch


def read_stage(path):
    text = path.read_text()
    report = json.loads(text.split('===== INTEGRATION REPORT =====\n',1)[1].split('===== EXISTING STAGED SOURCES =====',1)[0])
    parts = re.split(r'^===== FILE: (.+?) =====\n', text, flags=re.M)
    files = {}
    for i in range(1, len(parts), 2):
        name = Path(parts[i]).name
        body = parts[i+1].split('===== ORIGINAL INTEGRATION SCRIPT =====',1)[0].rstrip('\n')
        require(hashlib.sha256(body.encode()).hexdigest()==report['files'][name], 'hash mismatch: '+name)
        files[name] = body
    require(set(files)==set(report['files']) and report['drive_authorized'] is False, 'bad stage report')
    return files


def extract_method(source, class_name, method, ns):
    tree = ast.parse(source)
    cls = next(x for x in tree.body if isinstance(x, ast.ClassDef) and x.name==class_name)
    node = next(x for x in cls.body if isinstance(x, ast.FunctionDef) and x.name==method)
    exec(compile(ast.Module(body=[node],type_ignores=[]), class_name+'.'+method, 'exec'), ns)
    return ns[method]


@dataclass
class TripPlan:
    """Proposed advisory trip logic, NOT a runtime permit or actuator.
    PARKED is the only real project state covered; ACTIVE_FIXTURE is fictional.
    A trip remains sticky until process end. No reset or resume operation.
    """
    tripped: bool = False
    reason: str = ''

    def evaluate(self, *, phase, latch_present, guard_stop, supervisor_ready,
                 evidence_fresh, owner_ok, cmd_kind, speed_kmh, ego_fresh,
                 monitor_ok, cap=3.0):
        if self.tripped:
            return 'BRAKE_AND_PAUSE_REQUEST'
        if phase == 'PARKED':
            # Expected blocked Guard/Supervisor is not itself a parked fault.
            bad = (not latch_present or guard_stop is not True or supervisor_ready is not False
                   or not evidence_fresh or not owner_ok or cmd_kind!='NORMAL_BRAKE'
                   or not ego_fresh or not monitor_ok or not math.isfinite(speed_kmh)
                   or not 0 <= speed_kmh < 0.18)
            reason = 'PARKED_CONTRACT_BROKEN' if bad else ''
        elif phase == 'ACTIVE_FIXTURE':
            # Hypothetical inputs only, never used to enable a live vehicle.
            checks = [('LATCH_PRESENT',not latch_present),('GUARD_STOP',guard_stop is False),
                      ('SUPERVISOR_BLOCKED',supervisor_ready is True),('STALE_SAFETY',evidence_fresh),
                      ('OWNER_FAULT',owner_ok),('INVALID_CMD',cmd_kind in ('NORMAL_BRAKE','DRIVE')),
                      ('EGO_STALE',ego_fresh),('MONITOR_LOST',monitor_ok),
                      ('SPEED_OUT_OF_RANGE',math.isfinite(speed_kmh) and 0 <= speed_kmh <= cap)]
            reason = next((name for name,ok in checks if not ok),'')
        else:
            reason = 'UNKNOWN_PHASE'
        if reason:
            self.tripped = True
            self.reason = reason
            return 'BRAKE_AND_PAUSE_REQUEST'
        return 'HOLD_BRAKE' if phase == 'PARKED' else 'NO_NEW_VETO_NOT_A_PERMIT'


class Msg:
    def __init__(self, data=None): self.data=data


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--safety',type=Path,required=True)
    p.add_argument('--stage',type=Path,required=True)
    args=p.parse_args()
    safety,latch=read_safety(args.safety); stage=read_stage(args.stage)
    print('SOURCE_HASHES: 5/5 MATCH')
    print('EXPORTED_LATCH:',latch['reason'])
    passed=[]
    def check(label, ok):
        require(ok,label); passed.append(label); print('PASS:',label)
    clock=N(monotonic=lambda:10.)
    captured={}; events=[]
    def pub(key): return N(publish=lambda m:captured.update({key:m.data}))
    # Execute original Guard tick with inert test doubles. No file writer or ROS calls.
    gns={'time':clock,'Bool':Msg,'String':Msg,'SESSION':N(exists=lambda:False),'LATCH':N(exists=lambda:True),'latch_stop':lambda reason:events.append(reason),'classify_guard_fault':lambda *a:'HEALTHY'}
    guard_tick=extract_method(safety['kcity_independent_stop_guard_v1.py'],'IndependentStopGuard','tick',gns)
    guard=N(ticks=0,guard_at=9.9,watchdog_state='ALIVE',watchdog_at=9.9,
            count_publishers=lambda topic:1,brake_pub=None,failover_engaged=False,
            failover_missing_since=None,failover_seen_guard=True,failover_tick=lambda *a:None,
            stop_pub=pub('stop'),reason_pub=pub('reason'),last_report=10.)
    guard_tick(guard)
    check('actual Guard always requests stop',captured['stop'] is True and 'LIVE_OUTPUT_NOT_AUTHORIZED' in captured['reason'])
    check('actual Guard rejects external parked writer', 'UNEXPECTED_CTRL_PUBLISHER' in events)
    # Original supervisor uses actual Guard output, but no ROS objects.
    sns={'time':clock,'String':Msg}
    sup_tick=extract_method(safety['kcity_safety_supervisor_v1.py'],'SafetySupervisor','tick',sns)
    sup=N(stop_at=9.9,stop_request=captured['stop'],guard_at=9.9,reason=captured['reason'],count_ctrl_publishers=lambda:1,pub=pub('sup'),get_logger=lambda:N(info=lambda *a,**k:None))
    sup_tick(sup)
    check('actual Supervisor blocks Guard stop',captured['sup'].startswith('BLOCKED') and 'STOP_REQUEST_ACTIVE' in captured['sup'])
    sup.stop_request=False;sup_tick(sup)
    check('actual Supervisor still blocks synthetic stop false','INDEPENDENT_BRAKE_NOT_VERIFIED' in captured['sup'] and captured['sup'].startswith('BLOCKED'))
    sup.stop_request=True;sup_tick(sup)
    # Execute original V5 veto method with simulated endpoint metadata.
    endpoints={'/morai/kcity/independent_stop_request':'kcity_independent_stop_guard_v1','/morai/kcity/safety_supervisor/status':'kcity_safety_supervisor_v1','/city30_integrated_lab/validated_final_cmd':'morai_vehicle_interface_v5','/city30_integrated_lab/actuator_output':'city30_integrated_lab_relay'}
    v5_veto=extract_method(stage['city30_v5_final_output_lab.py'],'MoraiVehicleInterfaceV5','independent_veto_clear',{'time':clock})
    v5=N(integration_latch=N(exists=lambda:True),integration_samples={'stop':(Msg(captured['stop']),9.9),'supervisor':(Msg(captured['sup']),9.9)},get_publishers_info_by_topic=lambda t:[N(node_name=endpoints[t],node_namespace='/')],get_name=lambda:'morai_vehicle_interface_v5',get_namespace=lambda:'/')
    check('actual V5 refuses with exported latch',v5_veto(v5) is False)
    # This is a fake Path object only, not a file deletion.
    v5.integration_latch=N(exists=lambda:False)
    check('actual V5 refuses actual Guard/Supervisor output even without fixture latch',v5_veto(v5) is False)
    # Load only original classifier and policy; no main(), ROS, or actuator.
    tree=ast.parse(stage['city30_actual_message_relay_lab.py'])
    sub=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in ('classify','Policy')]
    ns={'dataclass':dataclass,'math':math,'__name__':__name__}
    exec(compile(ast.Module(body=sub,type_ignores=[]),'relay_policy','exec'),ns)
    policy=ns['Policy']()
    check('actual Relay refuses arm with current veto',not policy.arm(stationary=True,independent_ready=False,fresh_brake=True,endpoints_ok=True,reviewed_release=False))
    c=N(longl_cmd_type=1,velocity=0.,accel=0.,acceleration=0.,brake=1.,front_steer=0.,rear_steer=0.)
    check('actual Relay returns brake',policy.decide(kind=ns['classify'](c),fresh=True,independent_ready=False,endpoints_ok=True,reviewed_release=False,motion_allowed=False)=='BRAKE')
    base=dict(phase='PARKED',latch_present=True,guard_stop=True,supervisor_ready=False,evidence_fresh=True,owner_ok=True,cmd_kind='NORMAL_BRAKE',speed_kmh=0.,ego_fresh=True,monitor_ok=True)
    check('new parked contract holds brake without repeat pause',TripPlan().evaluate(**base)=='HOLD_BRAKE')
    for k,v in [('latch_present',False),('owner_ok',False),('cmd_kind','DRIVE'),('speed_kmh',.2),('monitor_ok',False),('evidence_fresh',False),('ego_fresh',False)]:
        t=TripPlan();check('new parked trip: '+k,t.evaluate(**{**base,k:v})=='BRAKE_AND_PAUSE_REQUEST' and t.evaluate(**base)=='BRAKE_AND_PAUSE_REQUEST')
    active={**base,'phase':'ACTIVE_FIXTURE','latch_present':False,'guard_stop':False,'supervisor_ready':True,'cmd_kind':'DRIVE','speed_kmh':2.}
    check('hypothetical healthy active has no additional veto, NOT a permit',TripPlan().evaluate(**active)=='NO_NEW_VETO_NOT_A_PERMIT')
    check('hypothetical normal stop is not an emergency',TripPlan().evaluate(**{**active,'cmd_kind':'NORMAL_BRAKE'})=='NO_NEW_VETO_NOT_A_PERMIT')
    for k,v in [('latch_present',True),('guard_stop',True),('supervisor_ready',False),('owner_ok',False),('cmd_kind','INVALID'),('speed_kmh',3.01),('speed_kmh',float('nan')),('monitor_ok',False),('evidence_fresh',False),('ego_fresh',False)]:
        t=TripPlan();check('hypothetical sticky trip: '+k+'='+str(v),t.evaluate(**{**active,k:v})=='BRAKE_AND_PAUSE_REQUEST' and t.evaluate(**active)=='BRAKE_AND_PAUSE_REQUEST')
    print('OFFLINE_CONTRACT:',len(passed),'PASS')
    print('CURRENT CONTRACT: BLOCKED; NO LIVE RELEASE PATH')
    print('LIVE FILES CHANGED: NO | ROS PUBLISHERS: NONE | GRPC REQUESTS: NONE')
    print('MOVING BRAKING VERIFIED: NO | DRIVE AUTHORIZED: NO')

if __name__=='__main__': main()
