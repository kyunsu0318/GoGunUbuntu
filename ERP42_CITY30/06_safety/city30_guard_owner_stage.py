#!/usr/bin/env python3
"""Offline source correction for parked single writer; never starts ROS or releases stop."""
import ast
import hashlib
import json
from pathlib import Path

HOME = Path.home()
TOOLS = HOME / 'morai_ws/tools'
STAGE = HOME / 'city30_integration_stage'
GUARD = 'kcity_independent_stop_guard_v1.py'
SUPERVISOR = 'kcity_safety_supervisor_v1.py'
RELAY = 'city30_parked_single_writer'
PRODUCER = 'morai_vehicle_interface_v5'
PRIVATE = '/morai/city30/validated_final_cmd'
HELPER = '''def parked_output_contract(public, private, simulator):
    # Exact graph names, not publisher count alone; this is not a release.
    return (public == [("/", "city30_parked_single_writer")]
            and private == [("/", "morai_vehicle_interface_v5")]
            and simulator.count(("/", "MoraiSimNode")) == 1)


def endpoint_names(node, topic, subscriber=False):
    method = (node.get_subscriptions_info_by_topic if subscriber
              else node.get_publishers_info_by_topic)
    return [(x.node_namespace, x.node_name) for x in method(topic)]


def parked_graph_contract(node):
    return parked_output_contract(
        endpoint_names(node, "/ctrl_cmd"),
        endpoint_names(node, "/morai/city30/validated_final_cmd"),
        endpoint_names(node, "/ctrl_cmd", subscriber=True))


'''
# Case-insensitive simulator name, consistent with the deployed parked handoff.
HELPER = HELPER.replace('simulator.count(("/", "MoraiSimNode")) == 1',
                        'sum(ns == "/" and name.lower() == "moraisimnode"\n                    for ns, name in simulator) == 1')

def require(ok, message):
    if not ok: raise RuntimeError(message)

def digest(s): return hashlib.sha256(s.rstrip('\n').encode()).hexdigest()

def replace(s, old, new):
    require(s.count(old) == 1, 'Unexpected source anchor: ' + old[:80])
    return s.replace(old, new, 1)

def candidate_guard(s):
    s = replace(s, 'class IndependentStopGuard(Node):', HELPER + 'class IndependentStopGuard(Node):')
    s = replace(s, '        if ctrl_pubs != expected_pubs and not discovery_grace:', '''        parked_relay = (self.brake_pub is None and not self.failover_test_enabled
                        and not self.moving_failover_armed and parked_graph_contract(self))
        if parked_relay:
            reasons.append("PARKED_RELAY_GRAPH_MATCH")
        if not parked_relay:''')
    # In this candidate, old test-output modes are explicitly forbidden; the new relay owns output.
    s = replace(s, '        self.failover_seen_guard = False', '''        if self.failover_test_enabled or self.moving_failover_armed:
            raise RuntimeError("Parked single-writer guard: legacy failover modes prohibited")
        self.failover_seen_guard = False''')
    return s

def candidate_supervisor(s):
    s = replace(s, 'class SafetySupervisor(Node):', HELPER + 'class SafetySupervisor(Node):')
    s = replace(s, "        elif pubs > 1:\n            blockers.append('MULTIPLE_CTRL_PUBLISHERS')", '''        elif pubs > 1:
            blockers.append('MULTIPLE_CTRL_PUBLISHERS')
        elif not parked_graph_contract(self):
            blockers.append('PARKED_OUTPUT_GRAPH_NOT_CONFIRMED')''')
    s = replace(s, "        blockers.append('INDEPENDENT_BRAKE_NOT_VERIFIED')", '''        blockers.append('INDEPENDENT_BRAKE_NOT_VERIFIED')
        blockers.append('PARKED_ONLY_NO_MOTION_RELEASE')''')
    return s

def validate(guard, supervisor):
    checks = []
    def check(name, ok):
        require(ok, name); checks.append(name)
    for name, src in [('guard',guard),('supervisor',supervisor)]:
        compile(src,name,'exec'); check(name+' syntax',True)
    ns={};exec(HELPER,ns);match=ns['parked_output_contract']
    p=[('/',RELAY)];i=[('/',PRODUCER)];sim=[('/','MoraiSimNode')]
    check('expected parked graph',match(p,i,sim))
    for name,args in [('missing output',([],i,sim)),('wrong output',([('/',PRODUCER)],i,sim)),('duplicate output',(p+p,i,sim)),('wrong namespace',([('/other',RELAY)],i,sim)),('missing producer',(p,[],sim)),('duplicate producer',(p,i+i,sim)),('wrong producer',(p,[('/','other')],sim)),('missing simulator',(p,i,[])),('duplicate simulator',(p,i,sim+sim))]:
        check('reject '+name,not match(*args))
    g=ast.parse(guard);s=ast.parse(supervisor)
    def tick(tree):return next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='tick')
    gt=ast.unparse(tick(g));st=ast.unparse(tick(s))
    check('guard always stop', 'request.data = True' in gt and 'request.data = False' not in gt)
    check('existing latch writes retained', 'latch_stop(\'UNEXPECTED_CTRL_PUBLISHER\')' in gt and 'latch_stop(\'UNVERIFIED_ACTIVE_SESSION\')' in gt)
    check('supervisor always blocked', "blockers.append('INDEPENDENT_BRAKE_NOT_VERIFIED')" in st and "blockers.append('PARKED_ONLY_NO_MOTION_RELEASE')" in st)
    check('legacy guard test modes prohibited', 'legacy failover modes prohibited' in guard)
    return checks

def stage():
    report=json.loads((STAGE/'report.json').read_text())
    original={n:(TOOLS/n).read_text() for n in (GUARD,SUPERVISOR)}
    for n,s in original.items():
        require(digest(s)==report['source_hashes'][n], 'Original source changed: '+n)
    candidates={GUARD:candidate_guard(original[GUARD]),SUPERVISOR:candidate_supervisor(original[SUPERVISOR])}
    checks=validate(candidates[GUARD],candidates[SUPERVISOR])
    target=STAGE/'guard_owner_correction'/'NOT_FOR_LIVE_USE'
    target.mkdir(parents=True,exist_ok=True)
    for n,s in candidates.items():
        p=target/n
        if p.exists():require(p.read_text()==s,'Existing candidate differs: '+n)
        else:p.write_text(s)
    (target/'report.json').write_text(json.dumps({'checks':checks,'hashes':{n:digest(s) for n,s in candidates.items()},'live_changes':False,'drive_authorized':False},indent=2))
    print('GUARD OWNER CORRECTION:',len(checks),'PASS')
    print('CANDIDATES:',target)
    print('LIVE FILES CHANGED: NO | LATCH CLEARED: NO | DRIVE AUTHORIZED: NO')

if __name__=='__main__':stage()
