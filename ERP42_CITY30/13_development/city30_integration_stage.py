#!/usr/bin/env python3
"""CITY30 offline staging only. Does not import ROS, start/stop processes or send commands."""
import argparse, ast, copy, hashlib, json, math, os, sys, tempfile, time
from pathlib import Path
from types import SimpleNamespace as NS
from collections import deque

HASHES = {'morai_vehicle_interface_v5_city30_deploy.py': '6fd0efed42e10803448286f5a606692a6bc13f6a1034930eb4bb660fc3175022', 'kcity_city/city30_demo_motion_api.py': '7b71f1445d48ea1bd6ff4c5d1482f41e8ec44df05e4c301dfdef93b08cda2e4a', 'restore_obstacle_components.py': 'cf44a34d377cc71c72140f05c8327303be827724074a83c0a33501c000d18ed7', 'morai_command_converter.py': '856a3c61d3e529bbd91e94b9a31a6e86e72831cf026022c033e0bf2dca7016a0', 'city30_velocity_estimator.py': 'c24004d92bde4b1a9804b0bf9986f5cd574eada8538b5543f714743bc0937b61', 'kcity_independent_stop_guard_v1.py': '22990898aa756efaa8f783204af26cca2777a7b6a1ea5b1e0aed9ded0d1b46a8', 'kcity_safety_supervisor_v1.py': 'c3dd5bf4ab506f69ca02d4f766efbc1ff24a7b4bd1009b2c2c6a686e68986812', 'morai_guard_relay.py': '084592375afb2df10d0c15e99b66cfa906cfee64138f3b0eb17061656eed333a'}


def sha(s):
    return hashlib.sha256(s.rstrip('\n').encode()).hexdigest()


def replace(s, old, new):
    if s.count(old) != 1:
        raise RuntimeError('Source anchor not unique: '+old[:100])
    return s.replace(old,new,1)


def patch_interface(s):
    s=replace(s, 'import time\n', 'import time\nfrom pathlib import Path\nfrom std_msgs.msg import Bool, String\n')
    anchor='    def on_cmd(self, msg):\n'
    # These are new independent vetoes, not a mechanism to grant driving permission.
    sub='''        self.integration_samples = {}
        self.integration_latch = Path.home()/"morai_ws/state/kcity_independent_stop_latch_v1.json"
        self.integration_subs = []
        for key, cls, topic, durability in [
            ("stop", Bool, "/morai/kcity/independent_stop_request", DurabilityPolicy.TRANSIENT_LOCAL),
            ("supervisor", String, "/morai/kcity/safety_supervisor/status", DurabilityPolicy.VOLATILE),
        ]:
            self.integration_subs.append(self.create_subscription(
                cls, topic, lambda msg,k=key: self.integration_samples.update({k:(msg,time.monotonic())}),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=durability)))

    def independent_veto_clear(self):
        # The current guard/supervisor cannot establish independent braking.
        # Never treat absence, stale messages or a latch as permission.
        if self.integration_latch.exists():
            return False
        expected = {
            "stop": ("/morai/kcity/independent_stop_request", "kcity_independent_stop_guard_v1"),
            "supervisor": ("/morai/kcity/safety_supervisor/status", "kcity_safety_supervisor_v1"),
        }
        now = time.monotonic()
        for key, (topic, name) in expected.items():
            endpoints = self.get_publishers_info_by_topic(topic)
            if len(endpoints) != 1 or endpoints[0].node_name != name or endpoints[0].node_namespace != "/":
                return False
            record = self.integration_samples.get(key)
            if record is None or not 0 <= now-record[1] < 0.6:
                return False
        if self.integration_samples["stop"][0].data is not False:
            return False
        status = self.integration_samples["supervisor"][0].data
        if status.split("|",1)[0].strip() != "READY":
            return False
        pubs = self.get_publishers_info_by_topic("/ctrl_cmd")
        return (len(pubs)==1 and pubs[0].node_name==self.get_name()
                and pubs[0].node_namespace==self.get_namespace()
                and self.output_lock_fd is not None)

'''
    s=replace(s,anchor,sub+anchor)
    s=replace(s,'    def city30_safety_ok(self, require_drive=False):\n', '    def city30_safety_ok(self, require_drive=False):\n\n        if not self.independent_veto_clear():\n            return False\n')
    # Latch the loss of independent permission even before a drive command is sent.
    s=replace(s,'        # 실제 출력은 명시적 검증 전까지 비활성화\n        if not self.output_enabled or self.output_pub is None:', '''        if not self.independent_veto_clear():
            self.autonomous_authorized = False
            self.send_safe_brake()
            return

        # 실제 출력은 명시적 검증 전까지 비활성화
        if not self.output_enabled or self.output_pub is None:''')
    # The configured 35 degree limit is used only to unify preview with existing actuator logic.
    # No new claim of physical verification is made.
    s=replace(s,'                max_steering_rad=None\n','                max_steering_rad=math.radians(35.0)\n')
    s=replace(s,'f\'V4 변환 차단: {exc}\'','f\'V5 상태 미리보기 변환 차단: {exc}\'')
    return s


def patch_demo(s):
    # Retain every existing monitor. Add an early independent veto and event history.
    s=replace(s,'    "holding":"/system/emergency_holding"\n','''    "holding":"/system/emergency_holding",
    "independent_stop":"/morai/kcity/independent_stop_request",
    "supervisor":"/morai/kcity/safety_supervisor/status"
''')
    s=replace(s,'    return failures\n\nlast_safety_fault = None','''    for key in ["independent_stop", "supervisor"]:
        if not fresh(key,0.6):
            failures.append("STALE_OR_MISSING_"+key.upper())
    if "independent_stop" in samples and samples["independent_stop"].data is not False:
        failures.append("INDEPENDENT_STOP_ACTIVE")
    if "supervisor" in samples and samples["supervisor"].data.split("|",1)[0].strip() != "READY":
        failures.append("INDEPENDENT_SUPERVISOR_BLOCKED")
    if (Path.home()/"morai_ws/state/kcity_independent_stop_latch_v1.json").exists():
        failures.append("PERSISTENT_STOP_LATCH")
    return failures

last_safety_fault = None''')
    s=replace(s,'diagnostic_faults = {}\n','diagnostic_faults = {}\ndiagnostic_events = []\n')
    s=replace(s,'        if level==0:\n            diagnostic_faults.pop(status.name,None)','''        previous = diagnostic_faults.get(status.name)
        if (level and (previous is None or previous["level"] != level or previous["message"] != status.message)) or (not level and previous is not None):
            diagnostic_events.append({"time":now,"name":status.name,"level":level,"message":status.message,
                                      "values":{v.key:v.value for v in status.values}})
            if len(diagnostic_events)>2000:
                del diagnostic_events[:-2000]
        if level==0:
            diagnostic_faults.pop(status.name,None)''')
    s=replace(s,'                "diagnostic_faults":recent_faults()\n','                "diagnostic_faults":recent_faults(),\n                "diagnostic_events":diagnostic_events\n') if '                "diagnostic_faults":recent_faults()\n' in s else replace(s,'            "diagnostic_faults":recent_faults()\n','            "diagnostic_faults":recent_faults(),\n            "diagnostic_events":diagnostic_events\n')
    return s


def patch_recovery(s):
    return replace(s,'            "~/input/points:="+RAW,\n            "~/output/points:="+CROP','            "input:="+RAW,\n            "output:="+CROP')


def functions_only(s, names, env, cls=None):
    tree=ast.parse(s)
    body=tree.body if cls is None else next(x.body for x in tree.body if isinstance(x,ast.ClassDef) and x.name==cls)
    picked=[x for x in body if isinstance(x,ast.FunctionDef) and x.name in names]
    if {x.name for x in picked}!=set(names): raise RuntimeError('missing test functions')
    exec(compile(ast.Module(body=picked,type_ignores=[]),'<extracted-methods>','exec'),env)
    return env


def run_tests(original, staged):
    passed=[]
    def check(name, cond):
        if not cond: raise AssertionError(name)
        passed.append(name)
        print('PASS',name)
    env={'math':math,'time':time,'deque':deque}
    functions_only(original['morai_command_converter.py'],['convert_control','build_morai_command'],env)
    build=env['build_morai_command']; limit=math.radians(35)
    check('converter stop full brake',build(0,0,0,limit)['brake']==1)
    check('converter negative acceleration full brake',build(1,-0.1,0,limit)['brake']==1)
    check('converter cap 30 km/h',build(20,0,0,limit,30)['velocity']==30)
    check('converter steering sign',build(1,0,limit/2,limit)['front_steer']==-0.5)
    for label,args in [('nan',(float('nan'),0,0,limit)),('reverse',(-1,0,0,limit)),('unknown steer limit',(1,0,0,None)),('over-angle',(1,0,limit+0.01,limit))]:
        try: build(*args)
        except ValueError: check('converter rejects '+label,True)
        else: check('converter rejects '+label,False)
    with tempfile.TemporaryDirectory() as d:
        p=Path(d)/'latch'
        env=functions_only(staged['morai_vehicle_interface_v5_city30_deploy.py'],['independent_veto_clear','city30_safety_ok','actuator_tick'],{'time':time,'math':math},'MoraiVehicleInterfaceV5')
        now=time.monotonic()
        ep=lambda name:NS(node_name=name,node_namespace='/')
        def healthy():
            f=NS(integration_latch=p, integration_samples={'stop':(NS(data=False),time.monotonic()),'supervisor':(NS(data='READY | simulated fixture'),time.monotonic())}, output_lock_fd=5, autonomous_authorized=True, sent_drive=False)
            f.endpoints={'/morai/kcity/independent_stop_request':[ep('kcity_independent_stop_guard_v1')],'/morai/kcity/safety_supervisor/status':[ep('kcity_safety_supervisor_v1')],'/ctrl_cmd':[ep('morai_vehicle_interface_v5')]}
            f.get_publishers_info_by_topic=lambda topic:f.endpoints.get(topic,[])
            f.get_name=lambda:'morai_vehicle_interface_v5';f.get_namespace=lambda:'/'
            f.independent_veto_clear=lambda:env['independent_veto_clear'](f)
            f.get_parameter=lambda key:NS(value=False)
            f.brake_calls=[]; f.send_safe_brake=lambda:f.brake_calls.append('BRAKE')
            return f
        check('synthetic veto clear does not constitute full drive approval',healthy().independent_veto_clear())
        for label,mut in [
            ('guard requests stop',lambda f:f.integration_samples.update(stop=(NS(data=True),time.monotonic()))),
            ('supervisor BLOCKED',lambda f:f.integration_samples.update(supervisor=(NS(data='BLOCKED | INDEPENDENT_BRAKE_NOT_VERIFIED'),time.monotonic()))),
            ('missing guard sample',lambda f:f.integration_samples.pop('stop')),
            ('stale guard sample',lambda f:f.integration_samples.update(stop=(NS(data=False),time.monotonic()-1))),
            ('missing supervisor sample',lambda f:f.integration_samples.pop('supervisor')),
            ('stale supervisor sample',lambda f:f.integration_samples.update(supervisor=(NS(data='READY'),time.monotonic()-1))),
            ('duplicate guard publisher',lambda f:f.endpoints['/morai/kcity/independent_stop_request'].append(ep('duplicate'))),
            ('wrong supervisor publisher',lambda f:f.endpoints.update({'/morai/kcity/safety_supervisor/status':[ep('wrong')]})),
            ('duplicate ctrl publisher',lambda f:f.endpoints['/ctrl_cmd'].append(ep('other'))),
            ('missing output lease',lambda f:setattr(f,'output_lock_fd',None)),
            ('persistent latch',lambda f:p.touch()),
        ]:
            f=healthy(); mut(f)
            check('veto rejects '+label,not f.independent_veto_clear())
            env['actuator_tick'](f)
            check('actuator calls brake and revokes approval: '+label,f.brake_calls==['BRAKE'] and not f.autonomous_authorized)
            check('mode safety check rejects '+label,not env['city30_safety_ok'](f))
            p.unlink(missing_ok=True)
    demo=staged['kcity_city/city30_demo_motion_api.py']
    env=functions_only(demo,['on_diagnostics'],{'time':time,'diagnostic_faults':{},'diagnostic_events':[]})
    def diag(level): return NS(status=[NS(name='test',level=level,message='WARN' if level else 'OK',values=[])])
    env['on_diagnostics'](diag(1));env['on_diagnostics'](diag(0))
    check('transient warning preserved after recovery',len(env['diagnostic_events'])==2 and not env['diagnostic_faults'])
    check('correct CropBox remaps', '"input:="+RAW' in staged['restore_obstacle_components.py'] and '"output:="+CROP' in staged['restore_obstacle_components.py'])
    for name,s in staged.items(): compile(s,name,'exec'); check('syntax '+name,True)
    return passed


def capture_missing(home, output):
    tools=home/'morai_ws/tools'
    missing_patterns=['morai_safety_guard.py','kcity_actuator_core_v1.py','kcity_session_policy_v2.py','*output_lease*.py','*watchdog*.py','*signal_bridge*city30*ready*.py','morai_lidar_frame_bridge.py','morai_pointcloud_autoware_adapter.py','*localization_bridge*v2*.py','*velocity*bridge*v2*.py']
    files=set()
    for pat in missing_patterns:
        files.update(tools.glob(pat))
        files.update((tools/'kcity_city').rglob(pat))
    # Capture imports of local modules, recursively, without importing them.
    frontier=list(files)+[tools/'morai_guard_relay.py']
    seen=set()
    while frontier:
        p=frontier.pop()
        if p in seen or not p.is_file(): continue
        seen.add(p)
        try: tree=ast.parse(p.read_text())
        except (OSError,SyntaxError): continue
        for x in ast.walk(tree):
            modules=[x.module] if isinstance(x,ast.ImportFrom) and x.module else [a.name for a in x.names] if isinstance(x,ast.Import) else []
            for mod in modules:
                leaf=mod.split('.')[0]+'.py'
                for q in [p.parent/leaf,tools/leaf,tools/'kcity_city'/leaf]:
                    if q.is_file() and q not in seen:
                        files.add(q);frontier.append(q)
    prefixes=[home/'autoware/install']
    for name in ['autoware_launch','tier4_perception_launch','tier4_sensing_launch','autoware_traffic_light_arbiter','autoware_traffic_light_recognition']:
        roots=[prefixes[0]/name/'share'/name, prefixes[0]/'share'/name]
        for root in roots:
            if not root.is_dir(): continue
            for p in (root/'launch').rglob('*'):
                if p.is_file() and p.suffix in {'.xml','.py','.yaml'} and any(k in p.name for k in ['perception','sensing','traffic_light','pointcloud','velodyne']): files.add(p)
    # Include source of arbiter when available; its fallback behavior matters.
    universe=home/'autoware/src/universe/autoware_universe/perception'
    for name in ['autoware_traffic_light_arbiter','autoware_traffic_light_recognition']:
        root=universe/name
        if root.is_dir():
            files.update(p for p in root.rglob('*') if p.is_file() and p.suffix in {'.cpp','.hpp','.yaml','.xml'} and 'arbiter' in p.name)
    logs=home/'morai_ws/logs/reboot_restore'
    files.update(logs.glob('*_recovery_params.json'))
    # No credential files, environment dump, live ROS calls or process control.
    with output.open('w') as f:
        for p in sorted(files):
            try:
                if not p.is_file() or p.stat().st_size>350000: continue
                f.write('\n'+'='*80+'\nFILE: '+str(p)+'\n'+'='*80+'\n'+p.read_text(errors='replace')+'\n')
            except OSError: continue
        f.write('\n===== EXPECTED MISSING MODULES =====\n')
        for pat in missing_patterns:
            if not any(p.match(pat) for p in files): f.write(pat+'\n')
    return len(files)


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--home',type=Path,default=Path.home());ap.add_argument('--output',type=Path);ap.add_argument('--no-capture',action='store_true');args=ap.parse_args()
    root=args.home/'morai_ws/tools';out=args.output or args.home/'city30_integration_stage'
    original={}
    for p,h in HASHES.items():
        s=(root/p).read_text()
        if sha(s)!=h: raise RuntimeError('Source differs from uploaded snapshot; no staging: '+p)
        original[p]=s
    staged={'morai_vehicle_interface_v5_city30_deploy.py':patch_interface(original['morai_vehicle_interface_v5_city30_deploy.py']), 'kcity_city/city30_demo_motion_api.py':patch_demo(original['kcity_city/city30_demo_motion_api.py']), 'restore_obstacle_components.py':patch_recovery(original['restore_obstacle_components.py'])}
    passed=run_tests(original,staged)
    out.mkdir(parents=True,exist_ok=True)
    for p,s in staged.items():
        target=out/'NOT_FOR_LIVE_USE'/p;target.parent.mkdir(parents=True,exist_ok=True);target.write_text(s)
    report={'source_hashes':HASHES,'staged_hashes':{p:sha(s) for p,s in staged.items()},'offline_tests_passed':passed,'live_deployment':False,'independent_braking_verified':False,'drive_authorized':False,'limitations':['Mock/AST tests only; no ROS or MORAI runtime validation','Current independent guard always requests stop and supervisor always blocks; no live permission granted','35 degrees is existing software limit, not physical proof','Camera and sensing optimizations require launch dependencies and signal validation','No persistent DDS application or live recovery attempted']}
    (out/'report.json').write_text(json.dumps(report,indent=2))
    if not args.no_capture:
        print('ADDITIONAL SOURCE CANDIDATES:',capture_missing(args.home,out/'missing_dependencies.txt'))
        print('UPLOAD:',out/'missing_dependencies.txt')
    print('OFFLINE TESTS:',len(passed),'PASS')
    print('STAGE:',out)
    print('LIVE FILES CHANGED: NO | ROS COMMANDS: NO | DRIVE AUTHORIZED: NO')

if __name__=='__main__': main()
