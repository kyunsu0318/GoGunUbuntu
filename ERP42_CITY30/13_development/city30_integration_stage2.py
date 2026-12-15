#!/usr/bin/env python3
"""MORAI CITY30 stage 2: offline candidate preparation and isolated ROS brake-contract test.
Never deploys, launches the simulator, changes a live parameter or clears a live latch.
"""
import argparse
import ast
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from dataclasses import replace


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def digest(text):
    return hashlib.sha256(text.rstrip('\n').encode()).hexdigest()


def load_module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    require(spec is not None and spec.loader is not None, str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def one(items, label):
    items = list(items)
    require(len(items) == 1, f'{label}: expected one, got {len(items)}')
    return items[0]


def prepare(home):
    tools = home/'morai_ws/tools'
    stage = home/'city30_integration_stage'
    report = json.loads((stage/'report.json').read_text())
    require(report.get('live_deployment') is False and report.get('drive_authorized') is False,
            'Stage 1 report is not a non-live candidate')
    for rel, h in report['source_hashes'].items():
        require(digest((tools/rel).read_text()) == h, 'Original differs: '+rel)
    for rel, h in report['staged_hashes'].items():
        require(digest((stage/'NOT_FOR_LIVE_USE'/rel).read_text()) == h, 'Stage 1 candidate differs: '+rel)
    require(len(report['offline_tests_passed']) == 47, 'Stage 1 incomplete')
    out = stage/'stage2'/'NOT_FOR_LIVE_USE'
    out.mkdir(parents=True, exist_ok=True)
    results = []
    def check(name, value):
        require(value, name)
        results.append(name)
        print('PASS:', name, flush=True)
    # Reproduce the actual state-policy defect; no production policy is changed.
    policy = load_module(tools/'kcity_session_policy_v2.py', 'city30_stage2_policy')
    x = policy.Inputs(simulated_environment_verified=True, operator_ack=True,
        stationary=True, gear_drive=True, gate_paused=False, operation_stopped=False,
        gate_fresh=True, operation_fresh=True, stop_requested=False, stop_fresh=True,
        stop_latched=False, watchdog_alive_fresh=True, guard_alive_fresh=True,
        candidate_fresh_valid=True, exclusive_writer_verified=True,
        brake_fallback_verified=True, ctrl_publishers=1, session_id_verified=True)
    check('legacy policy allows theoretical stationary handoff', policy.handoff_ok(x))
    check('legacy policy active TICK incorrectly requires stationary',
          policy.step(policy.Phase.SIM_ACTIVE, 'TICK', replace(x,stationary=False)).phase is policy.Phase.FAULT_LATCHED)
    relay = (tools/'morai_guard_relay.py').read_text()
    guard = (tools/'kcity_independent_stop_guard_v1.py').read_text()
    sup = (tools/'kcity_safety_supervisor_v1.py').read_text()
    core = (tools/'kcity_actuator_core_v1.py').read_text()
    check('legacy relay verification still hardcoded false', all(k in relay for k in ['operator_ack=False','exclusive_writer_verified=False','brake_fallback_verified=False','self.output_enabled = False']))
    check('legacy guard always requests stop', 'request.data = True' in guard and 'LIVE_OUTPUT_NOT_AUTHORIZED' in guard)
    check('supervisor cannot report READY in current implementation', "blockers.append('INDEPENDENT_BRAKE_NOT_VERIFIED')" in sup)
    check('legacy actuator is not a 30 km/h actuator', '0 < cmd.velocity <= 1.0' in core)
    check('independent moving brake test is restricted to 3 km/h', '0.1 <= speed <= 3.0' in guard)
    # Pure-policy candidate fixes arming-vs-driving state semantics, but adds
    # explicit runtime evidence. It is never imported by the live system.
    policy_text = (tools/'kcity_session_policy_v2.py').read_text()
    def patch_once(text, old, new):
        require(text.count(old)==1, 'policy anchor mismatch: '+old[:60])
        return text.replace(old,new,1)
    policy_text=patch_once(policy_text,'from enum import Enum','from enum import Enum\nimport math')
    policy_text=patch_once(policy_text,'    session_id_verified: bool = False',"    session_id_verified: bool = False\n    autonomous_control_enabled: bool = False\n    autonomous_available: bool = False\n    mrm_normal: bool = False\n    emergency_clear: bool = False\n    speed_kmh: float = float('inf')")
    begin=policy_text.index('def handoff_ok(')
    end=policy_text.index('def step(',begin)
    policy_text=policy_text[:begin]+'def active_ok(x: Inputs) -> bool:\n    return all((\n        x.simulated_environment_verified, x.operator_ack,\n        x.gear_drive, not x.gate_paused, not x.operation_stopped,\n        x.gate_fresh, x.operation_fresh,\n        not x.stop_requested, not x.stop_latched, x.stop_fresh,\n        x.watchdog_alive_fresh, x.guard_alive_fresh,\n        x.candidate_fresh_valid,\n        x.exclusive_writer_verified, x.brake_fallback_verified,\n        x.ctrl_publishers == 1, x.session_id_verified,\n        x.autonomous_control_enabled, x.autonomous_available,\n        x.mrm_normal, x.emergency_clear,\n        math.isfinite(x.speed_kmh) and 0 <= x.speed_kmh <= 30.5,\n    ))\n\n\ndef handoff_ok(x: Inputs) -> bool:\n    return x.stationary and active_ok(x)\n\n\n'+policy_text[end:]
    policy_text=patch_once(policy_text,"event == 'TICK' and handoff_ok(x)","event == 'TICK' and active_ok(x)")
    candidate=out/'session_policy_candidate.py'
    compile(policy_text,str(candidate),'exec');candidate.write_text(policy_text)
    newpolicy=load_module(candidate,'city30_stage2_policy_candidate')
    data=dict(vars(x));data.update(autonomous_control_enabled=True,autonomous_available=True,mrm_normal=True,emergency_clear=True,speed_kmh=0.0)
    nx=newpolicy.Inputs(**data)
    check('policy candidate requires stationary handoff',newpolicy.handoff_ok(nx) and not newpolicy.handoff_ok(replace(nx,stationary=False)))
    moving=replace(nx,stationary=False,speed_kmh=10.0)
    check('policy candidate synthetic moving TICK stays active',newpolicy.step(newpolicy.Phase.SIM_ACTIVE,'TICK',moving).phase is newpolicy.Phase.SIM_ACTIVE)
    for key,value in {'stop_requested':True,'stop_latched':True,'watchdog_alive_fresh':False,'guard_alive_fresh':False,'brake_fallback_verified':False,'exclusive_writer_verified':False,'autonomous_available':False,'autonomous_control_enabled':False,'mrm_normal':False,'emergency_clear':False,'speed_kmh':31.0}.items():
        check('policy candidate latches synthetic fault: '+key,newpolicy.step(newpolicy.Phase.SIM_ACTIVE,'TICK',replace(moving,**{key:value})).phase is newpolicy.Phase.FAULT_LATCHED)
    # Candidate-only performance profile. Preserve all object and obstacle modules;
    # retain the real traffic-light arbiter and crosswalk estimator. This profile
    # MUST NOT be deployed until live external signals and stale behavior are verified.
    install = home/'autoware/install'
    c = install/'autoware_launch/share/autoware_launch/launch/components/tier4_perception_component.launch.xml'
    p = install/'tier4_perception_launch/share/tier4_perception_launch/launch/perception.launch.xml'
    t = install/'tier4_perception_launch/share/tier4_perception_launch/launch/traffic_light_recognition/traffic_light.launch.xml'
    ct,pt,tt = (ET.parse(q) for q in (c,p,t))
    cr,pr,tr = (a.getroot() for a in (ct,pt,tt))
    cp = one((e for e in cr.iter('include') if e.get('file','').endswith('/launch/perception.launch.xml')), 'perception include')
    fusion = one((e for e in cp.findall('arg') if e.get('name')=='traffic_light_recognition/fusion_only'), 'fusion flag')
    require(fusion.get('value')=='false','unexpected fusion flag')
    fusion.set('value','true')
    cp.set('file',str(out/'perception.external_candidate.launch.xml'))
    ti = one((e for e in pr.iter('include') if e.get('file','').endswith('/traffic_light_recognition/traffic_light.launch.xml')), 'traffic include')
    ti.set('file',str(out/'traffic_light.external_candidate.launch.xml'))
    # Camera detector already has an unless=fusion_only guard. The other camera-only
    # groups need the same guard; leave arbiter, estimator and visualization intact.
    camera = one((g for g in tr.findall('group') if any(e.get('file','').endswith('traffic_light_node_container.launch.py') for e in g.findall('include'))), 'camera detection group')
    require(camera.get('unless')=='$(var fusion_only)','unexpected camera condition')
    for suffix in ('traffic_light_occlusion_predictor.launch.py','traffic_light_multi_camera_fusion.launch.xml'):
        group = one((g for g in tr.findall('group') if any(e.get('file','').endswith(suffix) for e in g.findall('include'))), suffix)
        require(group.get('unless') is None,'unexpected existing condition')
        group.set('unless','$(var fusion_only)')
    for suffix in ('traffic_light_arbiter.launch.xml','crosswalk_traffic_light_estimator.launch.xml','traffic_light_map_visualizer.launch.xml'):
        g = one((g for g in tr.findall('group') if any(e.get('file','').endswith(suffix) for e in g.findall('include'))),suffix)
        require(g.get('if') is None and g.get('unless') is None,'required signal path disabled')
    for suffix in ('ground_segmentation.launch.py','probabilistic_occupancy_grid_map.launch.xml','detection.launch.xml','tracking.launch.xml','prediction.launch.xml'):
        one((e for e in pr.iter('include') if e.get('file','').endswith('/'+suffix)),suffix)
    for tree, filename in [(ct,'tier4_perception_component.external_candidate.launch.xml'),(pt,'perception.external_candidate.launch.xml'),(tt,'traffic_light.external_candidate.launch.xml')]:
        tree.write(out/filename,encoding='utf-8',xml_declaration=True)
        ET.parse(out/filename)
    check('external-only performance candidate retains ground, occupancy, detection, tracking and prediction', True)
    check('candidate retains arbiter, crosswalk estimator and RViz signal visualization', True)
    # No changes to existing traffic semantics or diagnostic graph.
    signal = (tools/'kcity_city/city_loop_signal_bridge_city30_ready.py').read_text()
    check('signal bridge rejects stale source and declares unknown signals', '0 <= age <= 0.5' in signal and 'e.color = E.UNKNOWN' in signal)
    check('route scope review required: non-special groups bypass route mode', 'if int(group_id) != 5111225:\n        return convert(code)' in signal)
    dds = home/'morai_ws/config/cyclonedds_city30.xml'
    ET.parse(dds)
    (out/'99-city30-dds.conf.candidate').write_text('net.core.rmem_max = 16777216\n')
    (out/'city30_dds_env.sh.candidate').write_text('''# Source only in a planned simulator launch shell; not applied automatically.
source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/setup.bash"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [ "$(cat /proc/sys/net/core/rmem_max)" -lt 16777216 ]; then
    echo "DDS receive limit not prepared" >&2
    return 1
fi
export CYCLONEDDS_URI="file://$HOME/morai_ws/config/cyclonedds_city30.xml"
''')
    check('DDS persistence candidates generated, not applied', True)
    summary = {'offline_checks':results,'stage1_test_count':47,'live_deployment':False,'drive_authorized':False,
      'physical_independent_brake_verified':False,'external_only_profile_verified':False,
      'blockers':['production guard always requests stop; supervisor always BLOCKED',
        'legacy relay cannot grant authority; policy has stationary TICK defect',
        'legacy actuator capped at 1 km/h; moving failover test <=3 km/h only',
        'MORAI signal worker/map coverage, signal-loss response and actual brake feedback remain unverified',
        'external-only profile and DDS candidates must not be used live yet']}
    (out.parent/'report.json').write_text(json.dumps(summary,indent=2))
    print('STAGE2 OFFLINE CHECKS:',len(results),'PASS')
    print('CANDIDATES:',out)
    return out.parent


def isolated(home, domain):
    # Actual ROS message/contract test, not a physics or watchdog failover test.
    # Use separate domain + localhost only + temporary HOME + explicit output remap.
    require(os.environ.get('ROS_DOMAIN_ID')==str(domain) and domain!=0, 'not isolated domain')
    require(os.environ.get('ROS_LOCALHOST_ONLY')=='1', 'not localhost only')
    require(Path.home().name.startswith('city30_isolated_'), 'not temporary HOME')
    require(not any(os.environ.get(k) for k in ('KCITY_FAILOVER_STATIONARY_TEST','KCITY_MOVING_FAILOVER_SIM_ONLY')),'failover flag set')
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.parameter import Parameter
    from std_msgs.msg import Bool, String
    from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus
    from autoware_control_msgs.msg import Control
    from autoware_vehicle_msgs.msg import GearReport
    from autoware_vehicle_msgs.srv import ControlModeCommand
    from autoware_adapi_v1_msgs.msg import OperationModeState, MrmState
    from tier4_control_msgs.msg import IsPaused
    from tier4_vehicle_msgs.msg import VehicleEmergencyStamped
    from tier4_system_msgs.msg import EmergencyHoldingState
    test_topic='/city30_stage2_test/brake_only'
    rclpy.init(args=['--ros-args','-r','/ctrl_cmd:='+test_topic])
    ex=SingleThreadedExecutor()
    monitor=Node('city30_stage2_probe'); ex.add_node(monitor)
    nodes=[monitor]
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            ex.spin_once(timeout_sec=0.02)
    def until(fn,seconds,label):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            ex.spin_once(timeout_sec=0.02)
            if fn(): return
        raise RuntimeError(label)
    try:
        spin(1.5)
        require(set(monitor.get_node_names_and_namespaces())=={('city30_stage2_probe','/')},'isolation domain not empty')
        tools=home/'morai_ws/tools';sys.path.insert(0,str(tools))
        base=load_module(tools/'morai_vehicle_interface_v5_city30_deploy.py','city30_test_original')
        staged=load_module(home/'city30_integration_stage/NOT_FOR_LIVE_USE/morai_vehicle_interface_v5_city30_deploy.py','city30_test_staged')
        guard=load_module(tools/'kcity_independent_stop_guard_v1.py','city30_test_guard')
        sup=load_module(tools/'kcity_safety_supervisor_v1.py','city30_test_supervisor')
        for cls in (guard.IndependentStopGuard,sup.SafetySupervisor,staged.MoraiVehicleInterfaceV5):
            nd=cls(); nodes.append(nd);ex.add_node(nd)
        g,s,v=nodes[1:]
        outputs=[]; stops=[]; statuses=[]
        latched=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subs=[monitor.create_subscription(CtrlCmd,test_topic,outputs.append,10),
              monitor.create_subscription(Bool,'/morai/kcity/independent_stop_request',stops.append,latched),
              monitor.create_subscription(String,'/morai/kcity/safety_supervisor/status',statuses.append,10)]
        pubs=[]
        for cls,topic,q,msg in [
            (Control,'/control/command/control_cmd',10,Control()),
            (EgoVehicleStatus,'/ego_vehicle_status',10,EgoVehicleStatus()),
            (GearReport,'/vehicle/status/gear_status',10,GearReport(report=GearReport.DRIVE)),
            (IsPaused,'/control/vehicle_cmd_gate/is_paused',latched,IsPaused(data=True)),
            (OperationModeState,'/system/operation_mode/state',latched,OperationModeState(mode=1)),
            (OperationModeState,'/control/vehicle_cmd_gate/operation_mode',latched,OperationModeState(mode=1)),
            (MrmState,'/system/fail_safe/mrm_state',10,MrmState(state=MrmState.NORMAL,behavior=MrmState.NONE)),
            (VehicleEmergencyStamped,'/control/command/emergency_cmd',latched,VehicleEmergencyStamped(emergency=False)),
            (EmergencyHoldingState,'/system/emergency_holding',10,EmergencyHoldingState(is_holding=False))]:
            if cls is Control:
                msg.longitudinal.velocity=0.5;msg.longitudinal.acceleration=0.1
            pub=monitor.create_publisher(cls,topic,q);pubs.append((pub,msg))
        timer=monitor.create_timer(.05,lambda:[p.publish(m) for p,m in pubs])
        until(lambda:len(outputs)>=5 and stops and statuses and base.MoraiVehicleInterfaceV5.city30_safety_ok(v),8,'isolated baseline inputs not received')
        names=[t for t,types in monitor.get_publisher_names_and_types_by_node(v.get_name(),v.get_namespace())]
        require(test_topic in names and '/ctrl_cmd' not in names,'output remap not verified')
        print('ISOLATED OUTPUT REMAP: PASS',flush=True)
        require(all(x.data for x in stops),'guard unexpectedly released')
        require(all(x.data.startswith('BLOCKED') for x in statuses),'supervisor unexpectedly READY')
        require(not v.independent_veto_clear(),'veto unexpectedly clear')
        print('REAL GUARD/SUPERVISOR MESSAGES BLOCK: PASS',flush=True)
        # Change only the isolated instance. Never modify live maintenance_hold.
        result=v.set_parameters([Parameter('maintenance_hold',Parameter.Type.BOOL,False)])
        require(result[0].successful,'isolated parameter change failed')
        outputs.clear()
        client=monitor.create_client(ControlModeCommand,'/control/control_mode_request')
        until(client.service_is_ready,3,'isolated mode service not ready')
        req=ControlModeCommand.Request();req.mode=ControlModeCommand.Request.AUTONOMOUS
        fut=client.call_async(req)
        until(fut.done,3,'isolated service timeout')
        require(fut.result() is not None and not fut.result().success,'isolated mode unexpectedly approved')
        until(lambda:len(outputs)>=10,3,'no isolated brake output')
        require(all(m.longl_cmd_type==1 and m.brake==1.0 and m.accel==0.0 and m.velocity==0.0 and m.front_steer==0.0 and m.rear_steer==0.0 for m in outputs),'non-brake test output')
        print('ISOLATED AUTONOMOUS REQUEST REJECTED: PASS',flush=True)
        print('ISOLATED FULL-BRAKE MESSAGE CONTRACT: PASS',flush=True)
        print('ISOLATED ROS TEST: PASS | PHYSICAL BRAKE VERIFIED: NO',flush=True)
    finally:
        for nd in reversed(nodes):
            ex.remove_node(nd);nd.destroy_node()
        ex.shutdown();rclpy.try_shutdown()


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--home',type=Path,default=Path.home());ap.add_argument('--offline-only',action='store_true');ap.add_argument('--isolated-child',type=int);args=ap.parse_args()
    home=args.home.resolve()
    if args.isolated_child is not None:
        isolated(home,args.isolated_child);return
    out=prepare(home)
    rc=0
    if not args.offline_only:
        # No live ROS API calls from the parent. Abort if the chosen domain is in use.
        with tempfile.TemporaryDirectory(prefix='city30_isolated_') as tmp:
            env=os.environ.copy();env.update(HOME=tmp,ROS_DOMAIN_ID='91',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
            for k in ('CYCLONEDDS_URI','KCITY_FAILOVER_STATIONARY_TEST','KCITY_MOVING_FAILOVER_SIM_ONLY'):
                env.pop(k,None)
            cmd=[sys.executable,'-u',str(Path(__file__).resolve()),'--home',str(home),'--isolated-child','91']
            log=out/'isolated_ros_test.log'
            try:
                result=subprocess.run(cmd,env=env,capture_output=True,text=True,timeout=35)
                log.write_text(result.stdout+'\n'+result.stderr)
                print(result.stdout,end=''); print(result.stderr[-3000:],end='')
                rc=result.returncode
                print('ISOLATED ROS RETURN CODE:',rc)
            except subprocess.TimeoutExpired as exc:
                log.write_text(str(exc)); rc=124; print('ISOLATED ROS TEST: TIMEOUT')
            print('LOG:',log)
            result_file=out/'report.json'
            payload=json.loads(result_file.read_text());payload['isolated_ros_return_code']=rc;payload['isolated_ros_test_passed']=(rc==0);result_file.write_text(json.dumps(payload,indent=2))
    else:
        print('ISOLATED ROS TEST: NOT RUN')
    print('LIVE FILES CHANGED: NO | LIVE ROS COMMANDS: NO | DRIVE AUTHORIZED: NO')
    print('PHYSICAL BRAKE VERIFIED: NO | CAMERA PROFILE DEPLOYED: NO')

    return rc

if __name__=='__main__':sys.exit(main())
