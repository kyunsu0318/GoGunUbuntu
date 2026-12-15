#!/usr/bin/env python3
"""Offline staging of real V5 final-output adapter and isolated relay candidate.
No ROS imports, processes, live configuration changes or driving authorization.
Generated executables are restricted to localhost ROS domain 91, never /ctrl_cmd.
"""
import ast, hashlib, json, math, sys, time
from pathlib import Path

HOME=Path.home()
TOOLS=HOME/'morai_ws/tools'
STAGE=HOME/'city30_integration_stage'
SOURCE='morai_vehicle_interface_v5_city30_deploy.py'
PRIVATE='/city30_integrated_lab/validated_final_cmd'
OUTPUT='/city30_integrated_lab/actuator_output'
RELAY='city30_integrated_lab_relay'
PRODUCER='morai_vehicle_interface_v5'


def require(ok, why):
    if not ok: raise RuntimeError(why)


def digest(s):
    return hashlib.sha256(s.rstrip('\n').encode()).hexdigest()


def one(s, old, new):
    require(s.count(old)==1, 'Unexpected V5 source: '+old[:100])
    return s.replace(old,new,1)


def producer_candidate(s):
    # Keep actual actuator_tick, send_safe_brake, mode service and all vetoes.
    # Move ONLY the final output; raw preview remains a separate topic.
    start=s.index('        if self.output_enabled:\n')
    end=s.index('        operation_qos = QoSProfile(',start)
    s=s[:start]+f'''        self.output_pub = self.create_publisher(CtrlCmd, {PRIVATE!r}, 1)\n\n'''+s[end:]
    s=one(s,'''        pubs = self.get_publishers_info_by_topic("/ctrl_cmd")
        return (len(pubs)==1 and pubs[0].node_name==self.get_name()
                and pubs[0].node_namespace==self.get_namespace()
                and self.output_lock_fd is not None)''',f'''        pubs = self.get_publishers_info_by_topic({PRIVATE!r})
        relay = self.get_publishers_info_by_topic({OUTPUT!r})
        return (len(pubs)==1 and pubs[0].node_name==self.get_name()
                and pubs[0].node_namespace==self.get_namespace()
                and len(relay)==1 and relay[0].node_name=={RELAY!r}
                and relay[0].node_namespace=="/")''')
    # No live latch writes or synthetic release. Preserve existing latch read.
    s=one(s,'def main():\n    rclpy.init()', '''def main():
    import os
    if os.environ.get('ROS_DOMAIN_ID') != '91' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('ISOLATED LAB ONLY')
    rclpy.init()''')
    # Reject arbitrary CLI remaps and force startup hold in this candidate.
    s=one(s,"    rclpy.init()\n    node = MoraiVehicleInterfaceV5()", "    rclpy.init(args=[])\n    node = MoraiVehicleInterfaceV5()")
    s=one(s,'        self.declare_parameter("maintenance_hold", True)', '''        self.declare_parameter("maintenance_hold", True)
        from rcl_interfaces.msg import SetParametersResult
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(
            successful=all(p.name!='maintenance_hold' or p.value is True for p in params),
            reason='Isolated adapter: hold locked'))''')
    compile(s,'producer_candidate.py','exec')
    return s

POLICY = '''import math
from dataclasses import dataclass


def classify(m, cap=3.0):
    """Return NORMAL_BRAKE, DRIVE or INVALID, using actual MORAI contract."""
    try:
        v,a,aa,b,f,r=map(float,(m.velocity,m.accel,m.acceleration,m.brake,m.front_steer,m.rear_steer))
        if not all(map(math.isfinite,(v,a,aa,b,f,r))): return 'INVALID'
        if m.longl_cmd_type==1 and (v,a,aa,b,f,r)==(0.,0.,0.,1.,0.,0.): return 'NORMAL_BRAKE'
        if m.longl_cmd_type==2 and 0<v<=cap and (a,aa,b,r)==(0.,0.,0.,0.) and abs(f)<=1.: return 'DRIVE'
    except (TypeError,ValueError,AttributeError,OverflowError): pass
    return 'INVALID'

@dataclass
class Policy:
    state: str='DISARMED'
    def arm(self, *, stationary, independent_ready, fresh_brake, endpoints_ok, reviewed_release):
        if self.state!='DISARMED': return False
        if all((stationary,independent_ready,fresh_brake,endpoints_ok,reviewed_release)):
            self.state='ARMED';return True
        return False
    def decide(self, *, kind, fresh, independent_ready, endpoints_ok, reviewed_release, motion_allowed):
        if self.state!='ARMED': return 'BRAKE'
        if not all((fresh,independent_ready,endpoints_ok,reviewed_release)) or kind=='INVALID':
            self.state='FAULT';return 'BRAKE'
        if kind=='NORMAL_BRAKE': return 'BRAKE'
        if kind!='DRIVE' or not motion_allowed:
            self.state='FAULT';return 'BRAKE'
        return 'PASS_DRIVE'
'''

RELAY_SOURCE = POLICY + '''
# This first actual-message adapter has NO arming service or live release path.
# The legacy guard/supervisor remain veto inputs, never a source of approval.
import os,time
from pathlib import Path

INPUT='/city30_integrated_lab/validated_final_cmd'
OUTPUT='/city30_integrated_lab/actuator_output'
STOP='/morai/kcity/independent_stop_request'
SUP='/morai/kcity/safety_supervisor/status'

def main():
    if os.getenv('ROS_DOMAIN_ID')!='91' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('ISOLATED LAB ONLY')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from morai_ros2_msgs.msg import CtrlCmd
    from std_msgs.msg import Bool,String
    rclpy.init(args=[])
    n=Node('city30_integrated_lab_relay');p=Policy();samples={}
    pub=n.create_publisher(CtrlCmd,OUTPUT,1)
    def receive(k,m):samples[k]=(m,time.monotonic())
    def one(topic,name):
        eps=n.get_publishers_info_by_topic(topic)
        return len(eps)==1 and eps[0].node_name==name and eps[0].node_namespace=='/'
    def sample(k,age):
        m,t=samples.get(k,(None,-1))
        return m if 0<=time.monotonic()-t<age else None
    n.create_subscription(CtrlCmd,INPUT,lambda m:receive('cmd',m),1)
    n.create_subscription(Bool,STOP,lambda m:receive('stop',m),QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    n.create_subscription(String,SUP,lambda m:receive('supervisor',m),1)
    def tick():
        cmd=sample('cmd',.25);stop=sample('stop',.6);sup=sample('supervisor',.6)
        fresh=False
        if cmd is not None:
            stamp=cmd.header.stamp.sec+cmd.header.stamp.nanosec/1e9
            fresh=0<=n.get_clock().now().nanoseconds/1e9-stamp<.25
        ready=(stop is not None and stop.data is False and sup is not None and sup.data.split('|',1)[0].strip()=='READY' and not (Path.home()/'morai_ws/state/kcity_independent_stop_latch_v1.json').exists())
        unique=all((one(INPUT,'morai_vehicle_interface_v5'),one(OUTPUT,n.get_name()),one(STOP,'kcity_independent_stop_guard_v1'),one(SUP,'kcity_safety_supervisor_v1')))
        result=p.decide(kind=classify(cmd),fresh=fresh,independent_ready=ready,endpoints_ok=unique,reviewed_release=False,motion_allowed=False)
        # No route permits positive actuator output in this adapter build.
        assert result=='BRAKE'
        msg=CtrlCmd();msg.header.stamp=n.get_clock().now().to_msg();msg.longl_cmd_type=1;msg.brake=1.
        msg.velocity=msg.acceleration=msg.accel=msg.front_steer=msg.rear_steer=0.
        pub.publish(msg)
    n.create_timer(.025,tick)
    try:rclpy.spin(n)
    finally:n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
'''


def tests(original, candidate):
    from types import SimpleNamespace as N
    from dataclasses import replace
    ns={};exec(POLICY,ns);Policy=ns['Policy'];classify=ns['classify']
    checks=[]
    def check(label, ok):
        require(ok,label);checks.append(label);print('PASS:',label)
    def tree(s):return ast.parse(s)
    def fn(s,name):return next(n for n in ast.walk(tree(s)) if isinstance(n,ast.FunctionDef) and n.name==name)
    for name in ('actuator_tick','send_safe_brake','on_cmd','on_mode_request','city30_safety_ok'):
        check('actual V5 function retained: '+name,ast.dump(fn(original,name))==ast.dump(fn(candidate,name)))
    check('final output isolated from raw preview', PRIVATE in candidate and '/morai/v5/candidate_ctrl_cmd' in candidate and "self.create_publisher(CtrlCmd, '/ctrl_cmd'" not in candidate)
    check('no output lock held by producer', 'fcntl.flock(' not in ast.unparse(fn(candidate,'__init__')))
    check('both programs require isolated domain', "'91'" in ast.unparse(fn(candidate,'main')) and "'91'" in ast.unparse(fn(RELAY_SOURCE,'main')))
    check('relay cannot issue positive output', 'reviewed_release=False,motion_allowed=False' in RELAY_SOURCE and 'pub.publish(cmd)' not in RELAY_SOURCE)
    brake=N(longl_cmd_type=1,velocity=0.,accel=0.,acceleration=0.,brake=1.,front_steer=0.,rear_steer=0.)
    drive=N(**vars(brake));drive.longl_cmd_type=2;drive.velocity=1.;drive.brake=0.
    check('normal V5 full brake accepted',classify(brake)=='NORMAL_BRAKE')
    check('normal V5 velocity command accepted in policy',classify(drive)=='DRIVE')
    for key,value in [('velocity',3.01),('velocity',-1),('brake',1),('front_steer',float('nan')),('acceleration',1),('rear_steer',.1)]:
        m=N(**vars(drive));setattr(m,key,value);check('invalid command rejected: '+key+'='+str(value),classify(m)=='INVALID')
    arm=dict(stationary=True,independent_ready=True,fresh_brake=True,endpoints_ok=True,reviewed_release=True)
    go=dict(kind='DRIVE',fresh=True,independent_ready=True,endpoints_ok=True,reviewed_release=True,motion_allowed=True)
    p=Policy();check('startup cannot drive without explicit arm',p.decide(**go)=='BRAKE')
    for key in arm:
        check('arm rejects '+key,not Policy().arm(**dict(arm,**{key:False})))
    check('synthetic explicit arm',p.arm(**arm))
    check('normal traffic brake does not latch',p.decide(**dict(go,kind='NORMAL_BRAKE'))=='BRAKE' and p.state=='ARMED')
    check('synthetic driving after normal stop',p.decide(**go)=='PASS_DRIVE')
    for key in ('fresh','independent_ready','endpoints_ok','reviewed_release','motion_allowed'):
        p=Policy();p.arm(**arm);check('fault and no automatic rearm: '+key,p.decide(**dict(go,**{key:False}))=='BRAKE' and p.state=='FAULT' and not p.arm(**arm) and p.decide(**go)=='BRAKE')
    compile(RELAY_SOURCE,'relay_candidate.py','exec')
    print('OFFLINE INTEGRATION CHECKS:',len(checks),'PASS')
    return checks


def stage():
    report=json.loads((STAGE/'report.json').read_text());source=STAGE/'NOT_FOR_LIVE_USE'/SOURCE
    original=source.read_text();require(digest(original)==report['staged_hashes'][SOURCE],'stage1 candidate hash mismatch')
    for name in (SOURCE,'kcity_independent_stop_guard_v1.py','kcity_safety_supervisor_v1.py','morai_command_converter.py'):
        require(digest((TOOLS/name).read_text())==report['source_hashes'][name],'original source changed: '+name)
    candidate=producer_candidate(original);checks=tests(original,candidate)
    folder=STAGE/'single_writer_integration'/'NOT_FOR_LIVE_USE';folder.mkdir(parents=True,exist_ok=True)
    files={'city30_v5_final_output_lab.py':candidate,'city30_actual_message_relay_lab.py':RELAY_SOURCE,'morai_command_converter.py':(TOOLS/'morai_command_converter.py').read_text()}
    for name,s in files.items():
        p=folder/name
        if p.exists():require(p.read_text()==s,'staged file differs: '+name)
        else:p.write_text(s)
    latch=HOME/'morai_ws/state/kcity_independent_stop_latch_v1.json'
    info={'present':latch.exists()}
    if latch.exists():
        try:
            data=json.loads(latch.read_text());info.update({k:data.get(k) for k in ('blocked','reason','time_utc')})
        except (ValueError,OSError):info['read_error']=True
    print('PERSISTENT STOP LATCH:',json.dumps(info,ensure_ascii=False))
    (folder/'report.json').write_text(json.dumps({'checks':checks,'latch':info,'files':{k:digest(v) for k,v in files.items()},'live_changed':False,'drive_authorized':False,'physical_brake_verified':False},indent=2))
    print('STAGED:',folder)
    print('LIVE FILES CHANGED: NO | ROS COMMANDS: NO | DRIVE AUTHORIZED: NO')

if __name__=='__main__':stage()
