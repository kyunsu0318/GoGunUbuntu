#!/usr/bin/env python3
"""Isolated regression harness. Never connects to live MORAI or publishes /ctrl_cmd.
Synthetic safety conditions only. Not a deployment or drive-release tool.
"""
import argparse
import ast
import hashlib
import json
import math
import os
import re
import time
from pathlib import Path
from types import SimpleNamespace as N

CAP = 3.0
TTL = 0.25
INPUT = '/city30_e2e_lab/validated_input'
OUTPUT = '/city30_e2e_lab/virtual_output'

def require(ok, why):
    if not ok:
        raise RuntimeError(why)

def load(source):
    text = source.read_text()
    report = json.loads(text.split('===== INTEGRATION REPORT =====\n',1)[1].split('===== EXISTING STAGED SOURCES =====',1)[0])
    parts = re.split(r'^===== FILE: (.+?) =====\n', text, flags=re.M)
    files = {}
    for i in range(1,len(parts),2):
        name = Path(parts[i]).name
        body = parts[i+1].split('===== ORIGINAL INTEGRATION SCRIPT =====',1)[0].rstrip('\n')
        require(hashlib.sha256(body.encode()).hexdigest()==report['files'][name], 'hash mismatch: '+name)
        files[name]=body
    require(set(files)==set(report['files']), 'incomplete sources')
    require(report['drive_authorized'] is False, 'unexpected source report')
    return files

def namespace(files, Msg):
    ns={'math':math,'time':time,'CtrlCmd':Msg,'GearReport':N(DRIVE=2),'__name__':'city30_fixture'}
    exec(compile(files['morai_command_converter.py'],'converter','exec'),ns)
    relay=ast.parse(files['city30_actual_message_relay_lab.py'])
    subset=[x for x in relay.body if isinstance(x,(ast.Import,ast.ImportFrom)) or isinstance(x,(ast.FunctionDef,ast.ClassDef)) and x.name in ('classify','Policy')]
    exec(compile(ast.Module(body=subset,type_ignores=[]),'relay_policy','exec'),ns)
    tree=ast.parse(files['city30_v5_final_output_lab.py'])
    cls=next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=='MoraiVehicleInterfaceV5')
    methods=[x for x in cls.body if isinstance(x,ast.FunctionDef) and x.name in ('actuator_tick','send_safe_brake','city30_safety_ok')]
    require(len(methods)==3,'missing V5 methods')
    exec(compile(ast.Module(body=methods,type_ignores=[]),'v5_methods','exec'),ns)
    return ns

class FakeMessage:
    def __init__(self):
        self.header=N(stamp=N(sec=0,nanosec=0))
        self.longl_cmd_type=0
        self.velocity=self.accel=self.acceleration=self.brake=self.front_steer=self.rear_steer=0.

def stamp():
    t=time.time_ns();return N(sec=t//10**9,nanosec=t%10**9)

def fixture(ns, Msg, send, clock=None):
    # Actual V5 methods, synthetic inputs. No original ROS node initialized.
    f=N(hold=False,veto=True,output_enabled=True,autonomous_authorized=True,sent_drive=False,paused=False,gear=2)
    f.output_pub=N(publish=send)
    f.get_clock=lambda: clock if clock else N(now=lambda:N(to_msg=stamp))
    f.get_parameter=lambda _:N(value=f.hold)
    f.independent_veto_clear=lambda:f.veto  # synthetic only, not actual guard readiness
    f.count_publishers=lambda _:1
    f.get_logger=lambda:N(error=lambda msg:None)
    for k in ('actuator_tick','send_safe_brake','city30_safety_ok'):
        setattr(f,k,ns[k].__get__(f))
    def input_command(speed,accel=0.,steer=.1):
        now=time.monotonic()
        f.cmd=N(longitudinal=N(velocity=speed/3.6,acceleration=accel),lateral=N(steering_tire_angle=steer))
        f.ego=N(velocity=N(x=0.,y=0.,z=0.))
        f.cmd_time=f.ego_time=f.gear_time=f.pause_time=f.operation_time=now
        f.operation_mode=N(mode=2,is_autoware_control_enabled=True,is_in_transition=False)
        f.city30_safety_samples={'gate':(f.operation_mode,now),'mrm':(N(state=0,behavior=0,NORMAL=0,NONE=0),now),'emergency':(N(emergency=False),now),'holding':(N(is_holding=False),now)}
    return f,input_command

def full_brake(Msg,clock=None):
    m=Msg();m.longl_cmd_type=1;m.brake=1.
    if clock is not None: m.header.stamp=clock.now().to_msg()
    return m

class Relay:
    def __init__(self,ns,Msg,send,clock=None):
        self.ns,self.Msg,self.send,self.clock=ns,Msg,send,clock
        self.policy=ns['Policy']();self.cmd=None;self.received=None
        self.ready=self.endpoints=self.release=self.motion=True  # synthetic lab conditions ONLY
        self.last_decision=None
    def receive(self,m):
        self.cmd=m;self.received=time.monotonic()
    def fresh(self):
        if self.received is None or self.cmd is None or not 0<=time.monotonic()-self.received<TTL:return False
        if self.clock is None:return True
        s=self.cmd.header.stamp
        age=self.clock.now().nanoseconds/1e9-(s.sec+s.nanosec/1e9)
        return 0<=age<TTL
    def arm_fixture(self):
        return self.policy.arm(stationary=True,independent_ready=self.ready,fresh_brake=self.fresh() and self.ns['classify'](self.cmd)== 'NORMAL_BRAKE',endpoints_ok=self.endpoints,reviewed_release=self.release)
    def tick(self):
        self.last_decision=self.policy.decide(kind=self.ns['classify'](self.cmd,CAP),fresh=self.fresh(),independent_ready=self.ready,endpoints_ok=self.endpoints,reviewed_release=self.release,motion_allowed=self.motion)
        m=self.cmd if self.last_decision=='PASS_DRIVE' else full_brake(self.Msg,self.clock)
        self.send(m);return m

def offline(files):
    ns=namespace(files,FakeMessage);out=[]
    r=Relay(ns,FakeMessage,out.append);f,feed=fixture(ns,FakeMessage,r.receive)
    kind=ns['classify'];passed=[]
    def check(label,ok):
        require(ok,label);passed.append(label);print('PASS:',label,flush=True)
    feed(2.);f.actuator_tick();check('startup output is brake without explicit lab arm',kind(r.tick())=='NORMAL_BRAKE')
    f.hold=True;f.actuator_tick();check('actual V5 hold produces full brake',kind(r.cmd)=='NORMAL_BRAKE')
    f.hold=False;f.autonomous_authorized=True;check('explicit synthetic arm after brake',r.arm_fixture())
    feed(2.);f.actuator_tick();m=r.tick();check('actual V5 -> converter -> relay drive',kind(m)=='DRIVE' and abs(m.velocity-2)<1e-6 and m.front_steer<0)
    feed(0.);f.actuator_tick();check('actual V5 normal stop preserves relay arm',kind(r.tick())=='NORMAL_BRAKE' and r.policy.state=='ARMED')
    feed(2.);f.actuator_tick();check('normal stop can resume in lab',kind(r.tick())=='DRIVE')
    # Actual source is silent: age the recorded input, never the live clock.
    r.received-=TTL+.01;check('producer silence -> brake + fault',kind(r.tick())=='NORMAL_BRAKE' and r.policy.state=='FAULT')
    feed(2.);f.actuator_tick();check('fresh command after fault cannot restart',kind(r.tick())=='NORMAL_BRAKE' and not r.arm_fixture())
    # New isolated fixture for cap and veto checks.
    r=Relay(ns,FakeMessage,out.append);f,feed=fixture(ns,FakeMessage,r.receive);f.send_safe_brake();require(r.arm_fixture(),'arm fixture')
    feed(4.);f.actuator_tick();check('V5 4 km/h rejected by 3 km/h relay cap',r.cmd.velocity>CAP and kind(r.tick())=='NORMAL_BRAKE' and r.policy.state=='FAULT')
    r=Relay(ns,FakeMessage,out.append);f,feed=fixture(ns,FakeMessage,r.receive);f.send_safe_brake();require(r.arm_fixture(),'arm fixture')
    feed(2.);f.veto=False;f.actuator_tick();check('actual V5 veto blocks output and revokes authorization',kind(r.cmd)=='NORMAL_BRAKE' and not f.autonomous_authorized)
    r.ready=False;check('relay independent veto -> fault',kind(r.tick())=='NORMAL_BRAKE' and r.policy.state=='FAULT')
    r=Relay(ns,FakeMessage,out.append);f,feed=fixture(ns,FakeMessage,r.receive);f.send_safe_brake();require(r.arm_fixture(),'arm fixture')
    feed(2.);f.actuator_tick();f.cmd_time-=.6;f.actuator_tick();check('actual V5 stale control -> brake and revoke',kind(r.cmd)=='NORMAL_BRAKE' and not f.autonomous_authorized)
    print('OFFLINE_E2E:',len(passed),'PASS',flush=True)

def ros_lab(files):
    require(os.getenv('ROS_DOMAIN_ID')=='91' and os.getenv('ROS_LOCALHOST_ONLY')=='1','requires isolated domain 91 / localhost only')
    import rclpy
    from rclpy.node import Node
    from morai_ros2_msgs.msg import CtrlCmd
    ns=namespace(files,CtrlCmd);rclpy.init(args=[])
    nodes=[]
    try:
        for name in ('city30_e2e_fixture','city30_e2e_relay','city30_e2e_sink'):nodes.append(Node(name))
        producer,relay,sink=nodes
        inp=producer.create_publisher(CtrlCmd,INPUT,1);out=relay.create_publisher(CtrlCmd,OUTPUT,1)
        r=Relay(ns,CtrlCmd,out.publish,relay.get_clock());f,feed=fixture(ns,CtrlCmd,inp.publish,producer.get_clock())
        seen=[]
        relay.create_subscription(CtrlCmd,INPUT,r.receive,1)
        sink.create_subscription(CtrlCmd,OUTPUT,lambda m:seen.append((time.monotonic(),ns['classify'](m))),1)
        def pump():
            for node in nodes:rclpy.spin_once(node,timeout_sec=0.)
            r.tick()
            for node in nodes:rclpy.spin_once(node,timeout_sec=0.)
            time.sleep(.01)
        def unique():
            return all((producer.count_publishers(INPUT)==1,producer.count_subscribers(INPUT)==1,relay.count_publishers(OUTPUT)==1,relay.count_subscribers(OUTPUT)==1))
        end=time.monotonic()+5
        while time.monotonic()<end and not unique():pump()
        require(unique(),'isolated endpoints not matched')
        def wait_output(label,expected,speed):
            begin=len(seen);end=time.monotonic()+2
            while time.monotonic()<end:
                feed(speed);f.actuator_tick();pump()
                if r.fresh() and ns['classify'](r.cmd)==('DRIVE' if speed>0 else 'NORMAL_BRAKE') and r.last_decision==('PASS_DRIVE' if expected=='DRIVE' else 'BRAKE') and any(k==expected for _,k in seen[begin:]):
                    print('PASS:',label,flush=True);return
            raise RuntimeError(label+' not observed')
        f.hold=True;wait_output('startup brake over ROS','NORMAL_BRAKE',0.)
        require(r.arm_fixture(),'synthetic arm failed');f.hold=False;f.autonomous_authorized=True
        wait_output('actual V5 drive over ROS','DRIVE',2.)
        wait_output('normal stop over ROS','NORMAL_BRAKE',0.)
        require(r.policy.state=='ARMED','normal stop faulted')
        wait_output('drive after normal stop over ROS','DRIVE',2.)
        # Stop publishing without stopping relay or sink. This is input silence, not relay process death.
        last=r.received;begin=len(seen);deadline=time.monotonic()+2;brake_at=None
        while time.monotonic()<deadline:
            pump()
            matches=[t for t,k in seen[begin:] if k=='NORMAL_BRAKE']
            if matches and r.policy.state=='FAULT':brake_at=matches[0];break
        require(brake_at is not None,'silence braking not observed')
        # A pending last message may have arrived after the test began; use its actual receive time.
        last=max(last,r.received)
        latency=brake_at-last
        require(0<=latency<=.5,'brake latency exceeded 500 ms')
        print('PASS: input silence -> fault brake over ROS',flush=True)
        print('BRAKE_LATENCY_MS:',round(latency*1000,1),flush=True)
        wait_output('restored input remains brake','NORMAL_BRAKE',2.)
        for _ in range(12):feed(2.);f.actuator_tick();pump()
        require(r.policy.state=='FAULT' and r.last_decision=='BRAKE' and not r.arm_fixture(),'unexpected rearm')
        print('ROS_E2E: PASS',flush=True)
    finally:
        for n in reversed(nodes):n.destroy_node()
        rclpy.try_shutdown()

def main():
    p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--ros-lab',action='store_true');a=p.parse_args()
    start=time.monotonic();files=load(a.source);print('SOURCE_HASHES: 3/3 MATCH',flush=True)
    offline(files)
    if a.ros_lab:ros_lab(files)
    print('ELAPSED_SEC:',round(time.monotonic()-start,3),flush=True)
    print('LIVE FILES CHANGED: NO | LIVE DRIVE AUTHORIZED: NO | PHYSICAL BRAKE VERIFIED: NO',flush=True)
if __name__=='__main__':main()
