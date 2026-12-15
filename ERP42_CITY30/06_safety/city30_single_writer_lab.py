#!/usr/bin/env python3
"""Single-writer fault-injection prototype. LAB ONLY, never /ctrl_cmd.
Synthetic permission is not a live safety approval. No existing nodes are changed.
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

DOMAIN='91'
PREFIX='/city30_single_writer_lab'
INPUT=PREFIX+'/validated_command'
PERMIT=PREFIX+'/synthetic_permission'
OUTPUT=PREFIX+'/actuator_output'
LEASE=.25

@dataclass
class Policy:
    active: bool=False
    latched: bool=False
    def decide(self, permitted, candidate_fresh, valid, endpoints_ok):
        healthy=permitted and candidate_fresh and valid and endpoints_ok
        if self.active and not healthy:
            self.latched=True
        self.active=healthy and not self.latched
        return self.active

def valid_values(kind, velocity, accel, acceleration, brake, front, rear):
    if not all(math.isfinite(x) for x in (velocity,accel,acceleration,brake,front,rear)):
        return False
    # Deliberately restricted synthetic command contract, not a live release.
    return (kind==2 and 0 < velocity <= 3 and accel==0 and acceleration==0
            and brake==0 and abs(front)<=1 and rear==0)

def self_test():
    tests=[]
    def check(label,ok):
        if not ok: raise AssertionError(label)
        tests.append(label); print('PASS:',label)
    p=Policy()
    check('default brake',not p.decide(False,False,False,False))
    check('synthetic permit + fresh valid command',p.decide(True,True,True,True))
    for i,label in enumerate(('permission lost','command expired','invalid command','endpoint conflict')):
        p=Policy();p.decide(True,True,True,True)
        args=[True]*4;args[i]=False
        check(label,not p.decide(*args) and p.latched)
        check(label+' cannot auto-rearm',not p.decide(True,True,True,True))
    check('valid synthetic command',valid_values(2,1.,0.,0.,0.,0.,0.))
    for label,args in [('nan',(2,float('nan'),0,0,0,0,0)),('over cap',(2,3.1,0,0,0,0,0)),('reverse',(2,-1,0,0,0,0,0)),('bad steering',(2,1,0,0,0,2,0)),('mixed brake and drive',(2,1,0,0,1,0,0))]:
        check('reject '+label,not valid_values(*args))
    print('OFFLINE POLICY:',len(tests),'PASS')

def check_domain():
    if os.getenv('ROS_DOMAIN_ID')!=DOMAIN or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('isolated domain 91 and localhost-only required')

def ros():
    check_domain()
    import rclpy
    from rclpy.node import Node
    from morai_ros2_msgs.msg import CtrlCmd
    from std_msgs.msg import Bool
    rclpy.init()
    return rclpy,Node,CtrlCmd,Bool

def brake(node,CtrlCmd):
    m=CtrlCmd();m.header.stamp=node.get_clock().now().to_msg();m.longl_cmd_type=1
    m.velocity=0.;m.acceleration=0.;m.accel=0.;m.brake=1.;m.front_steer=0.;m.rear_steer=0.
    return m

def producer():
    r,ncls,C,B=ros();n=ncls('city30_lab_producer');pub=n.create_publisher(C,INPUT,1)
    def tick():
        m=C();m.header.stamp=n.get_clock().now().to_msg();m.longl_cmd_type=2;m.velocity=1.0
        pub.publish(m)
    n.create_timer(.04,tick)
    try:r.spin(n)
    finally:n.destroy_node();r.try_shutdown()

def relay():
    r,ncls,C,B=ros();n=ncls('city30_lab_relay');p=Policy();samples={};pub=n.create_publisher(C,OUTPUT,1)
    def receive(k,m):samples[k]=(m,time.monotonic())
    n.create_subscription(C,INPUT,lambda m:receive('cmd',m),1)
    n.create_subscription(B,PERMIT,lambda m:receive('permit',m),1)
    def unique(topic,name):
        ep=n.get_publishers_info_by_topic(topic)
        return len(ep)==1 and ep[0].node_name==name and ep[0].node_namespace=='/'
    def tick():
        now=time.monotonic();cmd,at=samples.get('cmd',(None,-1));perm,pt=samples.get('permit',(None,-1))
        fresh=False;valid=False
        if cmd is not None:
            stamp=cmd.header.stamp.sec+cmd.header.stamp.nanosec/1e9
            age=n.get_clock().now().nanoseconds/1e9-stamp
            fresh=0<=now-at<LEASE and 0<=age<LEASE
            valid=valid_values(cmd.longl_cmd_type,cmd.velocity,cmd.accel,cmd.acceleration,cmd.brake,cmd.front_steer,cmd.rear_steer)
        permitted=perm is not None and perm.data is True and 0<=now-pt<LEASE
        good=unique(INPUT,'city30_lab_producer') and unique(PERMIT,'city30_lab_observer') and unique(OUTPUT,'city30_lab_relay')
        pub.publish(cmd if p.decide(permitted,fresh,valid,good) else brake(n,C))
    n.create_timer(.025,tick)
    try:r.spin(n)
    finally:n.destroy_node();r.try_shutdown()

def lab():
    check_domain()
    r,ncls,C,B=ros();n=ncls('city30_lab_observer');samples=[];children=[];logs=[];permitted=False
    def receive(m):samples.append((time.monotonic(),int(m.longl_cmd_type),float(m.velocity),float(m.accel),float(m.acceleration),float(m.brake)))
    n.create_subscription(C,OUTPUT,receive,10)
    pp=n.create_publisher(B,PERMIT,1)
    def permission():
        msg=B();msg.data=permitted;pp.publish(msg)
    n.create_timer(.04,permission)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            for proc in children:
                if proc.poll() is not None and proc is not producer_proc:raise RuntimeError('relay exited early')
            r.spin_once(n,timeout_sec=.02)
    def isbrake(x):return x[1:]==(1,0.,0.,0.,1.)
    def isdrive(x):return x[1]==2 and abs(x[2]-1.)<1e-5 and x[5]==0.
    def require(ok,label):
        if not ok:raise AssertionError(label)
        print('PASS:',label,flush=True)
    def start(role):
        log=Path.home()/'city30_integration_stage'/('single_writer_'+role+'.log');log.parent.mkdir(parents=True,exist_ok=True)
        f=log.open('w');logs.append(f)
        p=subprocess.Popen([sys.executable,'-u',str(Path(__file__).resolve()),'--'+role],stdout=f,stderr=subprocess.STDOUT)
        children.append(p);return p
    producer_proc=None
    try:
        # Never inspect or publish the real /ctrl_cmd in the lab.
        spin(.5)
        existing=n.get_node_names_and_namespaces()
        require(all(name=='city30_lab_observer' for name,ns in existing),'isolated graph contains no external nodes')
        start('relay');producer_proc=start('producer')
        spin(3)
        require(len(samples)>=10 and all(isbrake(x) for x in samples),'startup output is brake only')
        permitted=True;startidx=len(samples);spin(2)
        require(sum(isdrive(x) for x in samples[startidx:])>=10,'synthetic healthy command passed')
        require(len(n.get_publishers_info_by_topic(OUTPUT))==1,'single synthetic output owner')
        t=time.monotonic();os.kill(producer_proc.pid,signal.SIGSTOP);spin(1.4)
        after=[x for x in samples if x[0]>=t]
        first=next((x[0] for x in after if isbrake(x)),None)
        require(first is not None and first-t<=.65,'producer hang triggers brake within 650ms lab bound')
        print('LAB BRAKE OBSERVED MS:',round((first-t)*1000,1))
        require(sum(isbrake(x) for x in after)>=10 and all(isbrake(x) for x in after if x[0]>first+.05),'brake stays active while producer hangs')
        os.kill(producer_proc.pid,signal.SIGCONT);i=len(samples);spin(1.2)
        require(len(samples[i:])>=10 and all(isbrake(x) for x in samples[i:]),'recovered producer cannot auto-rearm')
        producer_proc.kill();producer_proc.wait(timeout=2);i=len(samples);spin(1.2)
        require(len(samples[i:])>=10 and all(isbrake(x) for x in samples[i:]),'producer exit preserves brake output')
        require(len(n.get_publishers_info_by_topic(OUTPUT))==1,'output owner unchanged after producer failure')
        print('ISOLATED SINGLE WRITER LAB: PASS')
    finally:
        for proc in reversed(children):
            if proc.poll() is None:
                proc.kill()
                try:proc.wait(timeout=2)
                except subprocess.TimeoutExpired:pass
        for f in logs:f.close()
        n.destroy_node();r.try_shutdown()
        print('LIVE NODES CHANGED: NO | LIVE DRIVE AUTHORIZED: NO | PHYSICAL BRAKE VERIFIED: NO')

if __name__=='__main__':
    a=argparse.ArgumentParser();g=a.add_mutually_exclusive_group(required=True)
    for name in ('self-test','lab','producer','relay'):g.add_argument('--'+name,action='store_true')
    args=a.parse_args()
    if args.self_test:self_test()
    elif args.lab:lab()
    elif args.producer:producer()
    elif args.relay:relay()
