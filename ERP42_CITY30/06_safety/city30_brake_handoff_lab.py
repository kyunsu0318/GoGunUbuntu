#!/usr/bin/env python3
"""Isolated brake-only ownership handoff lab. NEVER deploy to live ROS domain.
Uses actual extracted Relay brake/interlock methods, a temporary flock, and a private
ROS topic. No MORAI, gRPC, live latch, session services, or drive authorization.
"""
import argparse
import ast
import fcntl
import hashlib
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace as N


def require(ok, msg):
    if not ok:
        raise RuntimeError(msg)


def read_sources(path):
    text = path.read_text()
    matches = list(re.finditer(r'^===== SOURCE: (.+?) =====\n([0-9a-f]{64})  .+?\n', text, re.M))
    files = {}
    for i, m in enumerate(matches):
        end = matches[i+1].start() if i+1 < len(matches) else len(text)
        body = text[m.end():end]
        require(body.endswith('\n'), 'export separator missing')
        body = body[:-1]  # export adds one newline after cat
        require(hashlib.sha256(body.encode()).hexdigest() == m[2], 'source hash mismatch: '+m[1])
        files[Path(m[1]).name] = body
    require(set(files) == {'morai_guard_relay.py', 'city30_parked_single_writer.py'}, 'missing source')
    return files


def extracted(files, Msg):
    ns = {'CtrlCmd': Msg, 'time': time}
    tree = ast.parse(files['morai_guard_relay.py'])
    cls = next(x for x in tree.body if isinstance(x, ast.ClassDef) and x.name == 'MoraiGuardRelay')
    names = {'send_brake', 'stop_interlock_ok', 'relay_tick'}
    methods = [x for x in cls.body if isinstance(x, ast.FunctionDef) and x.name in names]
    require({x.name for x in methods} == names, 'relay methods missing')
    t = ast.parse(files['city30_parked_single_writer.py'])
    methods += [x for x in t.body if isinstance(x, ast.FunctionDef) and x.name == 'brake']
    exec(compile(ast.Module(body=methods, type_ignores=[]), 'extracted_safe_methods', 'exec'), ns)
    return ns


class FakeMsg:
    def __init__(self):
        self.header = N(stamp=None)
        self.longl_cmd_type = 0
        self.velocity = self.accel = self.acceleration = self.brake = self.front_steer = self.rear_steer = 0.


def relay_fixture(ns, pub, clock, count, fd, owned):
    # Only synthetic/isolated ownership. Real stop remains asserted, always.
    f = N(output_enabled=owned, control_owned=owned, ctrl_pub=pub,
          output_lock_fd=fd, stop_at=time.monotonic(), stop_requested=True,
          stop_latched=True, get_clock=lambda:clock,
          count_publishers=lambda t:count(t), ensure_output_lease=lambda:fd is not None)
    for k in ('send_brake', 'stop_interlock_ok', 'relay_tick'):
        setattr(f, k, ns[k].__get__(f))
    return f


def open_lock(path):
    return os.open(path, os.O_CREAT | os.O_RDWR, 0o600)


def claim(fd):
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except BlockingIOError:
        return False


def offline(files):
    ns = extracted(files, FakeMsg)
    sent=[]; clock=N(now=lambda:N(to_msg=lambda:None)); pub=N(publish=sent.append)
    f = relay_fixture(ns, pub, clock, lambda t:1, 123, False)
    checks=0
    def check(name, ok):
        nonlocal checks
        require(ok,name); checks+=1; print('PASS:',name,flush=True)
    f.relay_tick(); check('actual Relay without authority sends nothing',not sent)
    f.output_enabled=f.control_owned=True
    f.relay_tick(); check('actual Relay with asserted stop sends full brake',len(sent)==1 and ns['brake'](sent[-1]))
    f.stop_requested=False
    f.relay_tick(); check('actual Relay sticky stop cannot be cleared by fresh false',len(sent)==2 and ns['brake'](sent[-1]))
    f.count_publishers=lambda t:2
    f.relay_tick(); check('actual brake method refuses duplicate writers',len(sent)==2)
    f.count_publishers=lambda t:1; f.output_lock_fd=None
    # Lease predicate is a fixture; separate real OS lock tested below.
    f.send_brake(); check('actual brake method refuses absent lease',len(sent)==2)
    with tempfile.TemporaryDirectory(prefix='city30_offline_') as d:
        p=Path(d)/'lab.lock'; a=open_lock(p); b=open_lock(p)
        try:
            check('temporary OS lock first owner',claim(a))
            check('temporary OS lock rejects competing descriptor',not claim(b))
            os.close(a); a=None
            check('temporary OS lock transferred after release',claim(b))
        finally:
            if a is not None:os.close(a)
            os.close(b)
    print('OFFLINE_HANDOFF:',checks,'PASS',flush=True)


def require_isolated():
    require(os.getenv('ROS_DOMAIN_ID')=='91' and os.getenv('ROS_LOCALHOST_ONLY')=='1', 'requires domain 91 and localhost only')
    require(not os.getenv('CYCLONEDDS_URI'), 'unset CYCLONEDDS_URI in isolated subshell')


def old_worker(source, folder):
    require_isolated()
    require(folder.name.startswith('city30_handoff_lab_') and folder.parent==Path(tempfile.gettempdir()), 'temporary lab folder required')
    topic='/city30_handoff_lab/brake_'+folder.name.rsplit('_',1)[-1].replace('-','_')
    import rclpy
    from rclpy.node import Node
    from morai_ros2_msgs.msg import CtrlCmd
    ns=extracted(read_sources(source),CtrlCmd)
    fd=open_lock(folder/'lab.lock'); node=None; pub=None
    try:
        require(claim(fd),'old lab owner cannot lock')
        rclpy.init(args=[]); node=Node('city30_handoff_old_fixture')
        pub=node.create_publisher(CtrlCmd,topic,10)
        (folder/'ready').touch()
        start=time.monotonic()
        while rclpy.ok() and not (folder/'release').exists() and time.monotonic()-start<20:
            rclpy.spin_once(node,timeout_sec=.005)
            m=CtrlCmd();m.header.stamp=node.get_clock().now().to_msg();m.longl_cmd_type=1;m.brake=1.
            require(ns['brake'](m),'old fixture invalid brake');pub.publish(m);time.sleep(.025)
    finally:
        if node is not None:
            if pub is not None:node.destroy_publisher(pub)
            node.destroy_node();rclpy.try_shutdown()
        os.close(fd)


def ros_lab(files, source):
    require_isolated()
    import rclpy
    from rclpy.node import Node
    from morai_ros2_msgs.msg import CtrlCmd
    ns=extracted(files,CtrlCmd)
    rclpy.init(args=[]); node=Node('city30_handoff_observer_fixture')
    try:
        with tempfile.TemporaryDirectory(prefix='city30_handoff_lab_') as d:
            folder=Path(d);topic='/city30_handoff_lab/brake_'+folder.name.rsplit('_',1)[-1].replace('-','_')
            samples=[]; duplicates=[]
            sub=node.create_subscription(CtrlCmd,topic,lambda m:samples.append((time.monotonic(),ns['brake'](m))),10)
            fd=open_lock(folder/'lab.lock'); proc=None; pub=None
            def count(_):return node.count_publishers(topic)
            def pump():
                rclpy.spin_once(node,timeout_sec=.02)
                n=count(topic)
                if n>1:duplicates.append(n)
            def wait(predicate,seconds):
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    pump()
                    if predicate():return True
                return False
            try:
                proc=subprocess.Popen([sys.executable,'-u',str(Path(__file__).resolve()),'--source',str(source.resolve()),'--old-fixture',str(folder)])
                require(wait(lambda:(folder/'ready').exists() and count(topic)==1 and len(samples)>=5,6),'old fixture not discovered')
                require(proc.poll() is None and all(v for _,v in samples),'old output invalid')
                require(not claim(fd),'competing process obtained lease')
                print('PASS: independent process lock excludes new writer',flush=True)
                require(count(topic)==1,'old writer not unique')
                (folder/'release').touch(); t=time.monotonic()
                require(wait(lambda:proc.poll() is not None and count(topic)==0,12),'old exit or DDS removal not confirmed')
                require(proc.returncode==0,'old fixture failed')
                require(claim(fd),'new owner cannot obtain lease')
                require(count(topic)==0,'graph changed before new publish')
                print('PASS: old process exited, graph empty, new lease acquired',flush=True)
                graph_ms=(time.monotonic()-t)*1000
                # Drain queued old messages before creating the successor.
                drain_end=time.monotonic()+.2
                while time.monotonic()<drain_end:pump()
                require(count(topic)==0,'graph changed during drain')
                last_old=samples[-1][0]
                pub=node.create_publisher(CtrlCmd,topic,10)
                require(wait(lambda:count(topic)==1 and node.count_subscribers(topic)==1,3),'new graph not ready')
                f=relay_fixture(ns,pub,node.get_clock(),count,fd,True)
                start_idx=len(samples); end=time.monotonic()+2
                while time.monotonic()<end and len(samples)<start_idx+5:
                    f.stop_at=time.monotonic();f.relay_tick();pump();time.sleep(.02)
                require(len(samples)>=start_idx+5,'new brake not observed')
                require(all(v for _,v in samples) and not duplicates,'unsafe or duplicate lab output')
                print('PASS: actual Relay tick emits brake under preserved stop',flush=True)
                print('PASS: no duplicate graph observations or non-brake samples',flush=True)
                print('OLD_EXIT_AND_LEASE_MS:',round(graph_ms,2),flush=True)
                print('OBSERVED_BRAKE_GAP_MS:',round((samples[start_idx][0]-last_old)*1000,2),flush=True)
                print('ROS_HANDOFF_LAB: PASS',flush=True)
            finally:
                if pub is not None:node.destroy_publisher(pub)
                if proc is not None and proc.poll() is None:
                    # Only this isolated child, never a live process.
                    (folder/'release').touch()
                    try:proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:proc.kill();proc.wait(timeout=2)
                os.close(fd)
                node.destroy_subscription(sub)
    finally:
        node.destroy_node();rclpy.try_shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',required=True,type=Path)
    g=p.add_mutually_exclusive_group();g.add_argument('--ros-lab',action='store_true');g.add_argument('--old-fixture',type=Path)
    a=p.parse_args()
    if a.old_fixture is not None:old_worker(a.source,a.old_fixture);return
    files=read_sources(a.source);print('RELAY_SOURCE_HASHES: 2/2 MATCH',flush=True)
    offline(files)
    if a.ros_lab:ros_lab(files,a.source)
    print('LIVE FILES CHANGED: NO | LIVE LATCH CHANGED: NO | LIVE DRIVE AUTHORIZED: NO',flush=True)

if __name__=='__main__':main()
