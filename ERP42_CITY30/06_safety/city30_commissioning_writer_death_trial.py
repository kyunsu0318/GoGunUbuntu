#!/usr/bin/env python3
"""Same-instance MORAI-only commissioning trial; separate command topic.
No writes to project /ctrl_cmd, latch, session, or Autoware state.
Operator must visibly pause, confirm SIM only, and remap the simulator command
subscriber to the trial topic through a supervised parked-monitor handoff.
Never automatically resumes. Trial-writer death test only, not a normal drive release or proof for the production writer.
"""
import argparse
import fcntl
import json
import math
import multiprocessing as mp
import os
import select
import signal
import subprocess
from pathlib import Path
import sys
import time

DOMAIN = '0'
CMD = '/city30_commissioning/ctrl_cmd'
EGO = '/ego_vehicle_status'
NODE = 'city30_commissioning_brake_writer'
STANDBY_NODE = 'city30_commissioning_independent_brake'
TAKEOVER_TIMEOUT = 0.8
TEST_LOCK = Path.home() / 'morai_ws/state/city30_commissioning_test_writer.lock'
TARGET = 0.5  # km/h; intentionally retain legacy 1 km/h command limit
MAX_SPEED = 1.0
STALE = .25
STOP_SPEED = .05
FEEDBACK_AGE = .5
PAUSE_PORT = 7789
# Preparation and motion are independently bounded. No acceleration during READY.
PREPARE_TIMEOUT = 600.0
MOTION_TIMEOUT = 15.0
GUI_TIMEOUT = 600.0
DISCOVERY_ALLOWANCE = 20.0



def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def classify_ack(raw, expected):
    if not raw:
        raise RuntimeError('terminal EOF; keep MORAI paused')
    value = raw.decode('utf-8', errors='replace').strip()
    if value == 'CANCEL':
        raise RuntimeError('operator explicitly cancelled')
    if value == expected:
        return True
    if value:
        print('Expected '+expected+' (or CANCEL). Try again.', flush=True)
    return False


def tty_ack(expected, timeout):
    # Use the actual terminal, not the stdin of a pasted shell block.
    fd = os.open('/dev/tty', os.O_RDONLY | os.O_NOCTTY)
    try:
        if not select.select([fd], [], [], timeout)[0]:
            return False
        return classify_ack(os.read(fd, 4096), expected)
    finally:
        os.close(fd)


def check_environment():
    require(os.environ.get('ROS_DOMAIN_ID') == DOMAIN, 'project simulator domain 0 required')
    require(os.environ.get('ROS_LOCALHOST_ONLY') == '0', 'expected project simulator settings')
    cfg = Path.home() / 'morai_ws/config/cyclonedds_city30.xml'
    require(os.environ.get('CYCLONEDDS_URI') in (cfg.as_uri(), 'file://' + str(cfg)), 'unexpected DDS settings')
    latch = Path.home() / 'morai_ws/state/kcity_independent_stop_latch_v1.json'
    require(latch.is_file() and not latch.is_symlink(), 'preserved project latch required')
    data = latch.read_bytes()
    require(json.loads(data).get('blocked') is True, 'project latch must remain blocked')
    # Confirm a locally running MORAI simulator process as additional evidence.
    # This is not cryptographic identity of a DDS endpoint; operator confirmation is mandatory.
    sims = []
    for d in Path('/proc').iterdir():
        if not d.name.isdigit(): continue
        try:
            if d.stat().st_uid == os.getuid() and (d/'exe').resolve(strict=True).name == 'Simulator.x86_64':
                sims.append(d.name)
        except OSError: pass
    require(len(sims)==1, 'exactly one local MORAI simulator process required')
    return latch, data


def sample(msg, seq):
    v, p = msg.velocity, msg.position
    speed = math.hypot(float(v.x), float(v.y), float(v.z)) * 3.6
    position = (float(p.x), float(p.y), float(p.z))
    brake = float(msg.brake)
    require(all(math.isfinite(x) for x in (speed, brake, *position)) and 0 <= brake <= 1,
            'invalid vehicle feedback')
    accel = float(msg.accel)
    require(math.isfinite(accel) and 0 <= accel <= 1, 'invalid accelerator feedback')
    return dict(t=time.monotonic(), seq=seq, speed=speed, brake=brake, pos=position, accel=accel)


class Trace:
    """Only fresh, distinct samples after the actual first brake publication count."""
    def __init__(self, before, brake_at, candidate_at):
        require(before['speed'] >= .2, 'moving baseline absent')
        self.before = before
        self.brake_at, self.candidate_at = brake_at, candidate_at
        self.last = before
        self.brake_feedback = None
        self.stop_since = None
        self.distance = 0.
        self.samples = 0
        self.stop_samples = 0
        self.final = None

    def add(self, s):
        if s['seq'] <= self.last['seq'] or s['t'] <= self.brake_at:
            return
        self.distance += math.dist(self.last['pos'], s['pos'])
        self.last = s
        self.samples += 1
        if s['brake'] >= .9 and self.brake_feedback is None:
            self.brake_feedback = s['t']
        if s['speed'] <= STOP_SPEED and s['brake'] >= .9:
            if self.stop_since is None:
                self.stop_since = s['t']
                self.stop_samples = 0
            self.stop_samples += 1
        else:
            self.stop_since = None
            self.stop_samples = 0
        if (self.brake_feedback is not None and self.stop_since is not None
                and self.stop_samples >= 3 and s['t'] - self.stop_since >= .5):
            self.final = s

    def report(self):
        require(self.final is not None, 'sustained brake feedback and stop not observed')
        return dict(last_candidate_to_first_brake_ms=round((self.brake_at-self.candidate_at)*1000, 3),
                    first_brake_to_feedback_ms=round((self.brake_feedback-self.brake_at)*1000, 3),
                    first_brake_to_sustained_stop_ms=round((self.stop_since-self.brake_at)*1000, 3),
                    confirmation_hold_ms=round((self.final['t']-self.stop_since)*1000, 3),
                    speed_at_last_prebrake_sample_kmh=self.before['speed'],
                    final_speed_kmh=self.final['speed'],
                    distance_from_last_prebrake_sample_m=round(self.distance, 5),
                    post_brake_samples=self.samples)


def writer(pipe, stop):
    n = pub = None
    fd = None
    ctx = None
    own = None
    state = 'DISCOVERY'
    last = None
    seq = 0
    drive_count = 0
    drive_start_seq = None
    gear = None
    gear_at = None
    try:
        latch, original = check_environment()
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus
        rclpy.init(args=[])
        ctx = rclpy
        n = Node(NODE)
        def receive(m):
            nonlocal last, seq
            seq += 1
            last = sample(m, seq)
        sub = n.create_subscription(EgoVehicleStatus, EGO, receive, qos_profile_sensor_data)
        from autoware_vehicle_msgs.msg import GearReport
        def receive_gear(m):
            nonlocal gear, gear_at
            gear, gear_at = int(m.report), time.monotonic()
        gear_sub = n.create_subscription(GearReport, '/vehicle/status/gear_status', receive_gear, 10)
        def gear_ok():
            return gear == GearReport.DRIVE and gear_at is not None and 0 <= time.monotonic()-gear_at < 1.0
        def graph(expect_owner):
            require(latch.read_bytes() == original, 'existing latch changed')
            s = n.get_subscriptions_info_by_topic(CMD)
            p = n.get_publishers_info_by_topic(EGO)
            w = n.get_publishers_info_by_topic(CMD)
            old = n.get_subscriptions_info_by_topic('/ctrl_cmd')
            old_w = n.get_publishers_info_by_topic('/ctrl_cmd')
            sim = (len(s) == len(p) == 1 and s[0].node_name.lower() == 'moraisimnode'
                   and s[0].node_namespace == '/' and p[0].node_name == s[0].node_name
                   and p[0].node_namespace == s[0].node_namespace)
            # Do not run if the simulator is still receiving the original parked command.
            separated = (not any(e.node_name.lower() == 'moraisimnode' for e in old)
                         and len(old_w) == 1 and old_w[0].node_name == 'city30_parked_single_writer'
                         and old_w[0].node_namespace == '/')
            mine = (len(w) == 1 and w[0].node_name == NODE and w[0].node_namespace == '/')
            return sim and separated and (mine if expect_owner else not w)
        own = lambda: graph(True)
        def publish(drive=False):
            nonlocal drive_count
            require(pub is not None and own(), 'exclusive lab writer lost')
            if drive:
                require(gear_ok(), 'fresh DRIVE gear feedback absent')
            m = CtrlCmd()
            m.header.stamp = n.get_clock().now().to_msg()
            m.longl_cmd_type = 2 if drive else 1
            m.velocity = TARGET if drive else 0.
            m.brake = 0. if drive else 1.
            m.accel = m.acceleration = m.front_steer = m.rear_steer = 0.
            pub.publish(m)
            if drive: drive_count += 1
        def beat(extra=None):
            feedback = None if last is None else dict(last)
            pipe.send(dict(kind='heartbeat', state=state, speed=None if last is None else last['speed'],
                           feedback=feedback, gear=gear, gear_fresh=gear_ok(), drive_count=drive_count,
                           post_drive_sample=last is not None and drive_start_seq is not None and last['seq'] > drive_start_seq,
                           extra=extra))
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline and not stop.is_set():
            rclpy.spin_once(n, timeout_sec=.05)
            if graph(False) and last and time.monotonic()-last['t'] < FEEDBACK_AGE:
                require(last['speed'] <= STOP_SPEED, 'lab vehicle must start stationary')
                break
            beat()
        else:
            raise RuntimeError('lab endpoints or fresh ego feedback missing')
        fd = os.open(str(TEST_LOCK), os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        require(graph(False), 'test topic occupied after lock acquisition')
        pub = n.create_publisher(CtrlCmd, CMD, 10)
        deadline = time.monotonic()+2
        while not own() and time.monotonic()<deadline and not stop.is_set():
            rclpy.spin_once(n, timeout_sec=.03)
            beat()
        require(own() and not stop.is_set(), 'exclusive writer not established')
        state = 'INITIAL_BRAKE'
        stable = None
        candidate_at = None
        trace = None
        started = time.monotonic()
        origin = last['pos']
        ready_at = None
        motion_at = None
        while not stop.is_set():
            rclpy.spin_once(n, timeout_sec=.015)
            now = time.monotonic()
            require(own(), 'lab graph changed')
            require(last is not None and now-last['t'] < FEEDBACK_AGE, 'ego feedback stale')
            require(last['speed'] <= MAX_SPEED, 'actual speed exceeds trial limit')
            require(math.dist(origin, last['pos']) <= 1.0, 'trial displacement exceeds 1 metre')
            if state == 'READY':
                require(now-ready_at < PREPARE_TIMEOUT, 'operator preparation timed out')
                require(last['speed'] <= STOP_SPEED and last['brake'] >= .9,
                        'vehicle not held stationary before START')
            if motion_at is not None and state != 'STOP_CONFIRMED':
                require(now-motion_at < MOTION_TIMEOUT, 'motion trial time limit exceeded')
            while pipe.poll():
                message = pipe.recv()
                if message.get('kind') == 'candidate' and state in ('READY','DRIVE'):
                    sent = float(message['t'])
                    require(0 <= time.monotonic()-sent < STALE, 'candidate already stale')
                    candidate_at = sent
            if state == 'INITIAL_BRAKE':
                publish()
                if last['brake'] >= .9 and last['speed'] <= STOP_SPEED:
                    stable = now if stable is None else stable
                    if now-stable >= .5:
                        state = 'READY'; ready_at = now
                else:
                    stable = None
                require(now-started < 4 or state == 'READY', 'initial brake not confirmed')
            elif state == 'READY':
                if candidate_at is None:
                    publish()
                else:
                    require(gear_ok(), 'fresh DRIVE gear feedback absent before motion')
                    motion_at = time.monotonic()
                    drive_start_seq = last['seq']
                    state = 'DRIVE'; publish(True)
            elif state == 'DRIVE':
                if now-candidate_at >= STALE:
                    publish()
                    trace = Trace(last.copy(), time.monotonic(), candidate_at)
                    state = 'BRAKING'
                    print('INPUT STREAM LOST: FULL BRAKE PUBLISHED', flush=True)
                else:
                    publish(True)
            elif state == 'BRAKING':
                publish()
                trace.add(last)
                require(now-trace.brake_at < 4, 'sustained stop not confirmed before timeout')
                if trace.final is not None:
                    result = trace.report()
                    state = 'STOP_CONFIRMED'
                    pipe.send(dict(kind='result', result=result))
            elif state == 'STOP_CONFIRMED':
                publish()
            beat()
            time.sleep(.02)
        require(state == 'STOP_CONFIRMED', 'trial terminated before confirmed stop')
    except BaseException as e:
        try: pipe.send(dict(kind='fault', reason=repr(e)))
        except Exception: pass
        raise
    finally:
        # Never publish without exclusive graph ownership. Parent requests Pause independently.
        if n is not None and pub is not None:
            try:
                deadline = time.monotonic()+.7
                while time.monotonic() < deadline and own():
                    publish(); time.sleep(.03)
            except Exception: pass
            n.destroy_publisher(pub)
        if n is not None: n.destroy_node()
        if fd is not None: os.close(fd)
        if ctx is not None: ctx.try_shutdown()
        pipe.close()


class Handoff:
    """Operator-controlled simulator-only transition; never edits project latch or /ctrl_cmd."""
    def __init__(self, pause, latch, original):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus
        self.rclpy = rclpy
        rclpy.init(args=[])
        self.n = Node('city30_commissioning_handoff')
        self.pause, self.latch, self.original = pause, latch, original
        self.samples = {}; self.monitor = None; self.retiring = False
        self.status = Path.home()/'morai_ws/state/city30_parked_pause_service/status.json'
        self.subs = [self.n.create_subscription(cls, topic,
                     lambda m,k=key:self.samples.update({k:(time.monotonic(),m)}), qos_profile_sensor_data)
                     for cls,topic,key in [(CtrlCmd,'/ctrl_cmd','cmd'),(EgoVehicleStatus,EGO,'ego')]]
    @staticmethod
    def token(pid):
        try:
            a=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()
            return None if a[0]=='Z' else a[19]
        except (OSError,IndexError): return None
    def graph_parked(self):
        def names(topic, sub=False):
            eps=(self.n.get_subscriptions_info_by_topic if sub else self.n.get_publishers_info_by_topic)(topic)
            return [(x.node_namespace,x.node_name.lower()) for x in eps]
        if names('/ctrl_cmd') != [('/','city30_parked_single_writer')]: return False
        if names('/ctrl_cmd',True).count(('/','moraisimnode')) != 1: return False
        if ('/','moraisimnode') in names(CMD,True) or names(CMD): return False
        if names(EGO) != [('/','moraisimnode')]: return False
        return self.latch.read_bytes()==self.original
    def parked(self):
        now=time.monotonic(); ct,c=self.samples.get('cmd',(-math.inf,None)); et,e=self.samples.get('ego',(-math.inf,None))
        if not (self.graph_parked() and now-ct<.4 and now-et<.8): return False
        return (c.longl_cmd_type==1 and c.brake==1. and all(getattr(c,k)==0. for k in ('velocity','accel','acceleration','front_steer','rear_steer'))
                and math.hypot(e.velocity.x,e.velocity.y,e.velocity.z)*3.6<.18 and .9<=e.brake<=1.)
    def wait_parked(self,seconds=6):
        end=time.monotonic()+seconds; good=None
        while time.monotonic()<end:
            self.rclpy.spin_once(self.n,timeout_sec=.05)
            if self.parked():
                good=time.monotonic() if good is None else good
                if time.monotonic()-good>=.5:return True
            else: good=None
        return False
    def request_pause(self):
        require(self.pause(),'Pause RPC not acknowledged; manually pause MORAI')
    def prompt_paused(self,message,answer,seconds=GUI_TIMEOUT):
        # Keep simulation paused during the manual GUI transition, no automatic Resume.
        print(message,flush=True); end=time.monotonic()+seconds; next_pause=0.
        while time.monotonic()<end:
            if time.monotonic()>=next_pause:
                self.request_pause();next_pause=time.monotonic()+1.5
            if tty_ack(answer,.15):
                self.request_pause();return
        raise RuntimeError('operator GUI transition timed out; keep simulator paused')
    def begin(self):
        self.request_pause()
        require(self.wait_parked(),'original parked graph or brake feedback not confirmed')
        st=json.loads(self.status.read_text()); pid=int(st['pid']); token=self.token(pid)
        require(token and st.get('state')=='MONITORING_PARKED' and st.get('parked_only') is True
                and st.get('drive_authorized') is False and st.get('fault') is None
                and 0<=time.monotonic()-float(st['monotonic'])<2.,'parked monitor not healthy')
        proc=Path(f'/proc/{pid}')
        require(proc.stat().st_uid==os.getuid(),'monitor UID mismatch')
        argv=[os.fsdecode(x) for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
        require(len(argv)>=3 and any(Path(x).name=='city30_parked_pause_service.py' for x in argv[1:])
                and '--parked-only' in argv and Path(argv[0]).name.startswith('python'),'wrong monitor process')
        env=dict(os.fsdecode(x).split('=',1) for x in (proc/'environ').read_bytes().split(b'\0') if b'=' in x)
        cwd=os.readlink(proc/'cwd'); self.monitor=(pid,token,argv,env,cwd)
        require(self.token(pid)==token,'monitor PID changed')
        self.retiring=True; os.kill(pid,signal.SIGTERM)
        end=time.monotonic()+6
        while self.token(pid)==token and time.monotonic()<end:time.sleep(.05)
        require(self.token(pid)!=token,'parked monitor did not retire; DO NOT change network')
        self.request_pause()
        print('HANDOFF WATCHDOG ACTIVE | OLD WRITER AND LATCH PRESERVED',flush=True)
        self.prompt_paused('MORAI paused: Disconnect Ego Network, change ONLY Cmd Control Message Topic to '+CMD+' and Connect. Keep ESC untouched. Type REMAPPED then Enter.', 'REMAPPED')
    def restore(self):
        if not self.retiring:return True
        pid,token,argv,env,cwd=self.monitor
        self.request_pause()
        if self.wait_parked(2):
            print('ORIGINAL PARKED GRAPH ALREADY PRESENT; NO GUI CHANGE NEEDED',flush=True)
        else:
            self.prompt_paused('RESTORE: keep MORAI paused. Set Cmd Control Message Topic back to /ctrl_cmd and Connect. If already restored leave it. Type RESTORED then Enter.', 'RESTORED')
            require(self.wait_parked(10),'original parked brake/graph not restored; keep paused')
        if self.token(pid)==token:
            raise RuntimeError('old monitor still present; inspect manually, no duplicate started')
        log=Path.home()/'morai_ws/state/city30_parked_pause_service/commissioning_restore.log'
        with log.open('a') as f:
            p=subprocess.Popen(argv,env=env,cwd=cwd,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        end=time.monotonic()+8
        while time.monotonic()<end:
            require(p.poll() is None,'parked monitor restart failed; keep paused')
            try:
                st=json.loads(self.status.read_text())
                if st.get('pid')==p.pid and st.get('state')=='MONITORING_PARKED' and st.get('fault') is None and 0<=time.monotonic()-float(st['monotonic'])<2:
                    print('ORIGINAL PARKED MONITOR RESTORED',flush=True);return True
            except (OSError,ValueError,TypeError,KeyError):pass
            time.sleep(.1)
        raise RuntimeError('parked monitor restart not confirmed; keep paused')
    def close(self):
        self.n.destroy_node();self.rclpy.try_shutdown()



def death_takeover(handoff, proc, before, latch, original, fault_at):
    """Independent parent acquires test output after actual child death only.
    No forced discovery, no concurrent output. Pause on any failure via caller.
    """
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus
    rclpy = handoff.rclpy
    n = Node(STANDBY_NODE)
    fd = pub = None
    seq = int(before['seq'])
    last = None
    trace = None
    def receive(m):
        nonlocal seq, last
        seq += 1
        last = sample(m, seq)
    sub = n.create_subscription(EgoVehicleStatus, EGO, receive, qos_profile_sensor_data)
    def names(topic, subscriber=False):
        eps = (n.get_subscriptions_info_by_topic if subscriber else n.get_publishers_info_by_topic)(topic)
        return [(e.node_namespace, e.node_name) for e in eps]
    def topology(expected):
        require(latch.read_bytes() == original, 'project latch changed')
        require(names('/ctrl_cmd') == [('/', 'city30_parked_single_writer')], 'original writer changed')
        require(not any(a == '/' and b.lower() == 'moraisimnode' for a,b in names('/ctrl_cmd', True)), 'original simulator topic reconnected unexpectedly')
        require([(a,b.lower()) for a,b in names(CMD, True)] == [('/', 'moraisimnode')], 'trial simulator subscriber changed')
        require([(a,b.lower()) for a,b in names(EGO)] == [('/', 'moraisimnode')], 'ego publisher changed')
        return names(CMD) == expected
    def feedback_ok():
        return last is not None and 0 <= time.monotonic()-last['t'] < FEEDBACK_AGE and last['speed'] <= MAX_SPEED and math.dist(before['pos'],last['pos']) <= .5
    def brake():
        require(topology([('/', STANDBY_NODE)]), 'standby exclusive graph lost')
        m=CtrlCmd();m.header.stamp=n.get_clock().now().to_msg();m.longl_cmd_type=1
        m.velocity=m.accel=m.acceleration=m.front_steer=m.rear_steer=0.;m.brake=1.
        pub.publish(m)
    try:
        deadline = fault_at + TAKEOVER_TIMEOUT
        # Only the child of this trial is killed, not the existing production writer.
        proc.join(timeout=max(0., min(.15, deadline-time.monotonic())))
        require(not proc.is_alive() and proc.exitcode == -signal.SIGKILL, 'trial child death not confirmed')
        while time.monotonic() < deadline:
            rclpy.spin_once(n,timeout_sec=.01)
            if topology([]) and feedback_ok(): break
        else: raise RuntimeError('empty test graph/fresh feedback not confirmed within takeover budget')
        require(last['speed'] >= .2 and last['brake'] < .9, 'vehicle already stopped/braked before independent takeover; no proof')
        fd = os.open(str(TEST_LOCK), os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        require(topology([]), 'test graph occupied after lock')
        pub = n.create_publisher(CtrlCmd,CMD,10)
        while time.monotonic() < deadline:
            rclpy.spin_once(n,timeout_sec=.005)
            if topology([('/',STANDBY_NODE)]) and pub.get_subscription_count()==1 and feedback_ok():break
        else:raise RuntimeError('standby publisher discovery deadline exceeded')
        require(last['speed'] >= .2 and last['brake'] < .9, 'moving baseline absent at standby publication')
        pre=last.copy();brake();brake_at=time.monotonic()
        require(brake_at <= deadline,'takeover deadline exceeded')
        trace=Trace(pre,brake_at,fault_at)
        print('INDEPENDENT FULL BRAKE PUBLISHED',flush=True)
        while time.monotonic()-brake_at < 4.:
            rclpy.spin_once(n,timeout_sec=.015)
            require(feedback_ok(),'invalid or stale feedback during independent braking')
            brake();trace.add(last)
            if trace.final is not None:
                r=trace.report()
                r['writer_death_to_first_brake_ms']=r.pop('last_candidate_to_first_brake_ms')
                r['failed_writer_exitcode']=proc.exitcode
                # Pause while still owning brake; wait for an ACK before cleanup.
                handoff.request_pause()
                return r
            time.sleep(.02)
        raise RuntimeError('independent sustained stop not observed')
    finally:
        # A failure must request Pause before dropping the standby publisher.
        # An ACK is not proof of actual brake; unsuccessful trials remain failed.
        try:handoff.request_pause()
        finally:
            if pub is not None:n.destroy_publisher(pub)
            n.destroy_node()
            if fd is not None:os.close(fd)


def run(proto):
    latch, original = check_environment()
    require(proto.is_dir(), 'official gRPC proto directory missing')
    sys.path.insert(0, str(proto))
    import grpc
    from morai.common import enum_pb2, type_pb2, result_pb2
    channel = grpc.insecure_channel(f'127.0.0.1:{PAUSE_PORT}')
    pause = channel.unary_unary('/morai_sim_api.simulation.Simulation/Pause',request_serializer=type_pb2.Empty.SerializeToString,response_deserializer=result_pb2.Result.FromString)
    grpc.channel_ready_future(channel).result(timeout=2)
    def pause_ok():return pause(type_pb2.Empty(),timeout=1.5).status==enum_pb2.STATUS_CODE_SUCCESS
    ctx = mp.get_context('spawn'); parent, child = ctx.Pipe(); stop = ctx.Event()
    proc = ctx.Process(target=writer,args=(child,stop),name='commissioning_brake_writer')
    report={'scope':'same MORAI simulator, isolated trial writer death and independent brake takeover','target_kmh':TARGET,'command_topic':CMD,'relay_death_brake_verified':False,'trial_writer_death_brake_verified':False,'production_drive_authorized':False,'trial_pass':False,'pause_ack':False,'original_latch_preserved':False,'parked_restored':False}
    handoff=None; result=None
    diag = dict(published_drive_count=0, feedback_samples=0, last_seq=-1, peak_speed_kmh=0., min_brake=None, max_accel=None, first_pos=None, max_displacement_from_first_feedback_m=0., last_gear=None, last_gear_fresh_drive=None)
    last_diag = 0.
    try:
        handoff=Handoff(pause_ok,latch,original);handoff.begin()
        proc.start();child.close()
        print('TRIAL WATCHDOG ACTIVE. Keep MORAI paused until BRAKE CONFIRMED.',flush=True)
        start=time.monotonic();last_hb=start;send_at=0.;ready=False;cut=False;drive_started=None;ready_at=None;go=False
        while time.monotonic()-start < PREPARE_TIMEOUT + MOTION_TIMEOUT + DISCOVERY_ALLOWANCE:
            if parent.poll(.02):
                m=parent.recv()
                if m['kind']=='fault':raise RuntimeError(m['reason'])
                if m['kind']=='result':raise RuntimeError('input-loss stop occurred before writer-death test; not a pass')
                last_hb=time.monotonic()
                if m['state']=='READY' and not ready:
                    ready=True;ready_at=time.monotonic()
                    print('BRAKE CONFIRMED | 10 minutes maximum to prepare; full brake held.',flush=True)
                    print('If clear, close settings, manually resume using ESC. Only if the on-screen Pause label disappears, type START and Enter. If it does not disappear, type CANCEL. No screenshot needed.',flush=True)
                if m['state']=='DRIVE' and drive_started is None:drive_started=time.monotonic()
                if m['state']=='DRIVE':
                    diag['published_drive_count'] = max(diag['published_drive_count'], m.get('drive_count', 0))
                    f = m.get('feedback')
                    if f and m.get('post_drive_sample') and f['seq'] > diag['last_seq']:
                        diag['last_seq'] = f['seq']
                        diag['feedback_samples'] += 1
                        diag['peak_speed_kmh'] = max(diag['peak_speed_kmh'], f['speed'])
                        diag['min_brake'] = f['brake'] if diag['min_brake'] is None else min(diag['min_brake'], f['brake'])
                        diag['max_accel'] = f['accel'] if diag['max_accel'] is None else max(diag['max_accel'], f['accel'])
                        if diag['first_pos'] is None: diag['first_pos'] = f['pos']
                        diag['max_displacement_from_first_feedback_m'] = max(diag['max_displacement_from_first_feedback_m'], math.dist(diag['first_pos'], f['pos']))
                        diag['last_gear'] = m.get('gear')
                        diag['last_gear_fresh_drive'] = m.get('gear_fresh')
                        if time.monotonic()-last_diag >= 1:
                            print('DRIVE FEEDBACK:', json.dumps({k:diag[k] for k in ('published_drive_count','peak_speed_kmh','min_brake','max_accel','last_gear_fresh_drive')}), flush=True)
                            last_diag = time.monotonic()
                if m['state']=='DRIVE' and m['speed'] is not None and m['speed']>=.30 and not cut:
                    f=m.get('feedback')
                    require(f is not None and 0<=time.monotonic()-f['t']<.2 and f['brake']<.9 and m.get('post_drive_sample'), 'fresh moving baseline missing')
                    cut=True
                    print('MOVING BASELINE:',round(m['speed'],4),'km/h | STOPPING ONLY THE TRIAL WRITER PROCESS',flush=True)
                    fault_at=time.monotonic()
                    proc.kill()
                    result=death_takeover(handoff,proc,f,latch,original,fault_at)
                    break
            now=time.monotonic()
            require(proc.is_alive() and now-last_hb<1.5,'writer process/heartbeat lost')
            require(drive_started is None or cut or now-drive_started<6,'vehicle did not move; do not increase throttle')
            require(not go or ready_at is not None, 'START without READY')
            if go:
                require(now-go_at < MOTION_TIMEOUT, 'motion trial time limit exceeded')
            require(latch.read_bytes()==original,'project latch changed')
            if ready and not go:
                require(now-ready_at<PREPARE_TIMEOUT,'operator start not received')
                if tty_ack('START',0):
                    go_at=time.monotonic();go=True
                    print('START ACCEPTED | bounded motion trial',flush=True)
            now=time.monotonic()
            if go and not cut and now-send_at>=.05:
                parent.send(dict(kind='candidate',t=now));send_at=now
        require(result is not None,'no brake evidence result')
        report['measurements']=result;report['trial_pass']=True
        print('MOVING WRITER-DEATH BRAKE: PASS',json.dumps(result),flush=True)
    except BaseException as e:
        report['fault']=repr(e);print('TRIAL FAILED:',repr(e),flush=True)
    finally:
        try:
            t=time.monotonic();report['pause_ack']=pause_ok();report['pause_rpc_ms']=round((time.monotonic()-t)*1000,3)
        except BaseException as e:report['pause_error']=repr(e)
        stop.set()
        if proc.pid is not None:
            proc.join(timeout=3)
            if proc.is_alive():proc.terminate();proc.join(timeout=1)
            report['writer_exitcode']=proc.exitcode
        if handoff is not None:
            try:
                require(proc.pid is None or not proc.is_alive(),'trial writer still alive; keep paused')
                report['parked_restored']=handoff.restore()
            except BaseException as e:
                report['restore_error']=repr(e);print('RESTORE NOT CONFIRMED:',repr(e),'| KEEP MORAI PAUSED',flush=True)
            finally:handoff.close()
        parent.close();channel.close()
        report['drive_diagnostics'] = diag
        report['trial_pass'] = bool(report['trial_pass'] and report['pause_ack'] and report.get('writer_exitcode')==-signal.SIGKILL and report['parked_restored'])
        report['original_latch_preserved']=latch.is_file() and latch.read_bytes()==original
        report['trial_pass'] = bool(report['trial_pass'] and report['original_latch_preserved'])
        report['trial_writer_death_brake_verified'] = report['trial_pass']
        out=Path.home()/f'city30_commissioning_writer_death_result_{time.time_ns()}.json'
        with out.open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
        print('REPORT:',out,flush=True);print(json.dumps(report,indent=2),flush=True)
    return 0 if report['trial_pass'] and report['pause_ack'] and report.get('writer_exitcode')==-signal.SIGKILL and report['original_latch_preserved'] and report['parked_restored'] else 1


def selftest():
    assert classify_ack(b'REMAPPED\n','REMAPPED')
    assert not classify_ack(b'\n','REMAPPED')
    assert not classify_ack(b'WRONG\n','REMAPPED')
    for raw in (b'', b'CANCEL\n'):
        try: classify_ack(raw,'REMAPPED')
        except RuntimeError: pass
        else: raise AssertionError('EOF or explicit cancellation accepted')
    print('ACK SELFTEST PASS: correct, blank, wrong, EOF, explicit cancel')
    assert PREPARE_TIMEOUT == GUI_TIMEOUT == 600 and MOTION_TIMEOUT == 15
    print('TIMING CONFIG: preparation 600s; active motion 15s; GUI transition 600s')
    def s(t,seq,speed,brake,x):return dict(t=t,seq=seq,speed=speed,brake=brake,pos=(x,0.,0.))
    t=Trace(s(1,1,.4,0,0),1.01,.76)
    t.add(s(1.02,1,0,1,0)); assert t.samples==0
    t.add(s(1.005,2,0,1,0)); assert t.samples==0
    t.add(s(1.10,3,.3,.95,.01)); assert t.brake_feedback==1.10
    t.add(s(1.2,4,.02,1,.02)); t.add(s(1.4,5,.1,1,.03)); assert t.stop_since is None
    t.add(s(1.5,6,.02,1,.04)); t.add(s(1.7,7,.01,1,.04)); assert t.final is None
    t.add(s(2.01,8,.01,1,.04)); r=t.report(); assert r['post_brake_samples']==6 and r['distance_from_last_prebrake_sample_m']==.04
    assert r['last_candidate_to_first_brake_ms']==250.0 and r['first_brake_to_feedback_ms']==90.0
    try:Trace(s(1,1,0,1,0),1.01,.76)
    except RuntimeError:pass
    else:raise AssertionError('stationary baseline accepted')
    t=Trace(s(1,1,.4,0,0),1.01,.76)
    for i in range(1,6):t.add(s(1.1+i*.2,i+1,0,0,0))
    try:t.report()
    except RuntimeError:pass
    else:raise AssertionError('missing brake feedback accepted')
    print('TRACE SELFTEST PASS: stale/duplicate samples, braking feedback, stop hold, distance, no-motion and no-brake rejection')
    print('NO ROS OR MORAI CONTACT; REAL TRIAL NOT RUN')
    return 0


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument('--self-test',action='store_true')
    g.add_argument('--confirmed-sim-only-handoff',action='store_true')
    p.add_argument('--proto',type=Path,default=Path.home()/'morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto')
    a=p.parse_args()
    if a.self_test: sys.exit(selftest())
    print('REQUIRES ONE LOCAL MORAI SIM ONLY, VISIBLY PAUSED, CLEAR STRAIGHT TEST SPACE, AND MANUAL PAUSE AVAILABLE.')
    print('Do not run with a physical vehicle. Start with original /ctrl_cmd connected and the original parked monitor healthy. No settings change until prompted.')
    print('Type MORAI SIM ONLY to acknowledge (CANCEL to exit): ',flush=True)
    end=time.monotonic()+GUI_TIMEOUT
    try:
        while time.monotonic()<end:
            if tty_ack('MORAI SIM ONLY',.2):break
        else:sys.exit('CANCELLED: acknowledgement timed out')
    except (OSError,RuntimeError,KeyboardInterrupt) as exc:
        sys.exit('CANCELLED: '+str(exc))
    sys.exit(run(a.proto))
