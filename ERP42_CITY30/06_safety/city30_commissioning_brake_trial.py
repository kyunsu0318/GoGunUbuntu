#!/usr/bin/env python3
"""Same-instance MORAI-only commissioning trial; separate command topic.
No writes to project /ctrl_cmd, latch, session, or Autoware state.
Operator must visibly pause, confirm SIM only, and remap the simulator command
subscriber to the trial topic; existing parked monitor remains in force.
Never automatically resumes. Not a normal drive release or relay-death proof.
"""
import argparse
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import sys
import time

DOMAIN = '0'
CMD = '/city30_commissioning/ctrl_cmd'
EGO = '/ego_vehicle_status'
NODE = 'city30_commissioning_brake_writer'
TARGET = 0.5  # km/h; intentionally retain legacy 1 km/h command limit
MAX_SPEED = 1.0
STALE = .25
STOP_SPEED = .05
FEEDBACK_AGE = .5
PAUSE_PORT = 7789



def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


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
    return dict(t=time.monotonic(), seq=seq, speed=speed, brake=brake, pos=position)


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
    ctx = None
    own = None
    state = 'DISCOVERY'
    last = None
    seq = 0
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
            require(pub is not None and own(), 'exclusive lab writer lost')
            m = CtrlCmd()
            m.header.stamp = n.get_clock().now().to_msg()
            m.longl_cmd_type = 2 if drive else 1
            m.velocity = TARGET if drive else 0.
            m.brake = 0. if drive else 1.
            m.accel = m.acceleration = m.front_steer = m.rear_steer = 0.
            pub.publish(m)
        def beat(extra=None):
            pipe.send(dict(kind='heartbeat', state=state, speed=None if last is None else last['speed'], extra=extra))
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline and not stop.is_set():
            rclpy.spin_once(n, timeout_sec=.05)
            if graph(False) and last and time.monotonic()-last['t'] < FEEDBACK_AGE:
                require(last['speed'] <= STOP_SPEED, 'lab vehicle must start stationary')
                break
            beat()
        else:
            raise RuntimeError('lab endpoints or fresh ego feedback missing')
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
        while not stop.is_set() and time.monotonic()-started < 35:
            rclpy.spin_once(n, timeout_sec=.015)
            now = time.monotonic()
            require(own(), 'lab graph changed')
            require(last is not None and now-last['t'] < FEEDBACK_AGE, 'ego feedback stale')
            require(last['speed'] <= MAX_SPEED, 'actual speed exceeds trial limit')
            require(math.dist(origin, last['pos']) <= 1.0, 'trial displacement exceeds 1 metre')
            while pipe.poll():
                message = pipe.recv()
                if message.get('kind') == 'candidate' and state in ('READY','DRIVE'):
                    sent = float(message['t'])
                    require(0 <= now-sent < STALE, 'candidate already stale')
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
                    require(now-ready_at < 20, 'candidate producer did not start')
                else:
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
        if ctx is not None: ctx.try_shutdown()
        pipe.close()


def run(proto):
    latch, original = check_environment()
    require(proto.is_dir(), 'official gRPC proto directory missing')
    sys.path.insert(0, str(proto))
    import grpc
    from morai.common import enum_pb2, type_pb2, result_pb2
    channel = grpc.insecure_channel(f'127.0.0.1:{PAUSE_PORT}')
    pause = channel.unary_unary('/morai_sim_api.simulation.Simulation/Pause',
                                request_serializer=type_pb2.Empty.SerializeToString,
                                response_deserializer=result_pb2.Result.FromString)
    grpc.channel_ready_future(channel).result(timeout=2)
    ctx = mp.get_context('spawn')
    parent, child = ctx.Pipe()
    stop = ctx.Event()
    proc = ctx.Process(target=writer, args=(child,stop), name='isolated_brake_writer')
    report = {'scope':'same-instance MORAI commissioning, separate command topic only','target_kmh':TARGET,'command_topic':CMD,
              'ego_topic':EGO,'domain':DOMAIN,'pause_port':PAUSE_PORT,'relay_death_brake_verified':False,
              'production_drive_authorized':False,'trial_pass':False,'pause_ack':False,'original_latch_preserved':False}
    result = None
    try:
        proc.start(); child.close()
        print('ISOLATED TRIAL STARTED: observe test simulator, manual Pause on unexpected motion', flush=True)
        start = time.monotonic(); last_hb=start; send_at=0.; ready=False; cut=False; drive_started=None; ready_at=None
        while time.monotonic()-start < 45:
            if parent.poll(.02):
                m = parent.recv()
                if m['kind']=='fault': raise RuntimeError(m['reason'])
                if m['kind']=='result':
                    result=m['result']; break
                last_hb=time.monotonic()
                if m['state']=='READY' and not ready:
                    ready=True; ready_at=time.monotonic()
                    print('BRAKE CONFIRMED. IF CLEAR, MANUALLY RESUME MORAI NOW. NO AUTO RESUME. TRIAL STARTS IN 5 S.',flush=True)
                if m['state']=='DRIVE' and drive_started is None: drive_started=time.monotonic()
                if m['state']=='DRIVE' and m['speed'] is not None and m['speed']>=.25 and not cut:
                    cut=True
                    print('MOVING BASELINE:', round(m['speed'],4), 'km/h | STOPPING REAL CANDIDATE STREAM', flush=True)
            now=time.monotonic()
            require(proc.is_alive() and now-last_hb < 1.5, 'writer process/heartbeat lost')
            require(drive_started is None or cut or now-drive_started < 6, 'vehicle did not move; do not increase throttle')
            require(latch.read_bytes() == original, 'project latch changed')
            if ready and now-ready_at >= 5 and not cut and now-send_at >= .05:
                parent.send(dict(kind='candidate',t=now)); send_at=now
        require(result is not None, 'no brake evidence result')
        report['measurements']=result
        report['trial_pass']=True
        print('MOVING INPUT-LOSS BRAKE: PASS', json.dumps(result), flush=True)
    except BaseException as e:
        report['fault']=repr(e)
        print('TRIAL FAILED:', repr(e), flush=True)
    finally:
        # Independent parent requests Pause from the local MORAI simulator.
        try:
            t=time.monotonic(); reply=pause(type_pb2.Empty(),timeout=1.5)
            report['pause_ack']=reply.status==enum_pb2.STATUS_CODE_SUCCESS
            report['pause_rpc_ms']=round((time.monotonic()-t)*1000,3)
        except BaseException as e:
            report['pause_error']=repr(e)
        stop.set()
        if proc.pid is not None:
            proc.join(timeout=3)
            if proc.is_alive():
                proc.terminate(); proc.join(timeout=1)
            report['writer_exitcode']=proc.exitcode
        parent.close(); channel.close()
        report['original_latch_preserved'] = latch.is_file() and latch.read_bytes() == original
        out=Path.home()/f'city30_commissioning_brake_result_{time.time_ns()}.json'
        with out.open('x') as f: json.dump(report,f,indent=2,allow_nan=False)
        print('REPORT:',out,flush=True)
        print('VISUALLY VERIFY PAUSE; MANUALLY PAUSE IF NOT PAUSED',flush=True)
        print(json.dumps(report,indent=2),flush=True)
    return 0 if report['trial_pass'] and report['pause_ack'] and report.get('writer_exitcode')==0 and report['original_latch_preserved'] else 1


def selftest():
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
    g.add_argument('--confirmed-sim-only-remapped',action='store_true')
    p.add_argument('--proto',type=Path,default=Path.home()/'morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto')
    a=p.parse_args()
    if a.self_test: sys.exit(selftest())
    print('REQUIRES ONE LOCAL MORAI SIM ONLY, VISIBLY PAUSED, CLEAR STRAIGHT TEST SPACE, AND MANUAL PAUSE AVAILABLE.')
    print('Do not run with a physical vehicle. Project /ctrl_cmd must not be connected to MORAI during this trial.')
    if input('Type MORAI SIM ONLY to acknowledge: ').strip() != 'MORAI SIM ONLY': sys.exit('CANCELLED')
    sys.exit(run(a.proto))
