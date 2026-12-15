#!/usr/bin/env python3
"""MORAI-only low-speed input-loss/brake trial. Separate test host/VM only.
Never operates the project topics, domain, port, or latch. No automatic Resume.
Run --self-test without ROS, or --isolated-simulator-only with a dedicated SIM.
This is not a production driving release or a relay-death brake proof.
"""
import argparse
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import sys
import time

DOMAIN = '92'
CMD = '/city30_brake_lab/ctrl_cmd'
EGO = '/city30_brake_lab/ego_status'
NODE = 'city30_isolated_brake_writer'
TARGET = 0.5  # km/h; intentionally retain legacy 1 km/h command limit
MAX_SPEED = 1.0
STALE = .25
STOP_SPEED = .05
FEEDBACK_AGE = .5
PAUSE_PORT = 7790
FORBIDDEN = {'/ctrl_cmd', '/ego_vehicle_status', '/morai/v5/candidate_ctrl_cmd',
             '/morai/city30/validated_final_cmd', '/vehicle/status/gear_status',
             '/system/operation_mode/state', '/morai/kcity/independent_stop_request'}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def check_environment():
    require(os.environ.get('ROS_DOMAIN_ID') == DOMAIN, 'isolated ROS domain 92 required')
    require(os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'localhost-only required')
    require(not os.environ.get('CYCLONEDDS_URI'), 'custom DDS config not permitted')
    require(not os.environ.get('ROS_DISCOVERY_SERVER'), 'external discovery not permitted')
    require(not os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'), 'custom DDS profiles not permitted')
    require(not os.environ.get('FASTDDS_DEFAULT_PROFILES_FILE'), 'custom DDS profiles not permitted')
    require(not (Path.home() / 'morai_ws/state/kcity_independent_stop_latch_v1.json').exists(),
            'production latch found: do not run on project account/host')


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
        check_environment()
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
            names = {name for name, _ in n.get_topic_names_and_types()}
            require(not names.intersection(FORBIDDEN), 'production topic in lab graph')
            s = n.get_subscriptions_info_by_topic(CMD)
            p = n.get_publishers_info_by_topic(EGO)
            w = n.get_publishers_info_by_topic(CMD)
            sim = (len(s) == len(p) == 1 and s[0].node_name.lower() == 'moraisimnode'
                   and p[0].node_name == s[0].node_name and p[0].node_namespace == s[0].node_namespace)
            mine = (len(w) == 1 and w[0].node_name == NODE and w[0].node_namespace == '/')
            return sim and (mine if expect_owner else not w)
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
        ready_at = None
        while not stop.is_set() and time.monotonic()-started < 18:
            rclpy.spin_once(n, timeout_sec=.015)
            now = time.monotonic()
            require(own(), 'lab graph changed')
            require(last is not None and now-last['t'] < FEEDBACK_AGE, 'ego feedback stale')
            require(last['speed'] <= MAX_SPEED, 'actual speed exceeds lab limit')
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
                    require(now-ready_at < 2, 'candidate producer did not start')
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
    check_environment()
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
    report = {'scope':'isolated MORAI simulator only','target_kmh':TARGET,'command_topic':CMD,
              'ego_topic':EGO,'domain':DOMAIN,'pause_port':PAUSE_PORT,'relay_death_brake_verified':False,
              'production_drive_authorized':False,'trial_pass':False,'pause_ack':False}
    result = None
    try:
        proc.start(); child.close()
        print('ISOLATED TRIAL STARTED: observe test simulator, manual Pause on unexpected motion', flush=True)
        start = time.monotonic(); last_hb=start; send_at=0.; ready=False; cut=False; drive_started=None
        while time.monotonic()-start < 30:
            if parent.poll(.02):
                m = parent.recv()
                if m['kind']=='fault': raise RuntimeError(m['reason'])
                if m['kind']=='result':
                    result=m['result']; break
                last_hb=time.monotonic()
                if m['state']=='READY': ready=True
                if m['state']=='DRIVE' and drive_started is None: drive_started=time.monotonic()
                if m['state']=='DRIVE' and m['speed'] is not None and m['speed']>=.25 and not cut:
                    cut=True
                    print('MOVING BASELINE:', round(m['speed'],4), 'km/h | STOPPING REAL CANDIDATE STREAM', flush=True)
            now=time.monotonic()
            require(proc.is_alive() and now-last_hb < 1.5, 'writer process/heartbeat lost')
            require(drive_started is None or cut or now-drive_started < 6, 'vehicle did not move; do not increase throttle')
            if ready and not cut and now-send_at >= .05:
                parent.send(dict(kind='candidate',t=now)); send_at=now
        require(result is not None, 'no brake evidence result')
        report['measurements']=result
        report['trial_pass']=True
        print('MOVING INPUT-LOSS BRAKE: PASS', json.dumps(result), flush=True)
    except BaseException as e:
        report['fault']=repr(e)
        print('TRIAL FAILED:', repr(e), flush=True)
    finally:
        # Independent parent uses only the isolated simulator's explicitly assigned port.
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
        out=Path.home()/f'city30_isolated_brake_result_{time.time_ns()}.json'
        with out.open('x') as f: json.dump(report,f,indent=2,allow_nan=False)
        print('REPORT:',out,flush=True)
        print('VISUALLY VERIFY PAUSE; MANUALLY PAUSE IF NOT PAUSED',flush=True)
        print(json.dumps(report,indent=2),flush=True)
    return 0 if report['trial_pass'] and report['pause_ack'] and report.get('writer_exitcode')==0 else 1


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
    g.add_argument('--isolated-simulator-only',action='store_true')
    p.add_argument('--proto',type=Path,default=Path.home()/'morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto')
    a=p.parse_args()
    sys.exit(selftest() if a.self_test else run(a.proto))
