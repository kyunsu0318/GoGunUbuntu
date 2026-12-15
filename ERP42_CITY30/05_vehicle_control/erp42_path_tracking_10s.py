import math
import time
import rclpy

from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from autoware_adapi_v1_msgs.msg import MotionState
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, AcceptStart

rclpy.init()
node = rclpy.create_node('erp42_steering_verify')

data, received, subs = {}, {}, []

def callback(msg, key):
    data[key] = msg
    received[key] = time.monotonic()

def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

topics = {
    'motion': '/api/motion/state',
    'ego': '/ego_vehicle_status',
    'auto': '/control/command/control_cmd',
    'morai': '/ctrl_cmd',
    'feedback': '/vehicle/status/steering_status'
}

def call(name, srv):
    client = node.create_client(srv, name)
    if not client.wait_for_service(timeout_sec=2):
        raise RuntimeError(name + ': unavailable')
    future = client.call_async(srv.Request())
    rclpy.spin_until_future_complete(
        node, future, timeout_sec=3)
    if not future.done():
        raise RuntimeError(name + ': timeout')
    result = future.result()
    print(name, result.status, flush=True)
    return result.status.success

def safe(require_output=False):
    keys = ['ego', 'auto']
    if require_output:
        keys += ['morai', 'feedback']

    for key in keys:
        if time.monotonic() - received.get(key, 0) > 1:
            raise RuntimeError(key + ': missing/stale')

    e = data['ego']

    if min(e.distance_left_lane_boundary,
           e.distance_right_lane_boundary) < 0.8:
        raise RuntimeError('LANE SAFETY STOP')

    if math.hypot(e.velocity.x,
                  e.velocity.y) > 1.5 / 3.6:
        raise RuntimeError('SPEED SAFETY STOP')

    if 'morai' in data:
        if abs(data['morai'].velocity) > 1.05:
            raise RuntimeError('COMMAND SPEED LIMIT')

try:
    deadline = time.monotonic() + 6

    while time.monotonic() < deadline:
        spin(0.2)
        types = dict(node.get_topic_names_and_types())
        if all(t in types for t in topics.values()):
            break

    for key, topic in topics.items():
        if topic not in types:
            raise RuntimeError(topic + ': not found')

        qos = qos_profile_sensor_data

        if key == 'motion':
            deadline_pub = time.monotonic() + 10
            endpoints = []

            while time.monotonic() < deadline_pub:
                endpoints = node.get_publishers_info_by_topic(topic)
                if endpoints:
                    break
                spin(0.2)

            if not endpoints:
                raise RuntimeError('Motion publisher unavailable after discovery')

            qos = endpoints[0].qos_profile
            print('MOTION QoS:', qos)

        subs.append(node.create_subscription(
            get_message(types[topic][0]),
            topic,
            lambda msg, k=key: callback(msg, k),
            qos
        ))

    diag_topics = {
        'mode': '/api/operation_mode/state',
        'route': '/api/routing/state',
        'start_request': '/control/vehicle_cmd_gate/is_start_requested',
        'paused': '/control/vehicle_cmd_gate/is_paused',
        'follower': '/control/trajectory_follower/control_cmd',
        'trajectory': '/planning/trajectory'
    }

    current_types = dict(node.get_topic_names_and_types())

    for key, topic in diag_topics.items():
        if topic not in current_types:
            print('DIAG TOPIC NOT FOUND:', topic)
            continue

        endpoints = node.get_publishers_info_by_topic(topic)
        qos = endpoints[0].qos_profile if endpoints else qos_profile_sensor_data

        subs.append(node.create_subscription(
            get_message(current_types[topic][0]),
            topic,
            lambda msg, k=key: callback(msg, k),
            qos
        ))

    spin(3)
    safe()

    if 'motion' not in data:
        raise RuntimeError('Motion state not received')

    print('INITIAL MOTION:', data['motion'].state)

    e = data['ego']
    if math.hypot(e.velocity.x, e.velocity.y) > 0.02:
        raise RuntimeError('Vehicle not stopped')

    h0 = e.heading
    cte0 = e.cross_track_error
    x0, y0 = e.position.x, e.position.y

    print('===== AUTONOMOUS =====')

    if not call(
        '/api/operation_mode/change_to_autonomous',
        ChangeOperationMode
    ):
        raise RuntimeError('Autonomous rejected')

    accepted = False
    next_diag = 0
    deadline = time.monotonic() + 5

    while time.monotonic() < deadline:
        spin(0.05)
        safe()

        state = data['motion'].state

        now = time.monotonic()

        if now >= next_diag:
            next_diag = now + 1

            print('MOTION:', state, flush=True)

            for key in ('mode', 'route', 'start_request', 'paused'):
                print(key.upper(), data.get(key, 'N/A'))

            for key in ('auto', 'follower'):
                msg = data.get(key)
                if msg is not None:
                    print(key.upper(),
                          'velocity=', msg.longitudinal.velocity,
                          'acceleration=', msg.longitudinal.acceleration)

            traj = data.get('trajectory')
            if traj is not None and traj.points:
                e = data['ego']
                nearest = min(
                    range(len(traj.points)),
                    key=lambda i: math.hypot(
                        traj.points[i].pose.position.x-e.position.x,
                        traj.points[i].pose.position.y-e.position.y
                    )
                )

                print('TRAJECTORY SPEEDS:', [
                    round(q.longitudinal_velocity_mps, 3)
                    for q in traj.points[nearest:nearest+10]
                ])

        if state == MotionState.MOVING:
            break

        if state == MotionState.STARTING and not accepted:
            accepted = call(
                '/api/motion/accept_start', AcceptStart)

    else:
        raise RuntimeError('MOVING timeout')

    print('===== STEERING TEST =====')

    start = time.monotonic()
    next_print = 0

    while time.monotonic() - start < 10:
        spin(0.05)
        elapsed = time.monotonic() - start

        safe(require_output=(elapsed > 1))

        if 'morai' not in data or 'feedback' not in data:
            continue

        e = data['ego']
        a = data['auto']
        m = data['morai']
        f = data['feedback']

        delta = (e.heading - h0 + 180) % 360 - 180

        if elapsed >= next_print:
            print(
                f't={elapsed:.1f}s '
                f'auto={math.degrees(a.lateral.steering_tire_angle):.3f} '
                f'cmd={m.front_steer:.4f} '
                f'actual={e.front_steer_angle:.3f} '
                f'feedback={math.degrees(f.steering_tire_angle):.3f} '
                f'heading_delta={delta:.3f} '
                f'cte={e.cross_track_error:.3f}',
                flush=True
            )
            next_print += 0.5

        if abs(e.cross_track_error - cte0) > 0.4:
            raise RuntimeError('CTE SAFETY STOP')

        if abs(delta) > 5:
            raise RuntimeError('HEADING SAFETY STOP')

    e = data['ego']

    print('===== RESULT =====')
    print('CTE BEFORE:', cte0)
    print('CTE AFTER:', e.cross_track_error)
    print('DISTANCE:', math.hypot(
        e.position.x-x0, e.position.y-y0))

except Exception as exc:
    print('TEST ENDED:', exc)
    raise

finally:
    print('===== STOP =====')

    try:
        if call('/api/operation_mode/change_to_stop',
                ChangeOperationMode):
            spin(2)
            if 'ego' in data:
                e = data['ego']
                print('FINAL SPEED:', math.hypot(
                    e.velocity.x, e.velocity.y))
        else:
            print('MANUAL STOP REQUIRED')
    except Exception as exc:
        print('MANUAL STOP REQUIRED:', exc)

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

    print('===== DONE =====')
