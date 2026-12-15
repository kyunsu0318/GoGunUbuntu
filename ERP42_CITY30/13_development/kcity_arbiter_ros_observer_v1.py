import time
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String, UInt64
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus
from tier4_control_msgs.msg import IsPaused
from autoware_adapi_v1_msgs.msg import MrmState, OperationModeState
from autoware_vehicle_msgs.msg import GearReport, ControlModeReport
from kcity_arbiter_dryrun_v1 import State, ArbiterDryRun

rclpy.init()
node = Node('kcity_arbiter_ros_observer_v1')
data = {}
subs = []

qos = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL
)

topics = [
    ('mrm', MrmState, '/system/fail_safe/mrm_state', 10),
    ('wd', String, '/morai/watchdog/status', 10),
    ('relay', UInt64, '/morai/guard_relay/heartbeat', 10),
    ('gate', IsPaused, '/control/vehicle_cmd_gate/is_paused', qos),
    ('op', OperationModeState, '/system/operation_mode/state', qos),
    ('ego', EgoVehicleStatus, '/ego_vehicle_status', 10),
    ('gear', GearReport, '/vehicle/status/gear_status', 10),
    ('v5', ControlModeReport, '/vehicle/status/control_mode', 10),
    ('candidate', CtrlCmd, '/morai/v5/candidate_ctrl_cmd', 10)
]

def receive(name, msg):
    data[name] = (msg, time.monotonic())

for name, typ, topic, profile in topics:
    subs.append(node.create_subscription(
        typ, topic,
        lambda msg, k=name: receive(k, msg),
        profile
    ))

def fresh(name, limit):
    return (
        name in data
        and time.monotonic() - data[name][1] < limit
    )

def get(name):
    return data[name][0] if name in data else None

def recent_stamp(msg):
    if msg is None:
        return False
    stamp = msg.stamp
    t = stamp.sec + stamp.nanosec / 1e9
    return 0 <= time.time() - t < 2.0

def finite(values):
    try:
        return all(math.isfinite(float(v)) for v in values)
    except (TypeError, ValueError, OverflowError):
        return False

def evaluate():
    m = get('mrm')
    w = get('wd')
    g = get('gate')
    o = get('op')
    e = get('ego')
    gear = get('gear')
    v = get('v5')
    c = get('candidate')

    candidate_ok = False
    if c is not None and fresh('candidate', 0.5):
        values = [
            c.velocity, c.accel, c.brake,
            c.front_steer, c.rear_steer, c.acceleration
        ]
        candidate_ok = (
            finite(values)
            and 0 <= c.velocity <= 1
            and 0 <= c.accel <= 1
            and 0 <= c.brake <= 1
            and abs(c.front_steer) <= 1
            and abs(c.rear_steer) <= 1
            and (
                (c.longl_cmd_type == 1 and
                 c.velocity == 0 and c.accel == 0 and c.brake > 0)
                or
                (c.longl_cmd_type == 2 and
                 c.velocity > 0 and c.brake == 0)
            )
        )

    vehicle_ok = False
    if e is not None and gear is not None and v is not None:
        velocity = [e.velocity.x, e.velocity.y, e.velocity.z]
        vehicle_ok = (
            fresh('ego', 0.5)
            and fresh('gear', 1.0)
            and fresh('v5', 0.7)
            and gear.report == GearReport.DRIVE
            and v.mode == ControlModeReport.AUTONOMOUS
            and finite(velocity)
            and math.sqrt(sum(float(x)**2 for x in velocity))*3.6 <= 1.5
        )

    return {
        'mrm_ok': (
            fresh('mrm', 1.0) and m.state == MrmState.NORMAL
            and m.behavior == MrmState.NONE
            and node.count_publishers('/system/fail_safe/mrm_state') == 1
        ),
        'watchdog_ok': (
            fresh('wd', 0.6) and w.data == 'ALIVE'
            and node.count_publishers('/morai/watchdog/status') == 1
        ),
        'relay_ok': (
            fresh('relay', 0.6)
            and node.count_publishers('/morai/guard_relay/heartbeat') == 1
        ),
        'gate_ok': (
            g is not None and g.data is False and recent_stamp(g)
        ),
        'operation_ok': (
            o is not None and recent_stamp(o)
            and o.mode == OperationModeState.AUTONOMOUS
            and o.is_autoware_control_enabled
            and not o.is_in_transition
        ),
        'vehicle_ok': vehicle_ok,
        'candidate_ok': candidate_ok,
        'owner_ok': node.count_publishers('/ctrl_cmd') == 0
    }

arb = ArbiterDryRun()
last_state = None
end = time.monotonic() + 8.0

print('===== LIVE DRY-RUN OBSERVER =====', flush=True)
print('OUTPUT DISABLED | NO CTRL PUBLISHER', flush=True)

try:
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
        checks = evaluate()
        state_key = tuple(checks.items())

        if state_key != last_state:
            blocked = [k for k, ok in checks.items() if not ok]
            result = arb.decide(State(**checks))

            print('BLOCK_REASON:', ', '.join(blocked) or 'NONE',
                  flush=True)
            print('POLICY:', result, '| LATCHED:', arb.latched,
                  flush=True)
            last_state = state_key

    print('FINAL_CTRL_PUBLISHERS:',
          node.count_publishers('/ctrl_cmd'))
    print('OBSERVER COMPLETE | NO ACTUATION')
finally:
    node.destroy_node()
    rclpy.shutdown()
