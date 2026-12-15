import sys
import time
import math
import rclpy

from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, DurabilityPolicy
)
from tier4_planning_msgs.msg import LateralOffset
from rosidl_runtime_py.utilities import get_message

OFFSET = float(sys.argv[1])
assert abs(OFFSET) <= 0.47

rclpy.init()
node = rclpy.create_node("erp42_side_shift_probe")

base = (
    "/planning/scenario_planning/lane_driving/"
    "behavior_planning/"
)

request_topic = (
    base + "behavior_path_planner/input/lateral_offset"
)

topics = {
    "ego": "/ego_vehicle_status",
    "mode": "/api/operation_mode/state",
    "behavior": base + "path_with_lane_id",
    "trajectory": "/planning/trajectory",
    "candidate": "/planning/path_candidate/side_shift"
}

data = {}
received = {}
subs = []

def spin(sec):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

def callback(msg, key):
    data[key] = msg
    received[key] = time.monotonic()

spin(2)

types = dict(node.get_topic_names_and_types())

for key, topic in topics.items():
    eps = node.get_publishers_info_by_topic(topic)

    if topic in types and eps:
        subs.append(node.create_subscription(
            get_message(types[topic][0]),
            topic,
            lambda m, k=key: callback(m,k),
            eps[0].qos_profile
        ))

spin(3)

def safety_check():
    e = data["ego"]
    m = data["mode"]
    v = e.velocity

    assert time.monotonic()-received["ego"] < 0.5
    assert m.mode == 1
    assert not m.is_in_transition
    assert math.hypot(v.x,v.y) < 0.05
    assert e.brake >= 0.9

safety_check()

e = data["ego"]
x0, y0 = e.position.x, e.position.y
h = math.radians(e.heading)

def local(p):
    dx,dy = p.x-x0,p.y-y0
    return (
        dx*math.cos(h)+dy*math.sin(h),
        -dx*math.sin(h)+dy*math.cos(h)
    )

distances = [0.5,1,2,3,5,7,9]

def snapshot(key):
    msg = data.get(key)

    if msg is None or not msg.points:
        return {}

    if time.monotonic()-received[key] > 1.0:
        return {}

    if msg.header.frame_id.lstrip("/") != "map":
        return {}

    pts = [
        local(
            (p.point.pose if hasattr(p,"point")
             else p.pose).position
        )
        for p in msg.points
    ]

    result = {}

    for s in distances:
        values = []

        for (a,b),(c,d) in zip(pts,pts[1:]):
            if abs(c-a)>1e-8 and min(a,c)<=s<=max(a,c):
                values.append(b+(d-b)*(s-a)/(c-a))

        if values and max(values)-min(values)<0.05:
            result[s] = sum(values)/len(values)

    return result

keys = ["behavior","trajectory","candidate"]

before = {k:snapshot(k) for k in keys}

assert before["behavior"]
assert before["trajectory"]

print("===== BEFORE SIDE SHIFT =====")

for k in keys:
    print(k, before[k])

eps = node.get_subscriptions_info_by_topic(request_topic)

assert eps, "No lateral offset subscriber"

durability = DurabilityPolicy.TRANSIENT_LOCAL if any(
    ep.qos_profile.durability ==
    DurabilityPolicy.TRANSIENT_LOCAL
    for ep in eps
) else DurabilityPolicy.VOLATILE

pub = node.create_publisher(
    LateralOffset,
    request_topic,
    QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=durability
    )
)

spin(1)

assert pub.get_subscription_count() >= 1
safety_check()

msg = LateralOffset()
msg.stamp = node.get_clock().now().to_msg()
msg.lateral_offset = OFFSET

print("===== SIDE SHIFT REQUEST =====")
print("LATERAL OFFSET:", OFFSET)
pub.publish(msg)

for _ in range(10):
    spin(0.5)
    safety_check()

after = {k:snapshot(k) for k in keys}

print("===== AFTER SIDE SHIFT =====")

for k in keys:
    print("\nPATH:",k)

    for s in distances:
        if s not in after[k]:
            continue

        b = before[k].get(s)
        a = after[k][s]

        if b is None:
            print(f"{s}m AFTER={a:+.4f}")
        else:
            print(
                f"{s}m BEFORE={b:+.4f} "
                f"AFTER={a:+.4f} "
                f"SHIFT={a-b:+.4f}m"
            )

print("\nPOSITIVE SHIFT = LEFT")

print("FINAL BRAKE:", data["ego"].brake)
print("FINAL MODE:", data["mode"].mode)
print("===== DONE =====")

node.destroy_node()
rclpy.shutdown()
