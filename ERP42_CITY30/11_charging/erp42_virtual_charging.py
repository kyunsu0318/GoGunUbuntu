import math
import time
import json
import argparse

import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rosidl_runtime_py.utilities import get_message
from rclpy.qos import QoSProfile, DurabilityPolicy

parser = argparse.ArgumentParser()
parser.add_argument("--demo", action="store_true")
args = parser.parse_args()

# Temporary virtual charging pad.
PAD_X = 34.457977294921875
PAD_Y = 1137.2198486328125
PAD_RADIUS = 0.15

INITIAL_SOC = 30.0
TARGET_SOC = 80.0
CHARGE_RATE = 5.0

rclpy.init(args=[])
n = rclpy.create_node("erp42_virtual_charging")

data = {}
received = {}
subs = []

soc = INITIAL_SOC
state = "IDLE"
reason = ""
safe_since = None
last_tick = time.monotonic()
last_report = 0.0

prefix = "/erp42/virtual_charging"

pub = n.create_publisher(
    String,
    prefix + "/state",
    QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL
    )
)

def callback(msg, key):
    data[key] = msg
    received[key] = time.monotonic()

def safety_check():
    if not all(k in data for k in [
        "ego", "route", "motion", "mode"
    ]):
        return False, "WAITING_FOR_DATA"

    e = data["ego"]
    m = data["mode"]

    if time.monotonic()-received["ego"] > 0.5:
        return False, "STALE_EGO"

    values = [
        e.position.x, e.position.y,
        e.velocity.x, e.velocity.y,
        e.brake
    ]

    if not all(math.isfinite(v) for v in values):
        return False, "INVALID_VEHICLE_DATA"

    if data["route"].state != 3:
        return False, "NOT_ARRIVED"

    if data["motion"].state != 1:
        return False, "NOT_STOPPED"

    if m.mode != 1 or m.is_in_transition:
        return False, "NOT_STOP_MODE"

    if math.hypot(e.velocity.x,e.velocity.y) >= 0.02:
        return False, "VEHICLE_MOVING"

    if e.brake < 0.9:
        return False, "BRAKE_NOT_APPLIED"

    distance = math.hypot(
        e.position.x-PAD_X,
        e.position.y-PAD_Y
    )

    if distance > PAD_RADIUS:
        return False, "OUTSIDE_VIRTUAL_PAD"

    return True, "READY"

def begin():
    global state, reason, last_tick

    ok, why = safety_check()

    if not ok:
        return False, why

    if safe_since is None or time.monotonic()-safe_since < 2:
        return False, "WAITING_FOR_STABLE_STOP"

    if state == "CHARGING":
        return False, "ALREADY_CHARGING"

    if soc >= TARGET_SOC:
        return False, "TARGET_SOC_REACHED"

    state = "CHARGING"
    reason = ""
    last_tick = time.monotonic()

    print("===== VIRTUAL CHARGING START =====")

    return True, "CHARGING_STARTED"

def start_service(req,res):
    res.success,res.message = begin()
    return res

def cancel_service(req,res):
    global state, reason

    if state == "CHARGING":
        state = "ABORTED"
        reason = "USER_CANCELLED"
        res.success = True
        res.message = "CHARGING_CANCELLED"
    else:
        res.success = False
        res.message = "NOT_CHARGING"

    return res

start_srv = n.create_service(
    Trigger,
    prefix + "/start",
    start_service
)

cancel_srv = n.create_service(
    Trigger,
    prefix + "/cancel",
    cancel_service
)

try:
    end = time.monotonic()+3

    while time.monotonic()<end:
        rclpy.spin_once(n,timeout_sec=0.05)

    types = dict(n.get_topic_names_and_types())

    topics = {
        "ego":"/ego_vehicle_status",
        "route":"/api/routing/state",
        "motion":"/api/motion/state",
        "mode":"/api/operation_mode/state"
    }

    for key,topic in topics.items():

        eps = n.get_publishers_info_by_topic(topic)

        if len(eps)!=1:
            raise RuntimeError(
                "PUBLISHER ERROR: "+topic
            )

        subs.append(n.create_subscription(
            get_message(types[topic][0]),
            topic,
            lambda msg,k=key:callback(msg,k),
            eps[0].qos_profile
        ))

    print("===== VIRTUAL CHARGING MODULE READY =====")
    print("INITIAL SOC:",INITIAL_SOC)
    print("TARGET SOC:",TARGET_SOC)
    print("MODE: SIMULATION ONLY")

    deadline = time.monotonic()+25

    while rclpy.ok():

        rclpy.spin_once(n,timeout_sec=0.05)

        now = time.monotonic()
        ok,why = safety_check()

        if ok:
            if safe_since is None:
                safe_since = now
        else:
            safe_since = None

        if args.demo and state=="IDLE":
            if ok and now-safe_since>=2:
                begin()

        if state=="CHARGING":

            if not ok:
                state = "ABORTED"
                reason = why
                print("CHARGING ABORTED:",reason)

            else:
                dt = min(
                    max(0,now-last_tick),
                    0.2
                )

                soc = min(
                    TARGET_SOC,
                    soc + CHARGE_RATE*dt
                )

                if soc>=TARGET_SOC:
                    state = "COMPLETED"

        last_tick = now

        payload = {
            "simulated":True,
            "state":state,
            "soc_percent":round(soc,2),
            "target_percent":TARGET_SOC,
            "vehicle_safe":ok,
            "safety_status":why,
            "reason":reason
        }

        if now-last_report>=1 or state=="COMPLETED":

            msg = String()
            msg.data = json.dumps(payload)
            pub.publish(msg)

            print(
                "STATE=",state,
                "SOC=",round(soc,2),
                "SAFETY=",why,
                flush=True
            )

            last_report = now

        if args.demo:

            if state=="COMPLETED":
                print("===== VIRTUAL CHARGING PASS =====")
                break

            if state=="ABORTED":
                raise RuntimeError(reason)

            if now>=deadline:
                raise RuntimeError(
                    "DEMO TIMEOUT: "+why
                )

finally:
    n.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
