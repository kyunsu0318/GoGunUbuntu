import math
import time
import rclpy
import xml.etree.ElementTree as ET

from pathlib import Path
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union
from rosidl_runtime_py.utilities import get_message, get_service

GX = 34.631935119628906
GY = 1137.649169921875

rclpy.init()
n = rclpy.create_node("erp42_arrival_test")

data = {}
received = {}
subs = []
clients = {}
armed = False
lost = None
recent_diag = {}

def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)

def cb(msg, key):
    global lost

    now = time.monotonic()
    previous = received.get(key)

    if armed and key == "availability":
        if (
            not msg.autonomous
            or not msg.emergency_stop
            or (previous is not None and now-previous >= 0.5)
        ):
            lost = (
                bool(msg.autonomous),
                bool(msg.emergency_stop),
                now-previous if previous else None
            )

    data[key] = msg
    received[key] = now

def diagnostic_cb(msg):
    now = time.monotonic()

    for status in msg.status:
        level = status.level

        if isinstance(level,bytes):
            level = int.from_bytes(level,"little")

        if level != 0:
            recent_diag[status.name] = (
                now,level,status.message,
                [(v.key,v.value) for v in status.values]
            )

def spin():
    rclpy.spin_once(n, timeout_sec=0.05)

def speed():
    e = data["ego"]
    return math.hypot(e.velocity.x, e.velocity.y)

def distance():
    e = data["ego"]
    return math.hypot(e.position.x-GX, e.position.y-GY)

# Preserve the previous map clearance guard.
path = Path.home() / (
    "autoware_data/maps/"
    "KCity_START_EXTEND_TEST_DIVIDED_20M/"
    "lanelet2_map_erp42_centerline_v2_1797087111765655325.osm"
)

root = ET.parse(path).getroot()

nodes = {
    x.attrib["id"]: {
        t.attrib["k"]:t.attrib["v"]
        for t in x.findall("tag")
    }
    for x in root.findall("node")
}

ways = {
    w.attrib["id"]:[
        p.attrib["ref"] for p in w.findall("nd")
    ]
    for w in root.findall("way")
}

polys = []

for rid in ["1001909", "1001912"]:
    rel = root.find(f"relation[@id='{rid}']")

    def boundary(role):
        member = rel.find(f"member[@role='{role}']")
        return [
            (
                float(nodes[i]["local_x"]),
                float(nodes[i]["local_y"])
            )
            for i in ways[member.attrib["ref"]]
        ]

    left = boundary("left")
    right = boundary("right")

    if math.dist(left[0],right[0]) > math.dist(left[0],right[-1]):
        right.reverse()

    poly = Polygon(left + right[::-1])
    require(poly.is_valid, "INVALID MAP POLYGON")
    polys.append(poly)

road = unary_union(polys)

def tracking():
    e = data["ego"]
    tr = data["trajectory"]

    require(tr.header.frame_id == "map", "INVALID FRAME")
    require(len(tr.points) >= 2, "EMPTY TRAJECTORY")

    end = tr.points[-1].pose.position

    require(
        math.hypot(end.x-GX,end.y-GY) < 0.30,
        "TRAJECTORY GOAL MISMATCH"
    )

    vmax = max(
        abs(p.longitudinal_velocity_mps)*3.6
        for p in tr.points
    )

    require(vmax <= 1.05, "TRAJECTORY SPEED LIMIT")

    best = None

    for p,q in zip(tr.points,tr.points[1:]):
        a,b = p.pose.position,q.pose.position
        dx,dy = b.x-a.x,b.y-a.y
        length = math.hypot(dx,dy)

        if length < 1e-8:
            continue

        t = (
            (e.position.x-a.x)*dx
            +(e.position.y-a.y)*dy
        )/length**2

        t = max(0,min(1,t))

        d = math.hypot(
            e.position.x-a.x-t*dx,
            e.position.y-a.y-t*dy
        )

        yaw = math.degrees(math.atan2(dy,dx))
        h = (e.heading-yaw+180)%360-180

        if best is None or d < best[0]:
            best = (d,h)

    require(best is not None, "INVALID PATH")
    require(best[0] <= 0.10, "PATH ERROR STOP")
    require(abs(best[1]) <= 5, "HEADING ERROR STOP")

    return best

def guard():
    now = time.monotonic()
    e = data["ego"]

    require(now-received["ego"] < 0.5, "STALE EGO")

    values = [
        e.position.x,e.position.y,e.heading,
        e.cross_track_error,
        e.velocity.x,e.velocity.y,
        e.distance_left_lane_boundary,
        e.distance_right_lane_boundary
    ]

    require(all(math.isfinite(v) for v in values),
            "INVALID VEHICLE DATA")

    require(speed()*3.6 <= 1.5, "SPEED STOP")
    require(abs(e.cross_track_error) <= 0.40, "MORAI CTE STOP")

    require(
        min(e.distance_left_lane_boundary,
            e.distance_right_lane_boundary) >= 1.2,
        "MORAI CLEARANCE STOP"
    )

    p = Point(e.position.x,e.position.y)

    require(
        road.contains(p)
        and p.distance(road.boundary) >= 1.2,
        "MAP CLEARANCE STOP"
    )

    route = data["route"].state

    require(route in (2,3), "ROUTE LOST")

    if route == 3 and speed() < 0.02 and distance() < 0.30:
        return None

    if lost is not None:
        print("===== STOP CAUSE =====")

        for name,(stamp,level,msg,values) in recent_diag.items():
            if now-stamp<2.0:
                print("DIAG:",name,level,msg,values)

    require(lost is None, f"AVAILABILITY LOST: {lost}")

    require(
        now-received["availability"] < 0.5,
        "WATCHDOG TIMEOUT"
    )

    require(
        now-received["trajectory"] < 0.5,
        "STALE TRAJECTORY"
    )

    require(
        now-received["control"] < 1.0,
        "STALE CONTROL COMMAND"
    )

    require(
        abs(data["control"].longitudinal.velocity)*3.6 <= 1.05,
        "CONTROL SPEED LIMIT"
    )

    return tracking()

def call(name, monitor=False):
    c = clients[name]
    f = c.call_async(c.srv_type.Request())
    end = time.monotonic()+4

    while not f.done():
        require(time.monotonic() < end, "SERVICE TIMEOUT: "+name)
        spin()

        if monitor:
            guard()

    result = f.result()
    require(result is not None, "EMPTY SERVICE RESPONSE")

    print(name, result.status)

    require(result.status.success, "SERVICE FAILED: "+name)

AUTO = "/api/operation_mode/change_to_autonomous"
STOP = "/api/operation_mode/change_to_stop"
START = "/api/motion/accept_start"

try:
    end = time.monotonic()+2

    while time.monotonic()<end:
        spin()

    types = dict(n.get_topic_names_and_types())

    topics = {
        "ego":"/ego_vehicle_status",
        "mode":"/api/operation_mode/state",
        "route":"/api/routing/state",
        "motion":"/api/motion/state",
        "trajectory":"/planning/trajectory",
        "availability":"/system/operation_mode/availability",
        "control":"/control/command/control_cmd"
    }

    for k,t in topics.items():
        eps = n.get_publishers_info_by_topic(t)
        require(len(eps)==1, "PUBLISHER ERROR: "+t)

        subs.append(n.create_subscription(
            get_message(types[t][0]),t,
            lambda m,key=k:cb(m,key),
            eps[0].qos_profile
        ))

    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    subs.append(n.create_subscription(
        DiagnosticArray,
        "/diagnostics",
        diagnostic_cb,
        QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )
    ))

    services = dict(n.get_service_names_and_types())

    for name in [STOP,AUTO,START]:
        cls = get_service(services[name][0])
        c = n.create_client(cls,name)

        require(c.wait_for_service(timeout_sec=3),
                "SERVICE UNAVAILABLE: "+name)

        clients[name] = c

    call(STOP)

    stable = None
    deadline = time.monotonic()+45

    print("===== ARRIVAL PREPARATION =====")

    while time.monotonic()<deadline:
        spin()
        now = time.monotonic()

        if len(data)<len(topics):
            continue

        a = data["availability"]

        good = (
            a.autonomous
            and a.emergency_stop
            and now-received["availability"]<0.5
            and now-received["ego"]<0.5
            and now-received["trajectory"]<0.5
        )

        if not good:
            stable = None
            continue

        if stable is None:
            stable = now

        if now-stable>=20:
            break
    else:
        raise RuntimeError("AUTO STABILITY TIMEOUT")

    e = data["ego"]
    m = data["mode"]

    require(m.mode==1, "NOT STOPPED")
    require(not m.is_in_transition, "MODE TRANSITION")
    require(m.is_autoware_control_enabled, "CONTROL DISABLED")
    require(data["route"].state==2, "ROUTE NOT SET")
    require(speed()<0.02 and e.brake>=0.9, "BRAKE CHECK FAILED")
    require(abs(e.cross_track_error)<0.15, "INITIAL CTE")
    require(2.5<distance()<3.5, "INITIAL DISTANCE ERROR")

    guard()

    print("INITIAL GOAL DISTANCE M:",distance())
    print("PREFLIGHT: PASS")

    armed = True
    call(AUTO, monitor=True)

    accepted = False
    moved = False
    start = time.monotonic()
    report = start
    settled = None

    print("===== DRIVING TO GOAL =====")

    while time.monotonic()-start<45:
        spin()
        result = guard()
        now = time.monotonic()

        if data["motion"].state==2 and not accepted:
            call(START,monitor=True)
            accepted = True

        if speed()>0.05:
            moved = True

        if now-report>=0.5:
            print(
                "DISTANCE_M=",round(distance(),3),
                "SPEED_KMH=",round(speed()*3.6,3),
                "PATH_CM=",round(result[0]*100,3)
                    if result else "ARRIVED",
                "MORAI_CM=",round(
                    abs(data["ego"].cross_track_error)*50,3
                ),
                "ROUTE=",data["route"].state,
                "MOTION=",data["motion"].state,
                "MODE=",data["mode"].mode,
                flush=True
            )

            report = now

        arrived = (
            moved
            and data["route"].state==3
            and data["motion"].state==1
            and data["mode"].mode==1
            and not data["mode"].is_in_transition
            and speed()<0.02
            and data["ego"].brake>=0.9
            and distance()<0.30
        )

        if arrived:
            if settled is None:
                settled = now

            if now-settled>=1:
                print("FINAL GOAL ERROR CM:",distance()*100)
                print("===== AUTONOMOUS ARRIVAL PASS =====")
                break
        else:
            settled = None

    else:
        raise RuntimeError("ARRIVAL TIMEOUT")

finally:
    armed = False

    try:
        if STOP in clients:
            call(STOP)
    finally:
        n.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()
