import csv
import math
import time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

base = Path.home() / "morai_kcity_reference/vectormapper/org"

def read(name, key):
    with (base/name).open(encoding="utf-8-sig") as f:
        return {int(r[key]):r for r in csv.DictReader(f)}

points = read("point.csv","PID")
nodes = read("node.csv","NID")
lanes = read("lane.csv","LnID")

def xy(n):
    p = points[int(nodes[n]["PID"])]
    return float(p["Ly"]),float(p["Bx"])

segments = [
    (xy(int(l["BNID"])),xy(int(l["FNID"])))
    for l in lanes.values()
]

def nearest(x,y):
    best = None
    for (ax,ay),(bx,by) in segments:
        dx,dy = bx-ax,by-ay
        length = math.hypot(dx,dy)
        if length < 1e-6:
            continue
        u = max(0,min(1,
            ((x-ax)*dx+(y-ay)*dy)/length**2
        ))
        px,py = ax+u*dx,ay+u*dy
        dist = math.hypot(x-px,y-py)
        lat = (-dy*(x-px)+dx*(y-py))/length

        if best is None or dist < best[0]:
            best = dist,lat,math.atan2(dy,dx)
    return best

rclpy.init()
node = rclpy.create_node("erp42_corrected_preflight")

topics = {
    "ego":"/ego_vehicle_status",
    "mode":"/api/operation_mode/state",
    "route":"/api/routing/state",
    "available":"/system/operation_mode/availability",
    "trajectory":"/planning/trajectory"
}

data = {}
received = {}
samples = []
subs = []

def check(ok,name):
    print(name, "PASS" if ok else "FAIL")
    if not ok:
        raise SystemExit("PREFLIGHT FAILED: "+name)

def callback(m,k):
    now = time.monotonic()
    data[k] = m
    received[k] = now

    if k == "available":
        samples.append((
            now,m.autonomous,m.emergency_stop
        ))

def spin(sec):
    end = time.monotonic()+sec
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=0.05)

spin(2)

types = dict(node.get_topic_names_and_types())

for k,t in topics.items():
    eps = node.get_publishers_info_by_topic(t)
    check(len(eps)==1 and t in types,k+" publisher")

    subs.append(node.create_subscription(
        get_message(types[t][0]),t,
        lambda m,k=k:callback(m,k),
        eps[0].qos_profile
    ))

# AUTO_FAILURE_TRACE_V1
diagnostics = []

def on_diagnostic(msg):
    t = time.monotonic()

    for item in msg.status:
        level = (
            int.from_bytes(item.level, "little")
            if isinstance(item.level, (bytes, bytearray))
            else int(item.level)
        )

        values = {v.key: v.value for v in item.values}

        diagnostics.append((
            t, level, item.name,
            item.message, values
        ))

for topic in ["/diagnostics", "/diagnostics_agg"]:
    if topic in types:
        subs.append(node.create_subscription(
            get_message(types[topic][0]),
            topic,
            on_diagnostic,
            QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT
            )
        ))

spin(10)

now = time.monotonic()

failures = [
    t for t,a,e in samples if not a or not e
]

print("===== FAILURE TRACE =====")
print("DIAGNOSTIC SAMPLES:", len(diagnostics))

observed = {}
lidar_rates = []

for t,level,name,message,values in diagnostics:

    if "obstacle_segmentation_pointcloud" in name:
        rate = values.get("measured_rate", "")
        try:
            lidar_rates.append(float(rate.split()[0]))
        except (ValueError, IndexError):
            pass

    if level > 0 and any(
        abs(t-f) <= 1.0 for f in failures
    ):
        observed[(name,level,message)] = values

if lidar_rates:
    print("LIDAR MIN:", min(lidar_rates))
    print("LIDAR MAX:", max(lidar_rates))
    print("LIDAR BELOW 5Hz:",
          sum(v<5 for v in lidar_rates))

for (name,level,message),values in sorted(observed.items()):
    print(f"LEVEL={level} | {name} | {message}")

    for k,v in values.items():
        if any(w in k.lower() for w in [
            "rate", "timeout", "delay", "frequency"
        ]):
            print(" ",k,":",v)

print("===== END TRACE =====")


print("AUTO FALSE:",sum(not a for _,a,e in samples))
print("EMERGENCY FALSE:",sum(not e for _,a,e in samples))

check(len(samples)>=50,"Sample count")
check(samples[-1][0]-samples[0][0]>=9,"Duration")
check(all(a and e for _,a,e in samples),"Availability")
check(max(b[0]-a[0] for a,b in
          zip(samples,samples[1:]))<0.5,"Sample gap")
check(now-samples[-1][0]<0.5,"Availability freshness")

check(all(k in data for k in topics),"Required data")

e = data["ego"]
m = data["mode"]

check(now-received["ego"]<0.5,"Ego freshness")
check(now-received["trajectory"]<0.5,"Trajectory freshness")
check(m.mode==1 and not m.is_in_transition,"STOP mode")
check(m.is_autoware_control_enabled,"Control enabled")
check(m.is_autonomous_mode_available,"AUTO available")
check(data["route"].state==2,"Route set")
check(math.hypot(e.velocity.x,e.velocity.y)<0.05,"Stopped")
check(e.brake>=0.9,"Brake")
check(min(e.distance_left_lane_boundary,
          e.distance_right_lane_boundary)>=0.8,
      "Lane clearance")

check(math.hypot(
    e.position.x-25.662878,
    e.position.y-1119.962402
)<0.3,"Start position")

_,ego_lat,h = nearest(e.position.x,e.position.y)
center = ego_lat+e.cross_track_error/2

traj = data["trajectory"]
check(traj.header.frame_id.lstrip("/")=="map","Map frame")

pts = []

for p in traj.points:
    pos = p.pose.position
    dx = pos.x-e.position.x
    dy = pos.y-e.position.y

    pts.append((
        dx*math.cos(h)+dy*math.sin(h),
        -dx*math.sin(h)+dy*math.cos(h)
    ))

offsets = {}

for s in [1,3,5,7,9,11]:
    vals = [
        b+(d-b)*(s-a)/(c-a)
        for (a,b),(c,d) in zip(pts,pts[1:])
        if abs(c-a)>1e-8 and min(a,c)<=s<=max(a,c)
    ]

    check(bool(vals),f"Path at {s}m")
    check(max(vals)-min(vals)<0.05,f"Consistency at {s}m")

    lat = sum(vals)/len(vals)
    x = e.position.x+s*math.cos(h)-lat*math.sin(h)
    y = e.position.y+s*math.sin(h)+lat*math.cos(h)

    offsets[s] = nearest(x,y)[1]

    print(f"{s}m OFFSET={offsets[s]:+.4f}m")

check(0.25<=offsets[9]<=0.70,"Correction at 9m")
check(0.25<=offsets[11]<=0.70,"Correction at 11m")
check(abs(offsets[11]-center)<0.25,"Center alignment")

print("INITIAL CTE:",e.cross_track_error)
print("===== PREFLIGHT PASS =====")

node.destroy_node()
rclpy.shutdown()
