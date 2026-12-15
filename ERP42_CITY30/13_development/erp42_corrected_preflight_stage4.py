import csv
import math
import time
from pathlib import Path
import rclpy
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


print("===== WAIT FOR STABLE AUTO =====")

deadline = time.monotonic() + 60
last_report = 0.0

while time.monotonic() < deadline:

    spin(0.2)
    t = time.monotonic()

    samples[:] = [
        v for v in samples
        if t-v[0] <= 20.2
    ]

    span = (
        samples[-1][0]-samples[0][0]
        if len(samples)>=2 else 0
    )

    failures = sum(
        not a or not e
        for _,a,e in samples
    )

    gap = max(
        (b[0]-a[0]
         for a,b in zip(samples,samples[1:])),
        default=99
    )

    if t-last_report >= 2:
        print(
            f"WINDOW={span:.1f}s "
            f"SAMPLES={len(samples)} "
            f"FAILURES={failures} "
            f"MAX_GAP={gap:.3f}s"
        )
        last_report = t

    if (
        span >= 20
        and len(samples)>=100
        and failures==0
        and gap<0.5
        and t-samples[-1][0]<0.5
    ):
        print("20 SECOND STABILITY: PASS")
        break

else:
    raise SystemExit(
        "FAILED: AUTO NOT STABLE WITHIN 60s"
    )

now = time.monotonic()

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

dx = e.position.x-29.026203155517578
dy = e.position.y-1126.808837890625

distance = math.hypot(dx,dy)

h0 = math.radians(67.3876953125)
forward = dx*math.cos(h0)+dy*math.sin(h0)
lateral = -dx*math.sin(h0)+dy*math.cos(h0)

print("STAGE 3 DISTANCE:",distance)
print("CURRENT X:",e.position.x)
print("CURRENT Y:",e.position.y)
print("CURRENT CTE:",e.cross_track_error)
print("CURRENT HEADING:",e.heading)

check(0.8<=distance<=1.7,"Stage 4 position")
check(forward>0.7 and abs(lateral)<0.4,
      "Stage 4 direction")
check(0.10<=e.cross_track_error<=0.40,
      "Stage 3 final CTE consistency")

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

for s in [1,2,3,5]:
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

current_error = abs(ego_lat-center)

print("CURRENT CENTER ERROR:",current_error)

for distance,offset in offsets.items():
    error = abs(offset-center)
    print(f"{distance}m CENTER ERROR={error:.4f}m")

    check(error<=current_error+0.10,
          f"Path alignment at {distance}m")

check(
    min(abs(offsets[k]-center) for k in [1,2])
    < current_error-0.03,
    "Near-term center improvement"
)

print("INITIAL CTE:",e.cross_track_error)
print("===== PREFLIGHT PASS =====")

node.destroy_node()
rclpy.shutdown()
