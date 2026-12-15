import ast
import os
import sys
import math
import time
import signal
import tempfile
import subprocess
from pathlib import Path

import rclpy
from rosidl_runtime_py.utilities import get_message, get_service

SOURCE = Path("erp42_path_tracking_10s.py")
source = SOURCE.read_text()

tree = ast.parse(source)

anchors = [
    x for x in ast.walk(tree)
    if isinstance(x, ast.Expr)
    and isinstance(x.value, ast.Call)
    and isinstance(x.value.func, ast.Name)
    and x.value.func.id == "print"
    and any(
        isinstance(a, ast.Constant)
        and isinstance(a.value, str)
        and "===== AUTONOMOUS =====" in a.value
        for a in x.value.args
    )
]

assert len(anchors) == 1, "AUTO ANCHOR NOT FOUND"

lines = source.splitlines(keepends=True)
idx = anchors[0].lineno - 1
indent = lines[idx][:len(lines[idx])-len(lines[idx].lstrip())]

gate = '''import os as _gate_os
from pathlib import Path as _GatePath
_gate = _GatePath(_gate_os.environ["ERP42_GATE"])
(_gate / "ready").touch()
print("DRIVE INITIALIZED: WAITING FOR PERMISSION")
_gate_deadline = time.monotonic() + 75
while not (_gate / "go").exists():
    if time.monotonic() > _gate_deadline:
        raise RuntimeError("START PERMISSION TIMEOUT")
    spin(0.1)
print("START PERMISSION GRANTED")
'''

lines[idx:idx] = [
    indent + line + "\n"
    for line in gate.splitlines()
]

source = "".join(lines)
compile(source, "guarded_child", "exec")

rclpy.init()
n = rclpy.create_node("erp42_guard_v2")

last = None
good_since = None
good_count = 0
armed = False
lost = False
loss_reason = None
diag_active = {}
proc = None
data = {}
received = {}
subs = []

def availability(m):
    global last, good_since, good_count, lost, loss_reason

    t = time.monotonic()
    good = m.autonomous and m.emergency_stop

    if not good or (last is not None and t-last >= 0.5):
        good_since = None
        good_count = 0

        if armed:
            if not lost:
                loss_reason = {
                    "autonomous": bool(m.autonomous),
                    "emergency_stop": bool(m.emergency_stop),
                    "message_gap_sec": (
                        round(t-last,4)
                        if last is not None else None
                    )
                }
            lost = True

    if good:
        if good_since is None:
            good_since = t
        good_count += 1

    last = t

def diagnostic_cb(msg):
    now = time.monotonic()

    for s in msg.status:
        level = s.level

        if isinstance(level,bytes):
            level = int.from_bytes(level,"little")

        level = int(level)

        if level != 0 and (
            "obstacle_segmentation_pointcloud" in s.name
            or "object_recognition_objects" in s.name
        ):
            print(
                "PERCEPTION WARNING:",
                s.name,
                s.message,
                [(v.key,v.value) for v in s.values],
                flush=True
            )

        if level != 0:
            diag_active[s.name] = (
                now,level,s.message
            )
        else:
            diag_active.pop(s.name,None)

def spin_once():
    rclpy.spin_once(n, timeout_sec=0.05)

def stop():
    name = "/api/operation_mode/change_to_stop"
    services = dict(n.get_service_names_and_types())
    cls = get_service(services[name][0])
    c = n.create_client(cls, name)

    assert c.wait_for_service(timeout_sec=2)

    f = c.call_async(cls.Request())

    rclpy.spin_until_future_complete(
        n, f, timeout_sec=4
    )

    assert f.done(), "STOP TIMEOUT"
    print("STOP RESPONSE:", f.result().status)

    assert f.result().status.success
    return f.result().status.code

def state_cb(m, key):
    data[key] = m
    received[key] = time.monotonic()

try:
    end = time.monotonic() + 2
    while time.monotonic() < end:
        spin_once()

    types = dict(n.get_topic_names_and_types())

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

    topic = "/system/operation_mode/availability"
    eps = n.get_publishers_info_by_topic(topic)

    assert len(eps) == 1

    subs.append(n.create_subscription(
        get_message(types[topic][0]),
        topic, availability, eps[0].qos_profile
    ))

    for key, topic in {
        "ego": "/ego_vehicle_status",
        "mode": "/api/operation_mode/state",
        "route": "/api/routing/state",
        "trajectory": "/planning/trajectory"
    }.items():

        eps = n.get_publishers_info_by_topic(topic)
        assert len(eps) == 1

        subs.append(n.create_subscription(
            get_message(types[topic][0]),
            topic,
            lambda m,k=key: state_cb(m,k),
            eps[0].qos_profile
        ))

    with tempfile.TemporaryDirectory() as tmp:

        folder = Path(tmp)
        child = folder / "drive.py"
        child.write_text(source)

        env = dict(os.environ)
        env["ERP42_GATE"] = tmp

        proc = subprocess.Popen(
            [sys.executable, "-u", str(child)],
            env=env
        )

        deadline = time.monotonic() + 10

        while not (folder / "ready").exists():

            assert proc.poll() is None
            assert time.monotonic() < deadline, \
                "INITIALIZATION TIMEOUT"

            spin_once()

        print("===== POST-INITIALIZATION CHECK =====")

        good_since = None
        good_count = 0

        deadline = time.monotonic() + 60
        report = 0

        while time.monotonic() < deadline:

            spin_once()
            assert proc.poll() is None

            t = time.monotonic()

            stable = (
                t-good_since
                if good_since is not None
                else 0
            )

            if t-report >= 2:
                print(f"STABLE={stable:.1f}s")
                report = t

            if (
                stable >= 20
                and good_count >= 100
                and last is not None
                and t-last < 0.5
            ):
                break

        else:
            raise RuntimeError("AUTO STABILITY TIMEOUT")

        assert stop() == 60001, "STOP NOT CONFIRMED"

        e = data["ego"]
        m = data["mode"]

        assert time.monotonic()-received["ego"] < 0.5
        assert math.hypot(e.velocity.x,e.velocity.y) < 0.05
        assert e.brake >= 0.9
        assert m.mode == 1
        assert not m.is_in_transition

        assert good_since is not None
        assert time.monotonic()-good_since >= 20
        assert time.monotonic()-last < 0.5

        # Updated stationary position and route checks
        assert math.hypot(
            e.position.x-34.631935119628906,
            e.position.y-1137.649169921875
        ) < 0.15, "POSITION CHANGED"

        assert abs(e.cross_track_error)<0.30
        assert abs(e.cross_track_error)<0.30
        baseline_cte = abs(e.cross_track_error)
        assert math.isfinite(e.heading)
        assert e.distance_left_lane_boundary>=0.8
        assert e.distance_right_lane_boundary>=0.8

        assert m.is_autoware_control_enabled
        assert data["route"].state==2

        assert time.monotonic()-received["trajectory"]<0.5

        tr = data["trajectory"]
        assert tr.header.frame_id=="map"
        assert len(tr.points)>10

        goal = tr.points[-1].pose.position

        assert math.hypot(
            goal.x-40.93860626220703,
            goal.y-1148.6431884765623
        )<0.10, "GOAL CHANGED"

        assert math.hypot(
            goal.x-e.position.x,
            goal.y-e.position.y
        )>6.0, "INSUFFICIENT DRIVE DISTANCE"



        import xml.etree.ElementTree as ET
        from shapely.geometry import Polygon, Point
        from shapely.ops import unary_union

        map_file = Path.home() / (
            "autoware_data/maps/"
            "KCity_START_EXTEND_TEST_DIVIDED_20M/"
            "lanelet2_map_erp42_centerline_v2_1797087111765655325.osm"
        )

        root = ET.parse(map_file).getroot()

        nodes = {
            n.attrib["id"]: {
                t.attrib["k"]:t.attrib["v"]
                for t in n.findall("tag")
            }
            for n in root.findall("node")
        }

        ways = {
            w.attrib["id"]:[
                p.attrib["ref"] for p in w.findall("nd")
            ]
            for w in root.findall("way")
        }

        def boundary(rel, role):
            member = rel.find(f"member[@role='{role}']")
            assert member is not None

            return [
                (
                    float(nodes[ref]["local_x"]),
                    float(nodes[ref]["local_y"])
                )
                for ref in ways[member.attrib["ref"]]
            ]

        polygons = []

        for rid in ["1001909","1001912"]:
            rel = root.find(f"relation[@id='{rid}']")
            assert rel is not None

            left = boundary(rel,"left")
            right = boundary(rel,"right")

            if (
                math.dist(left[0],right[0])
                + math.dist(left[-1],right[-1])
                >
                math.dist(left[0],right[-1])
                + math.dist(left[-1],right[0])
            ):
                right.reverse()

            poly = Polygon(left+right[::-1])

            assert poly.is_valid
            assert poly.area>0
            polygons.append(poly)

        road = unary_union(polygons)
        assert road.is_valid

        min_clearance = 1.2

        def check_road_clearance(ego):
            p = Point(
                ego.position.x,
                ego.position.y
            )

            assert road.contains(p), "OUTSIDE TEST ROAD"

            clearance = p.distance(road.boundary)

            assert clearance>=min_clearance, (
                f"MAP ROAD CLEARANCE STOP: {clearance:.3f}m"
            )

            assert min(
                ego.distance_left_lane_boundary,
                ego.distance_right_lane_boundary
            )>=min_clearance, "MORAI ROAD CLEARANCE STOP"

            return clearance

        print(
            "INITIAL MAP CLEARANCE M:",
            check_road_clearance(e)
        )

        def measure_tracking(ego):
            check_road_clearance(ego)
            if time.monotonic()-received["trajectory"]>=0.5:
                raise RuntimeError("STALE TRAJECTORY")

            path = data["trajectory"]

            assert path.header.frame_id=="map"
            assert len(path.points)>10
            assert data["route"].state==2

            end = path.points[-1].pose.position

            assert math.hypot(
                end.x-40.93860626220703,
                end.y-1148.6431884765623
            )<0.15, "ROUTE END CHANGED"

            speeds = [
                abs(p.longitudinal_velocity_mps)*3.6
                for p in path.points
            ]

            assert all(math.isfinite(v) for v in speeds)
            assert max(speeds)<=1.05, "PATH SPEED LIMIT"

            x,y = ego.position.x,ego.position.y

            best = None

            for p,q in zip(path.points,path.points[1:]):

                a = p.pose.position
                b = q.pose.position

                dx,dy = b.x-a.x,b.y-a.y
                length = math.hypot(dx,dy)

                if length<1e-8:
                    continue

                t = ((x-a.x)*dx+(y-a.y)*dy)/length**2
                t = max(0.0,min(1.0,t))

                px = a.x+t*dx
                py = a.y+t*dy

                dist = math.hypot(x-px,y-py)

                lat = (-dy*(x-px)+dx*(y-py))/length

                yaw = math.degrees(math.atan2(dy,dx))

                result = (dist,lat,yaw)

                if best is None or dist<best[0]:
                    best = result

            assert best is not None
            assert all(math.isfinite(v) for v in best)

            heading_error = (
                ego.heading-best[2]+180
            )%360-180

            return best[0],best[1],heading_error

        tracking = measure_tracking(e)

        assert tracking[0]<=0.10
        assert abs(tracking[2])<=2.0

        print("INITIAL PATH ERROR CM:",tracking[1]*100)

        initial_x = e.position.x
        initial_y = e.position.y

        peak_path_error = 0.0
        peak_morai_error = baseline_cte*50
        next_tracking_report = 0.0

        print("CURRENT POSITION: PASS")
        print("ROUTE AND TRAJECTORY: PASS")
        print("INITIAL CTE:",e.cross_track_error)

        assert time.monotonic()-last<0.5

        armed = True
        (folder / "go").touch()

        print("===== WATCHDOG ARMED =====")

        deadline = time.monotonic() + 45

        while proc.poll() is None:

            spin_once()

            if time.monotonic()-received["ego"]>=0.5:
                raise RuntimeError("STALE EGO: STOP")

            ego = data["ego"]

            values = [
                ego.position.x,
                ego.position.y,
                ego.heading,
                ego.cross_track_error,
                ego.distance_left_lane_boundary,
                ego.distance_right_lane_boundary,
                ego.velocity.x,
                ego.velocity.y
            ]

            assert all(math.isfinite(v) for v in values)

            dist,lat,heading_error = measure_tracking(ego)

            print(
                "SAMPLE",
                "PATH_CM=",round(lat*100,3),
                "MORAI_CM=",round(-ego.cross_track_error*50,3),
                "HEADING_DEG=",round(heading_error,3),
                flush=True
            ) if (
                dist>0.10
                or abs(ego.cross_track_error)>0.40
                or abs(heading_error)>5.0
            ) else None

            if dist>0.10:
                raise RuntimeError("PATH TRACKING LIMIT: STOP")

            if abs(heading_error)>5.0:
                raise RuntimeError("PATH HEADING LIMIT: STOP")

            if abs(ego.cross_track_error)>0.40:
                raise RuntimeError("MORAI ABSOLUTE LIMIT: STOP")

            if abs(ego.cross_track_error)>0.40:
                raise RuntimeError("CENTER HOLD LIMIT: STOP")

            speed = math.hypot(
                ego.velocity.x,ego.velocity.y
            )*3.6

            if speed>1.5:
                raise RuntimeError("ACTUAL SPEED LIMIT: STOP")

            peak_path_error = max(peak_path_error,dist*100)
            peak_morai_error = max(
                peak_morai_error,
                abs(ego.cross_track_error)*50
            )

            now = time.monotonic()

            if now>=next_tracking_report:

                print(
                    "TRACKING",
                    "PATH_CM=",round(lat*100,3),
                    "MORAI_CM=",round(
                        -ego.cross_track_error*50,3
                    ),
                    "HEADING_DEG=",round(heading_error,3),
                    "SPEED_KMH=",round(speed,3),
                    "LEFT_M=",round(
                        ego.distance_left_lane_boundary,3
                    ),
                    "RIGHT_M=",round(
                        ego.distance_right_lane_boundary,3
                    ),
                    flush=True
                )

                next_tracking_report = now+0.5

            if min(
                ego.distance_left_lane_boundary,
                ego.distance_right_lane_boundary
            )<0.8:
                raise RuntimeError("LANE CLEARANCE: STOP")

            if lost or time.monotonic()-last >= 0.5:
                print(
                    "WATCHDOG CAUSE:",
                    loss_reason,
                    "LOST:",lost,
                    "MESSAGE AGE SEC:",
                    round(time.monotonic()-last,4),
                    flush=True
                )

                print(
                    "STOP SAMPLE:",
                    "PATH_CM=",round(lat*100,3),
                    "MORAI_CM=",round(
                        -ego.cross_track_error*50,3
                    ),
                    "SPEED_KMH=",round(speed,3),
                    flush=True
                )

                raise RuntimeError("WATCHDOG SAFETY STOP")

            if time.monotonic() >= deadline:
                raise RuntimeError("DRIVE TIMEOUT")

        assert not lost
        assert proc.returncode == 0

        travelled = math.hypot(
            data["ego"].position.x-initial_x,
            data["ego"].position.y-initial_y
        )

        print("TRAVELLED M:",travelled)
        print("PEAK PATH ERROR CM:",peak_path_error)
        print("PEAK MORAI ERROR CM:",peak_morai_error)
        print(
            "PRECISION CENTER TEST:",
            "PASS" if peak_morai_error<=10 else "FAIL"
        )

        assert travelled>0.5, "INSUFFICIENT MOVEMENT"

        print("===== 10 SECOND DIAGNOSTIC COMPLETE =====")

finally:
    if proc is not None and proc.poll() is None:
        proc.send_signal(signal.SIGINT)

    try:
        stop()

        print("===== ACTIVE DIAGNOSTICS =====")

        for name,(stamp,level,message) in sorted(
            diag_active.items(),
            key=lambda item:item[1][0],
            reverse=True
        )[:40]:

            print(
                "DIAG:",name,
                "LEVEL:",level,
                "AGE SEC:",round(time.monotonic()-stamp,3),
                "MESSAGE:",message
            )

    finally:
        if proc is not None and proc.poll() is None:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()

        n.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()
