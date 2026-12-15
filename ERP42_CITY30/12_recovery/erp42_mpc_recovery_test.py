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

SOURCE = Path("erp42_steering_verify.py")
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
safe()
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
proc = None
data = {}
received = {}
subs = []

def availability(m):
    global last, good_since, good_count, lost

    t = time.monotonic()
    good = m.autonomous and m.emergency_stop

    if not good or (last is not None and t-last >= 0.5):
        good_since = None
        good_count = 0

        if armed:
            lost = True

    if good:
        if good_since is None:
            good_since = t
        good_count += 1

    last = t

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
            e.position.x-30.987266540527344,
            e.position.y-1131.042236328125
        ) < 0.15, "POSITION CHANGED"

        assert -0.23 < e.cross_track_error < -0.17
        assert abs((e.heading-61.791+180)%360-180)<5.0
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
            goal.x-34.22432643365494,
            goal.y-1137.0050097503058
        )<0.10, "GOAL CHANGED"

        assert math.hypot(
            goal.x-e.position.x,
            goal.y-e.position.y
        )>6.0, "INSUFFICIENT DRIVE DISTANCE"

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

            if abs(ego.cross_track_error)>0.25:
                raise RuntimeError("RECOVERY LIMIT: STOP")

            if min(
                ego.distance_left_lane_boundary,
                ego.distance_right_lane_boundary
            )<0.8:
                raise RuntimeError("LANE CLEARANCE: STOP")

            if lost or time.monotonic()-last >= 0.5:
                raise RuntimeError("WATCHDOG SAFETY STOP")

            if time.monotonic() >= deadline:
                raise RuntimeError("DRIVE TIMEOUT")

        assert not lost
        assert proc.returncode == 0

        end = time.monotonic()+1
        while time.monotonic()<end:
            spin_once()

        e = data["ego"]

        assert time.monotonic()-received["ego"]<0.5
        assert math.hypot(e.velocity.x,e.velocity.y)<0.05
        assert e.brake>=0.9

        error = abs(e.cross_track_error)*50
        heading_error = abs(
            (e.heading-61.791+180)%360-180
        )

        print("FINAL CENTER ERROR CM:",error)
        print("FINAL HEADING ERROR DEG:",heading_error)

        assert error<=10.0, "CENTER RECOVERY FAILED"
        assert heading_error<2.6977, "HEADING NOT IMPROVED"

        print("===== CENTER RECOVERY PASS =====")


finally:
    if proc is not None and proc.poll() is None:
        proc.send_signal(signal.SIGINT)

    try:
        stop()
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
