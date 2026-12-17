import json
import math
import time
import subprocess
from pathlib import Path as FilePath
from uuid import UUID

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from autoware_planning_msgs.srv import SetWaypointRoute
from autoware_planning_msgs.msg import Path as RosPath
from autoware_planning_msgs.msg import Trajectory
from autoware_internal_planning_msgs.msg import PathWithLaneId
from rosidl_runtime_py.utilities import get_message

fixture = json.loads(FilePath("fixture.json").read_text())
start = fixture["start"]
goal = fixture["goal"]

assert fixture["test_only"]
assert not fixture["driving_permitted"]

print("PATH CLASS CONFLICT FIXED")

specs = [
    ("autoware_map_projection_loader_node", "/int30"),
    ("autoware_lanelet2_map_loader", "/int25"),
    ("mission_planner", "/int46"),
    ("route_selector", "/int46"),
    ("path_generator_node", "/int61")
]

commands = []

for exe, ns in specs:
    matches = []

    for p in FilePath("/proc").iterdir():
        if not p.name.isdigit():
            continue

        try:
            args = [
                x.decode()
                for x in (p/"cmdline").read_bytes().split(b"\0")
                if x
            ]
        except (OSError, UnicodeError):
            continue

        if args and FilePath(args[0]).name == exe \
                and "__ns:=" + ns in args:
            matches.append(args)

    assert len(matches) == 1, (exe, len(matches))

    args = [
        a.replace("/int25", "/int82")
         .replace("/int30", "/int82")
         .replace("/int46", "/int82")
         .replace("/int61", "/int82")
         .replace("/localization/kinematic_state",
                  "/int82/test/odom")
        for a in matches[0]
    ]

    commands.append((exe, args))

def prefix(pkg):
    return FilePath(subprocess.check_output(
        ["ros2", "pkg", "prefix", pkg],
        text=True
    ).strip())

C = prefix("autoware_planning_config") / \
    "share/autoware_planning_config/config/scenario_planning"

V = prefix("sample_vehicle_description") / \
    "share/sample_vehicle_description/config/vehicle_info.param.yaml"

M = C / "lane_driving/motion_planning"

params = [
    V,
    C/"common/common.param.yaml",
    C/"common/nearest_search.param.yaml"
]

for pkg, exe, config, inp, out in [
    (
        "autoware_path_smoother",
        "elastic_band_smoother",
        M/"path_smoother/elastic_band_smoother.param.yaml",
        "/int82/input/path",
        "/int82/smoothed_path"
    ),
    (
        "autoware_path_optimizer",
        "path_optimizer_node",
        M/"autoware_path_optimizer/path_optimizer.param.yaml",
        "/int82/smoothed_path",
        "/int82/trajectory"
    )
]:
    binary = prefix(pkg)/"lib"/pkg/exe
    assert binary.is_file(), binary

    args = [
        str(binary), "--ros-args",
        "-r", "__ns:=/int82",
        "-r", "__node:="+exe,
        "-p", "use_sim_time:=false"
    ]

    for p in params + [config]:
        assert p.is_file(), p
        args += ["--params-file", str(p)]

    args += [
        "-r", "~/input/path:="+inp,
        "-r", "~/input/odometry:=/int82/test/odom",
        "-r", "~/output/path:="+out,
        "-r", "/tf:=/int82/tf",
        "-r", "/tf_static:=/int82/tf_static"
    ]

    if exe == "path_optimizer_node":
        args += ["-r", "~/output/trajectory:="+out]

    commands.append((exe, args))

rclpy.init(args=[])
n = rclpy.create_node("int82b_test")

children = []
logs = []
received = {}
subscriptions = []

try:
    for _ in range(15):
        rclpy.spin_once(n, timeout_sec=.2)

    assert len(n.get_node_names_and_namespaces()) == 1, \
        "TEST DOMAIN ALREADY IN USE"

    for exe, args in commands:
        f = open(exe+".log", "w")
        logs.append(f)

        children.append((exe, subprocess.Popen(
            args, stdout=f, stderr=subprocess.STDOUT
        )))

    odom_pub = n.create_publisher(
        Odometry, "/int82/test/odom", 10
    )

    path_pub = n.create_publisher(
        RosPath, "/int82/input/path", 10
    )

    def save(key):
        def cb(msg):
            received[key] = (time.monotonic(), msg)
        return cb

    for key, typ, topic in [
        ("path", PathWithLaneId, "/int82/path"),
        ("smooth", RosPath, "/int82/smoothed_path"),
        ("trajectory", Trajectory, "/int82/trajectory")
    ]:
        subscriptions.append(
            n.create_subscription(
                typ, topic, save(key), 10
            )
        )

    last_pub = 0.0

    def tick():
        global last_pub

        for exe, proc in children:
            assert proc.poll() is None, \
                (exe, proc.returncode)

        assert not n.get_publishers_info_by_topic("/ctrl_cmd")
        assert not n.get_subscriptions_info_by_topic("/ctrl_cmd")

        now = time.monotonic()

        if now-last_pub >= .1:
            od = Odometry()
            od.header.frame_id = "map"
            od.header.stamp = n.get_clock().now().to_msg()
            od.child_frame_id = "base_link"

            p = od.pose.pose.position
            p.x,p.y,p.z = start["x"],start["y"],start["z"]

            q = od.pose.pose.orientation
            q.z = math.sin(start["yaw"]/2)
            q.w = math.cos(start["yaw"]/2)

            odom_pub.publish(od)

            if "path" in received:
                rx, src = received["path"]

                if now-rx < 1:
                    dst = RosPath()
                    dst.header = src.header
                    dst.points = [p.point for p in src.points]
                    dst.left_bound = src.left_bound
                    dst.right_bound = src.right_bound
                    path_pub.publish(dst)

            last_pub = now

        rclpy.spin_once(n, timeout_sec=.05)

    def wait(fn, sec):
        end = time.monotonic()+sec

        while time.monotonic() < end:
            tick()
            if fn():
                return True

        return False

    client = n.create_client(
        SetWaypointRoute,
        "/int82/route_selector/main/set_waypoint_route"
    )

    route_topic = "/int82/route_selector/main/route"

    assert wait(client.service_is_ready, 45), "SERVICE MISSING"

    assert wait(
        lambda: route_topic in dict(n.get_topic_names_and_types()),
        20
    ), "ROUTE TOPIC MISSING"

    route_type = dict(
        n.get_topic_names_and_types()
    )[route_topic][0]

    subscriptions.append(
        n.create_subscription(
            get_message(route_type),
            route_topic,
            save("route"),
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
        )
    )

    end = time.monotonic()+5

    while time.monotonic() < end:
        tick()

    req = SetWaypointRoute.Request()
    req.header.frame_id = "map"
    req.header.stamp = n.get_clock().now().to_msg()

    p = req.goal_pose.position
    p.x,p.y,p.z = goal["x"],goal["y"],goal["z"]

    q = req.goal_pose.orientation
    q.z = math.sin(goal["yaw"]/2)
    q.w = math.cos(goal["yaw"]/2)

    req.uuid.uuid = list(UUID(
        fixture["customer"]["request_id"]
    ).bytes)

    req.allow_modification = False

    future = client.call_async(req)

    assert wait(future.done, 30), "ROUTE TIMEOUT"

    response = future.result()
    print("ROUTE RESPONSE:", response.status)

    assert response.status.success
    assert wait(lambda: "route" in received, 15)

    route = received["route"][1]

    ids = [
        int(s.preferred_primitive.id)
        for s in route.segments
    ]

    assert ids == fixture["expected_lanelets"]
    assert route.header.frame_id == "map"

    print("MISSION PLANNER PASS:", ids)

    assert wait(
        lambda: all(
            k in received
            and time.monotonic()-received[k][0] < 2
            and len(received[k][1].points) > 1
            for k in ("path", "smooth", "trajectory")
        ), 45
    ), "PATH OR TRAJECTORY MISSING"

    report = {}

    for key in ("path", "smooth", "trajectory"):
        msg = received[key][1]
        assert msg.header.frame_id == "map"

        pts = []

        for p in msg.points:
            pose = p.point.pose if key == "path" else p.pose
            v = pose.position
            pts.append((v.x,v.y,v.z))

        assert all(math.isfinite(v) for p in pts for v in p)

        length = sum(
            math.dist(a,b) for a,b in zip(pts,pts[1:])
        )

        assert length > 0

        report[key] = {
            "points": len(pts),
            "length_m": length
        }

        print(key, report[key])

    FilePath("report.json").write_text(json.dumps({
        "request_id": fixture["customer"]["request_id"],
        "route_lanelets": ids,
        "outputs": report,
        "synthetic_odometry": True,
        "test_only": True,
        "driving_permitted": False
    }, indent=2))

    print("INT82B WEBAPP TO TRAJECTORY PASS")

finally:
    for exe, proc in children:
        if proc.poll() is None:
            proc.terminate()

    for exe, proc in children:
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()

    for f in logs:
        f.close()

    n.destroy_node()
    rclpy.try_shutdown()

    print("CONTROL_BLOCKED")
    print("DRIVING_PERMITTED=false")
