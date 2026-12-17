import json
import math
import time
import subprocess

from pathlib import Path
from uuid import UUID

from rclpy.qos import QoSProfile, DurabilityPolicy

from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import AccelWithCovarianceStamped

from autoware_planning_msgs.msg import (
    LaneletRoute, LaneletSegment, LaneletPrimitive
)

from autoware_internal_planning_msgs.msg import (
    Scenario, PathWithLaneId, VelocityLimit
)

from autoware_adapi_v1_msgs.msg import OperationModeState
from autoware_perception_msgs.msg import (
    PredictedObjects, TrafficLightGroupArray
)


def run(n, tick):

    f = json.loads(Path("fixture.json").read_text())

    assert f["test_only"]
    assert not f["driving_permitted"]

    start, goal = f["start"], f["goal"]

    children = []
    logs = []
    outputs = []

    try:
        for exe, ns in [
            ("autoware_map_projection_loader_node", "/int30"),
            ("autoware_lanelet2_map_loader", "/int25")
        ]:
            matches = []

            for p in Path("/proc").iterdir():
                if not p.name.isdigit():
                    continue

                try:
                    a = [
                        v.decode()
                        for v in (p/"cmdline").read_bytes().split(b"\0")
                        if v
                    ]
                except (OSError, UnicodeError):
                    continue

                if a and Path(a[0]).name == exe \
                        and "__ns:="+ns in a:
                    matches.append(a)

            assert len(matches) == 1, exe

            args = [
                a.replace(
                    "/int25/map/vector_map",
                    "/int91b/input/vector_map"
                ).replace("/int25", "/int91b")
                 .replace("/int30", "/int91b")
                for a in matches[0]
            ]

            log = open(exe+".log", "w")
            logs.append(log)

            children.append(subprocess.Popen(
                args,
                stdout=log,
                stderr=subprocess.STDOUT
            ))

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        publishers = {}

        for key, typ, profile in [
            ("route", LaneletRoute, qos),
            ("odometry", Odometry, 10),
            ("accel", AccelWithCovarianceStamped, 10),
            ("scenario", Scenario, qos),
            ("perception", PredictedObjects, 10),
            ("occupancy_grid_map", OccupancyGrid, 10),
            ("costmap", OccupancyGrid, 10),
            ("traffic_signals", TrafficLightGroupArray, 10)
        ]:
            publishers[key] = n.create_publisher(
                typ, "/int91b/input/"+key, profile
            )

        mode_pub = n.create_publisher(
            OperationModeState,
            "/int91b/test/operation_mode", qos
        )

        limit_pub = n.create_publisher(
            VelocityLimit,
            "/int91b/test/max_velocity", qos
        )

        path_sub = n.create_subscription(
            PathWithLaneId,
            "/int91b/output/path",
            lambda m: outputs.append((time.monotonic(), m)),
            10
        )

        def pose(p, c):
            p.position.x = c["x"]
            p.position.y = c["y"]
            p.position.z = c["z"]
            p.orientation.z = math.sin(c["yaw"]/2)
            p.orientation.w = math.cos(c["yaw"]/2)

        route = LaneletRoute()
        route.header.frame_id = "map"

        pose(route.start_pose, start)
        pose(route.goal_pose, goal)

        route.uuid.uuid = list(
            UUID(f["customer"]["request_id"]).bytes
        )

        if hasattr(route, "allow_modification"):
            route.allow_modification = False

        for lid in f["expected_lanelets"]:
            primitive = LaneletPrimitive()
            primitive.id = lid
            primitive.primitive_type = "lane"

            segment = LaneletSegment()
            segment.preferred_primitive = primitive
            segment.primitives = [primitive]
            route.segments.append(segment)

        route.header.stamp = n.get_clock().now().to_msg()
        publishers["route"].publish(route)

        def publish():

            stamp = n.get_clock().now().to_msg()

            od = Odometry()
            od.header.frame_id = "map"
            od.header.stamp = stamp
            od.child_frame_id = "base_link"

            pose(od.pose.pose, start)
            publishers["odometry"].publish(od)

            acc = AccelWithCovarianceStamped()
            acc.header = od.header
            publishers["accel"].publish(acc)

            scenario = Scenario()
            scenario.current_scenario = Scenario.LANE_DRIVING
            scenario.activating_scenarios = [
                Scenario.LANE_DRIVING
            ]
            publishers["scenario"].publish(scenario)

            mode = OperationModeState()
            mode.stamp = stamp
            mode.mode = OperationModeState.STOP
            mode.is_autoware_control_enabled = False
            mode_pub.publish(mode)

            limit = VelocityLimit()
            limit.stamp = stamp
            limit.max_velocity = 4.0
            limit_pub.publish(limit)

            objects = PredictedObjects()
            objects.header = od.header
            publishers["perception"].publish(objects)

            grid = OccupancyGrid()
            grid.header = od.header
            grid.info.resolution = 1.0
            grid.info.width = 200
            grid.info.height = 200
            grid.info.origin.position.x = start["x"]-100
            grid.info.origin.position.y = start["y"]-100
            grid.info.origin.orientation.w = 1.0
            grid.data = [0]*40000

            publishers["occupancy_grid_map"].publish(grid)
            publishers["costmap"].publish(grid)

            signals = TrafficLightGroupArray()

            if hasattr(signals, "stamp"):
                signals.stamp = stamp

            publishers["traffic_signals"].publish(signals)

        end = time.monotonic()+45
        valid = []

        while time.monotonic() < end:

            for p in children:
                assert p.poll() is None, "MAP PROCESS EXITED"

            publish()
            tick()

            valid = [
                m for t,m in outputs
                if time.monotonic()-t < 2
                and len(m.points) > 1
            ]

            if len(valid) >= 3:
                break

        assert len(valid) >= 3, "BEHAVIOR PATH NOT RECEIVED"

        msg = valid[-1]

        assert msg.header.frame_id == "map"

        points = [
            (
                p.point.pose.position.x,
                p.point.pose.position.y,
                p.point.pose.position.z
            )
            for p in msg.points
        ]

        assert all(
            math.isfinite(v)
            for p in points for v in p
        )

        length = sum(
            math.dist(a,b)
            for a,b in zip(points, points[1:])
        )

        assert length > 0

        result = {
            "points": len(points),
            "length_m": length,
            "path_generated": True,
            "fixture_route_lanelets": f["expected_lanelets"],
            "synthetic_inputs": True,
            "avoidance_verified": False,
            "lane_change_verified": False,
            "test_only": True,
            "driving_permitted": False
        }

        Path("behavior_path_report.json").write_text(
            json.dumps(result, indent=2)
        )

        from rclpy.serialization import serialize_message

        Path("behavior_path.cdr").write_bytes(
            serialize_message(msg)
        )

        print("BEHAVIOR PATH:", result)
        print("INT91B BEHAVIOR PATH GENERATION PASS")

        return result

    finally:
        for p in children:
            if p.poll() is None:
                p.terminate()

        for p in children:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()

        for log in logs:
            log.close()
