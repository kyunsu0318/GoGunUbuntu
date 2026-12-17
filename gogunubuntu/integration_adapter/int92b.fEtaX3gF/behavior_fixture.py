import json
import math
import time
import subprocess
from copy import deepcopy
from uuid import uuid4
from autoware_planning_msgs.msg import Path as RosPath
from autoware_perception_msgs.msg import (
    PredictedObject, PredictedPath,
    ObjectClassification, Shape
)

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
                    "/int92b/input/vector_map"
                ).replace("/int25", "/int92b")
                 .replace("/int30", "/int92b")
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
                typ, "/int92b/input/"+key, profile
            )

        mode_pub = n.create_publisher(
            OperationModeState,
            "/int92b/test/operation_mode", qos
        )

        limit_pub = n.create_publisher(
            VelocityLimit,
            "/int92b/test/max_velocity", qos
        )

        path_sub = n.create_subscription(
            PathWithLaneId,
            "/int92b/output/path",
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

        obstacle_pose = None
        obstacle_uuid = list(uuid4().bytes)


        from collections import deque
        from rosidl_runtime_py.utilities import get_message
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rclpy.qos import ReliabilityPolicy

        debug_records = {}
        debug_counts = {}
        debug_subs = []

        def debug_callback(topic):
            def callback(msg):
                stage = (
                    "obstacle"
                    if obstacle_pose is not None
                    else "baseline"
                )

                key = stage + ":" + topic

                debug_counts[key] = debug_counts.get(key, 0) + 1

                if key not in debug_records:
                    debug_records[key] = deque(maxlen=5)

                debug_records[key].append(
                    message_to_ordereddict(msg)
                )

            return callback

        debug_topics = [
            "/int92b/behavior_path_planner/debug/avoidance_debug_message_array",
            "/int92b/behavior_path_planner/debug/static_obstacle_avoidance",
            "/int92b/behavior_path_planner/info/static_obstacle_avoidance",
            "/int92b/behavior_path_planner/virtual_wall/static_obstacle_avoidance",
            "/planning/path_candidate/static_obstacle_avoidance",
            "/planning/path_reference/static_obstacle_avoidance",
            "/planning/planning_factors/static_obstacle_avoidance",
            "/planning/cooperate_status/static_obstacle_avoidance_left",
            "/planning/cooperate_status/static_obstacle_avoidance_right",
            "/planning/auto_mode_status/static_obstacle_avoidance_left",
            "/planning/auto_mode_status/static_obstacle_avoidance_right"
        ]

        graph = dict(n.get_topic_names_and_types())

        for topic in debug_topics:
            types = graph.get(topic, [])

            if not types:
                print("DEBUG TOPIC MISSING:", topic)
                continue

            endpoints = n.get_publishers_info_by_topic(topic)

            profile = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE
            )

            if len(endpoints) == 1:
                offered = endpoints[0].qos_profile
                profile.reliability = offered.reliability
                profile.durability = offered.durability

            debug_subs.append(
                n.create_subscription(
                    get_message(types[0]),
                    topic,
                    debug_callback(topic),
                    profile
                )
            )

            print("DEBUG SUBSCRIBED:", topic)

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
            scenario.current_scenario = Scenario.LANEDRIVING
            scenario.activating_scenarios = [
                Scenario.LANEDRIVING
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

            if obstacle_pose is not None:
                obj = PredictedObject()
                obj.object_id.uuid = obstacle_uuid
                obj.existence_probability = 1.0

                cls = ObjectClassification()
                cls.label = ObjectClassification.CAR
                cls.probability = 1.0
                obj.classification = [cls]

                obj.kinematics.initial_pose_with_covariance.pose = obstacle_pose

                obj.shape.type = Shape.BOUNDING_BOX
                obj.shape.dimensions.x = 4.0
                obj.shape.dimensions.y = 1.8
                obj.shape.dimensions.z = 1.5

                predicted = PredictedPath()
                predicted.path = [
                    deepcopy(obstacle_pose) for _ in range(20)
                ]
                predicted.time_step.nanosec = 500000000
                predicted.confidence = 1.0

                obj.kinematics.predicted_paths = [predicted]
                objects.objects = [obj]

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


        baseline = msg

        poses = [p.point.pose for p in baseline.points]

        start_index = min(
            range(len(poses)),
            key=lambda i: math.hypot(
                poses[i].position.x-start["x"],
                poses[i].position.y-start["y"]
            )
        )

        distance = 0.0
        index = None

        for i in range(start_index+1, len(poses)):
            a = poses[i-1].position
            b = poses[i].position

            distance += math.hypot(b.x-a.x, b.y-a.y)

            if distance >= 25.0:
                index = i
                break

        assert index is not None, "TEST PATH TOO SHORT"

        obstacle_pose = deepcopy(poses[index])

        q = obstacle_pose.orientation

        yaw = math.atan2(
            2*(q.w*q.z+q.x*q.y),
            1-2*(q.y*q.y+q.z*q.z)
        )

        # 시험용 차량을 경로 중심에서 왼쪽으로 0.6m 배치
        obstacle_pose.position.x -= 0.6*math.sin(yaw)
        obstacle_pose.position.y += 0.6*math.cos(yaw)
        obstacle_pose.position.z += 0.75

        candidates = []

        candidate_sub = n.create_subscription(
            RosPath,
            "/planning/path_candidate/static_obstacle_avoidance",
            lambda m: candidates.append((time.monotonic(), m)),
            10
        )

        outputs.clear()

        print("=== STATIC AVOIDANCE TEST ===")
        print("OBSTACLE DISTANCE:", distance)
        print("OBSTACLE POSITION:",
              obstacle_pose.position)

        end = time.monotonic()+10

        while time.monotonic() < end:
            for proc in children:
                assert proc.poll() is None

            publish()
            tick()

        fresh = [
            m for t,m in outputs
            if time.monotonic()-t < 2
            and len(m.points) > 1
        ]

        candidate_paths = [
            m for t,m in candidates
            if time.monotonic()-t < 2
            and len(m.points) > 1
        ]

        def segment_distance(p, a, b):
            dx, dy = b[0]-a[0], b[1]-a[1]
            denominator = dx*dx+dy*dy

            if denominator == 0:
                return math.hypot(p[0]-a[0], p[1]-a[1])

            t = max(0.0, min(1.0,
                ((p[0]-a[0])*dx+(p[1]-a[1])*dy)
                / denominator
            ))

            return math.hypot(
                p[0]-a[0]-t*dx,
                p[1]-a[1]-t*dy
            )

        base_xy = [(p[0], p[1]) for p in points]

        def measure(path_points):
            shifts = []

            for p in path_points:
                v = p.pose.position

                if math.hypot(
                    v.x-obstacle_pose.position.x,
                    v.y-obstacle_pose.position.y
                ) > 15:
                    continue

                shifts.append(min(
                    segment_distance((v.x,v.y), a,b)
                    for a,b in zip(base_xy, base_xy[1:])
                ))

            return max(shifts, default=None)

        final_shift = None
        candidate_shift = None

        from rclpy.serialization import serialize_message

        if fresh:
            blocked = fresh[-1]

            final_shift = measure(
                [p.point for p in blocked.points]
            )

            Path("blocked_path.cdr").write_bytes(
                serialize_message(blocked)
            )

        if candidate_paths:
            candidate = candidate_paths[-1]

            candidate_shift = measure(candidate.points)

            Path("avoidance_candidate.cdr").write_bytes(
                serialize_message(candidate)
            )

        response = {
            "obstacle_distance_m": distance,
            "fresh_path_messages": len(fresh),
            "candidate_messages": len(candidate_paths),
            "final_path_deviation_m": final_shift,
            "candidate_deviation_m": candidate_shift,
            "synthetic_inputs": True,
            "avoidance_verified": False,
            "lane_change_verified": False,
            "driving_permitted": False
        }

        Path("avoidance_report.json").write_text(
            json.dumps(response, indent=2)
        )


        Path("avoidance_debug.json").write_text(
            json.dumps({
                "counts": debug_counts,
                "records": {
                    k: list(v)
                    for k,v in debug_records.items()
                },
                "test_only": True,
                "driving_permitted": False
            }, indent=2)
        )

        print("=== AVOIDANCE DEBUG COUNTS ===")

        for key, count in debug_counts.items():
            print(key, count)

        print("=== OBJECT AND RTC STATUS ===")

        for key, records in debug_records.items():
            if not key.startswith("obstacle:"):
                continue

            if any(t in key for t in (
                "avoidance_debug_message_array",
                "cooperate_status",
                "auto_mode_status",
                "planning_factors"
            )):
                print(key)
                print(json.dumps(records[-1])[:10000])

        print("AVOIDANCE RESPONSE:", response)
        print("INT92B RESPONSE INSPECTION COMPLETE")

        result = {
            "points": len(points),
            "length_m": length,
            "path_generated": True,
            "avoidance_response": response,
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
        print("INT92B BEHAVIOR PATH GENERATION PASS")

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
