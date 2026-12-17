import json
import math
import time
import subprocess
from pathlib import Path
from uuid import uuid4

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy

from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import AccelWithCovarianceStamped
from autoware_map_msgs.msg import LaneletMapBin
from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint

from autoware_perception_msgs.msg import (
    PredictedObjects,
    PredictedObject,
    PredictedPath,
    ObjectClassification,
    Shape,
    TrafficLightGroupArray
)

from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
import struct
from copy import deepcopy
from autoware_internal_planning_msgs.msg import VelocityLimit


def run(n, tick):

    fixture = json.loads(Path("fixture.json").read_text())
    start = fixture["start"]

    assert fixture["test_only"]
    assert not fixture["driving_permitted"]

    x, y, z = start["x"], start["y"], start["z"]
    yaw = start["yaw"]

    ux, uy = math.cos(yaw), math.sin(yaw)

    obstacle_s = 28.0
    children = []
    logs = []

    try:
        # 기존 지도 노드를 독립 도메인에서 재사용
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
                    "/int88/input/vector_map"
                ).replace("/int25", "/int88")
                 .replace("/int30", "/int88")
                for a in matches[0]
            ]

            f = open(exe+".log", "w")
            logs.append(f)

            children.append(subprocess.Popen(
                args, stdout=f, stderr=subprocess.STDOUT
            ))

        maps = []
        outputs = []
        limits = []

        limit_sub = n.create_subscription(
            VelocityLimit,
            "/int88/output/velocity_limit",
            lambda m: limits.append({
                "sender": str(getattr(m, "sender", "")),
                "max_velocity": float(m.max_velocity)
            }),
            10
        )

        map_sub = n.create_subscription(
            LaneletMapBin,
            "/int88/input/vector_map",
            maps.append,
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
        )

        out_sub = n.create_subscription(
            Trajectory,
            "/int88/output/trajectory",
            lambda m: outputs.append((time.monotonic(), m)),
            10
        )

        pubs = {}

        for key, typ in [
            ("trajectory", Trajectory),
            ("odom", Odometry),
            ("acceleration", AccelWithCovarianceStamped),
            ("objects", PredictedObjects),
            ("pointcloud", PointCloud2),
            ("traffic_signals", TrafficLightGroupArray),
            ("occupancy_grid", OccupancyGrid)
        ]:
            pubs[key] = n.create_publisher(
                typ, "/int88/input/"+key, 10
            )

        def check():
            for p in children:
                assert p.poll() is None, "MAP PROCESS EXITED"
            tick()

        end = time.monotonic()+45

        while not maps and time.monotonic() < end:
            check()

        assert maps, "MAP NOT RECEIVED"

        print("VECTOR MAP RECEIVED")

        object_uuid = list(uuid4().bytes)

        def pose_at(p, s):
            p.position.x = x+s*ux
            p.position.y = y+s*uy
            p.position.z = z
            p.orientation.z = math.sin(yaw/2)
            p.orientation.w = math.cos(yaw/2)

        def publish(blocked):

            stamp = n.get_clock().now().to_msg()
            header = Header(stamp=stamp, frame_id="map")

            od = Odometry()
            od.header = header
            od.child_frame_id = "base_link"
            pose_at(od.pose.pose, 0.0)

            # 실제 차량이 아닌 시험용 속도
            od.twist.twist.linear.x = 6.0
            pubs["odom"].publish(od)

            acc = AccelWithCovarianceStamped()
            acc.header = header
            pubs["acceleration"].publish(acc)

            objects = PredictedObjects()
            objects.header = header

            if blocked:
                obj = PredictedObject()
                obj.object_id.uuid = object_uuid
                obj.existence_probability = 1.0

                cls = ObjectClassification()
                cls.label = ObjectClassification.CAR
                cls.probability = 1.0
                obj.classification = [cls]

                pose = obj.kinematics.initial_pose_with_covariance.pose
                pose_at(pose, obstacle_s)

                if blocked == "side":
                    pose.position.x -= 2.35*uy
                    pose.position.y += 2.35*ux

                object_speed = 4.2 if blocked == "cruise" else 0.0

                obj.kinematics.initial_twist_with_covariance.twist.linear.x = object_speed
                pose.position.z += 0.75

                obj.shape.type = Shape.BOUNDING_BOX
                obj.shape.dimensions.x = 4.0
                obj.shape.dimensions.y = 1.8
                obj.shape.dimensions.z = 1.5

                predicted = PredictedPath()
                predicted.path = []

                for i in range(20):
                    future_pose = deepcopy(pose)
                    future_pose.position.x += object_speed*i*0.5*ux
                    future_pose.position.y += object_speed*i*0.5*uy
                    predicted.path.append(future_pose)
                predicted.time_step.nanosec = 500000000
                predicted.confidence = 1.0

                obj.kinematics.predicted_paths = [predicted]
                objects.objects = [obj]

            pubs["objects"].publish(objects)

            # 경로 외부의 시험용 포인트 1개
            cloud = PointCloud2()
            cloud.header = header
            cloud.height = 1
            cloud.width = 1
            cloud.fields = [
                PointField(
                    name=k, offset=i*4,
                    datatype=PointField.FLOAT32,
                    count=1
                )
                for i,k in enumerate(("x","y","z"))
            ]

            cloud.point_step = 12
            cloud.row_step = 12
            cloud.is_dense = True

            cloud.data = struct.pack(
                "<fff",
                x-80*uy,
                y+80*ux,
                z+1
            )

            pubs["pointcloud"].publish(cloud)

            signals = TrafficLightGroupArray()

            if hasattr(signals, "stamp"):
                signals.stamp = stamp

            if hasattr(signals, "header"):
                signals.header = header

            pubs["traffic_signals"].publish(signals)

            grid = OccupancyGrid()
            grid.header = header
            grid.info.resolution = 1.0
            grid.info.width = 200
            grid.info.height = 200
            grid.info.origin.position.x = x-100
            grid.info.origin.position.y = y-100
            grid.info.origin.orientation.w = 1.0
            grid.data = [0]*40000

            pubs["occupancy_grid"].publish(grid)

            traj = Trajectory()
            traj.header = header

            for i in range(121):
                p = TrajectoryPoint()
                pose_at(p.pose, i*0.5)

                p.longitudinal_velocity_mps = (
                    7.0 if i < 120 else 0.0
                )

                traj.points.append(p)

            pubs["trajectory"].publish(traj)

        def phase(blocked, seconds):

            outputs.clear()
            end = time.monotonic()+seconds

            while time.monotonic() < end:
                publish(blocked)

                until = time.monotonic()+0.1
                while time.monotonic() < until:
                    check()

            assert len(outputs) >= 3, "INSUFFICIENT OUTPUT"

            received_at, msg = outputs[-1]

            assert time.monotonic()-received_at < 2
            assert msg.header.frame_id == "map"
            assert len(msg.points) > 1

            result = []

            for p in msg.points:
                pos = p.pose.position

                s = (pos.x-x)*ux+(pos.y-y)*uy
                v = p.longitudinal_velocity_mps

                assert math.isfinite(s)
                assert math.isfinite(v)

                result.append({
                    "s": s,
                    "velocity_mps": v
                })

            return result


        def collect(mode, seconds):
            limits.clear()
            points = phase(mode, seconds)

            return {
                "points": points,
                "velocity_limits": list(limits)
            }

        print("=== BASELINE ===")
        baseline = collect(False, 8)

        print("=== SIDE OBSTACLE SLOWDOWN ===")
        side = collect("side", 10)

        print("=== CLEAR SCENE ===")
        cleared = collect(False, 6)

        print("=== MOVING FRONT VEHICLE ===")
        cruise = collect("cruise", 10)

        reductions = []

        for point in side["points"]:
            if not 15 <= point["s"] <= 38:
                continue

            ref = min(
                baseline["points"],
                key=lambda p: abs(p["s"]-point["s"])
            )

            if abs(ref["s"]-point["s"]) <= 0.75:
                reductions.append(
                    ref["velocity_mps"]-point["velocity_mps"]
                )

        reduction = max(reductions, default=0.0)

        early_stop = any(
            2 < p["s"] < 40
            and abs(p["velocity_mps"]) < 0.05
            for p in side["points"]
        )

        cruise_limits = [
            v["max_velocity"]
            for v in cruise["velocity_limits"]
            if "cruise" in v["sender"].lower()
            and math.isfinite(v["max_velocity"])
        ]

        cruise_min = min(cruise_limits, default=None)

        slow_pass = reduction > 0.3 and not early_stop

        cruise_pass = (
            cruise_min is not None
            and 0.0 < cruise_min < 7.0
        )

        report = {
            "baseline": baseline,
            "side_obstacle": side,
            "cleared": cleared,
            "moving_obstacle": cruise,
            "max_slowdown_mps": reduction,
            "side_early_stop": early_stop,
            "cruise_limit_mps": cruise_min,
            "slowdown_pass": slow_pass,
            "cruise_pass": cruise_pass,
            "synthetic_inputs": True,
            "test_only": True,
            "driving_permitted": False
        }

        Path("obstacle_report.json").write_text(
            json.dumps(report, indent=2)
        )

        print("SLOWDOWN REDUCTION MPS:", reduction)
        print("SIDE EARLY STOP:", early_stop)
        print("CRUISE VELOCITY LIMIT:", cruise_min)
        print("VELOCITY LIMIT MESSAGES:",
              cruise["velocity_limits"][-5:])

        print("SLOWDOWN:", "PASS" if slow_pass else "NOT VERIFIED")
        print("CRUISE:", "PASS" if cruise_pass else "NOT VERIFIED")

        assert slow_pass and cruise_pass, "RESPONSE CHECK INCOMPLETE"

        print("INT88 OFFLINE PASS")

        return {
            "slowdown_pass": slow_pass,
            "cruise_pass": cruise_pass,
            "max_slowdown_mps": reduction,
            "cruise_limit_mps": cruise_min
        }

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

        for f in logs:
            f.close()
