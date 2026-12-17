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
                    "/int87b/input/vector_map"
                ).replace("/int25", "/int87b")
                 .replace("/int30", "/int87b")
                for a in matches[0]
            ]

            f = open(exe+".log", "w")
            logs.append(f)

            children.append(subprocess.Popen(
                args, stdout=f, stderr=subprocess.STDOUT
            ))

        maps = []

        outputs = []
        processed = []

        from rclpy.qos import qos_profile_sensor_data

        processed_sub = n.create_subscription(
            PointCloud2,
            "/int87b/motion_velocity_planner/debug/processed_pointcloud",
            lambda m: processed.append(m.width*m.height),
            qos_profile_sensor_data
        )


        map_sub = n.create_subscription(
            LaneletMapBin,
            "/int87b/input/vector_map",
            maps.append,
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
        )

        out_sub = n.create_subscription(
            Trajectory,
            "/int87b/output/trajectory",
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
                typ, "/int87b/input/"+key, 10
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
            od.twist.twist.linear.x = 3.0
            pubs["odom"].publish(od)

            acc = AccelWithCovarianceStamped()
            acc.header = header
            pubs["acceleration"].publish(acc)

            objects = PredictedObjects()
            objects.header = header

            if False:
                obj = PredictedObject()
                obj.object_id.uuid = object_uuid
                obj.existence_probability = 1.0

                cls = ObjectClassification()
                cls.label = ObjectClassification.CAR
                cls.probability = 1.0
                obj.classification = [cls]

                pose = obj.kinematics.initial_pose_with_covariance.pose
                pose_at(pose, obstacle_s)
                pose.position.z += 0.75

                obj.shape.type = Shape.BOUNDING_BOX
                obj.shape.dimensions.x = 4.0
                obj.shape.dimensions.y = 1.8
                obj.shape.dimensions.z = 1.5

                predicted = PredictedPath()
                predicted.path = [pose for _ in range(20)]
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


            if blocked:
                points = []

                for i in range(-5, 6):
                    for j in range(-4, 5):
                        for h in (0.4, 0.8, 1.2):
                            longitudinal = obstacle_s+i*0.2
                            lateral = j*0.2

                            points.append((
                                x+longitudinal*ux-lateral*uy,
                                y+longitudinal*uy+lateral*ux,
                                z+h
                            ))

                cloud.width = len(points)
                cloud.row_step = cloud.width*12

                cloud.data = b"".join(
                    struct.pack("<fff", *v)
                    for v in points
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
                    4.0 if i < 120 else 0.0
                )

                traj.points.append(p)

            pubs["trajectory"].publish(traj)

        def phase(blocked, seconds):

            outputs.clear()
            processed.clear()
            end = time.monotonic()+seconds

            while time.monotonic() < end:
                publish(blocked)

                until = time.monotonic()+0.1
                while time.monotonic() < until:
                    check()

            print(
                "PROCESSED CLOUD:",
                "blocked=", blocked,
                "messages=", len(processed),
                "max_points=", max(processed, default=0)
            )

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

        print("=== NO OBSTACLE TEST ===")
        baseline = phase(False, 8)

        print("=== POINTCLOUD OBSTACLE TEST ===")
        blocked = phase(True, 8)

        print("=== OBSTACLE REMOVED TEST ===")
        cleared = phase(False, 8)

        def first_stop(points):
            zeros = [
                p["s"] for p in points
                if p["s"] > 2
                and abs(p["velocity_mps"]) < 0.05
            ]
            return min(zeros) if zeros else None

        base_stop = first_stop(baseline)
        block_stop = first_stop(blocked)
        clear_stop = first_stop(cleared)

        report = {
            "obstacle_position_m": obstacle_s,
            "baseline_stop_m": base_stop,
            "obstacle_stop_m": block_stop,
            "baseline": baseline,
            "blocked": blocked,
            "cleared": cleared,
            "clear_stop_m": clear_stop,
            "obstacle_source": "synthetic_pointcloud",
            "predicted_objects_empty": True,
            "synthetic_inputs": True,
            "test_only": True,
            "driving_permitted": False
        }

        Path("obstacle_report.json").write_text(
            json.dumps(report, indent=2)
        )

        print("BASELINE STOP:", base_stop)
        print("OBSTACLE POSITION:", obstacle_s)
        print("PLANNED STOP:", block_stop)

        assert base_stop is None or base_stop > obstacle_s+5, \
            "BASELINE ALREADY STOPPED"

        assert block_stop is not None, "NO OBSTACLE STOP"
        assert 2 < block_stop < obstacle_s, \
            "STOP POSITION INVALID"

        nearest = min(
            baseline,
            key=lambda p: abs(p["s"]-block_stop)
        )

        assert nearest["velocity_mps"] > 0.5, \
            "NO MEANINGFUL SPEED DIFFERENCE"

        print("CLEARED STOP:", clear_stop)

        assert clear_stop is None or clear_stop > obstacle_s+5, (
            "OBSTACLE STOP NOT CLEARED"
        )

        restored = min(
            cleared,
            key=lambda p: abs(p["s"]-block_stop)
        )

        assert restored["velocity_mps"] > 0.5, (
            "VELOCITY NOT RESTORED"
        )

        print("POINTCLOUD OBSTACLE STOP PASS")
        print("OBSTACLE REMOVAL RESPONSE PASS")
        print("INT87B OFFLINE PASS")

        return {
            "baseline_stop_m": base_stop,
            "obstacle_stop_m": block_stop,
            "obstacle_position_m": obstacle_s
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
