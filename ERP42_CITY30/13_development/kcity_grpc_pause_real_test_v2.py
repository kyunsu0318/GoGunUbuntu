#!/usr/bin/env python3
import sys
import time
import math
import grpc
import rclpy
from pathlib import Path
from rclpy.qos import qos_profile_sensor_data
from morai_ros2_msgs.msg import EgoVehicleStatus

sys.path.insert(
    0, str(Path.home() / "morai_ws/tools")
)
from kcity_arbiter_ros_dryrun_v2 import ArbiterV2
from kcity_grpc_pause_adapter_v1 import PauseAdapter

rclpy.init()
node = ArbiterV2()
adapter = None
pause_attempted = False
pause_ok = False
resume_ok = False
stamps = []

def on_ego(msg):
    stamps.append((
        msg.header.stamp.sec,
        msg.header.stamp.nanosec
    ))

sub = node.create_subscription(
    EgoVehicleStatus,
    "/ego_vehicle_status",
    on_ego,
    qos_profile_sensor_data
)

def observe(seconds):
    start = len(stamps)
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    received = stamps[start:]
    return len(received), len(set(received))

try:
    print("===== MORAI REAL PAUSE TEST V2 =====",
          flush=True)

    speeds = []
    positions = []
    last_rx = None
    deadline = time.monotonic() + 2.0

    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if not node.fresh("ego", 0.5):
            continue
        rx = node.data["ego"][1]
        if rx == last_rx:
            continue
        last_rx = rx
        e = node.get("ego")
        v = e.velocity
        p = e.position
        speeds.append(
            math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)*3.6
        )
        positions.append((p.x,p.y,p.z))

    gate = node.get("gate")
    op = node.get("op")
    owners = node.count_publishers("/ctrl_cmd")

    drift = (
        math.dist(positions[0], positions[-1])
        if len(positions) >= 2 else float("inf")
    )

    safe = (
        len(speeds) >= 10
        and all(math.isfinite(s) for s in speeds)
        and max(speeds) <= 0.2
        and math.isfinite(drift)
        and drift <= 0.05
        and node.fresh("gear", 1.0)
        and gate is not None
        and gate.data is True
        and op is not None
        and op.mode == 1
        and not op.is_autoware_control_enabled
        and owners == 0
    )

    print("PREFLIGHT:", "PASS" if safe else "FAIL")

    if not safe:
        print("ABORT: NO RPC CALLED")
    else:
        adapter = PauseAdapter()
        adapter.connect()

        print("PAUSE_RPC: SENDING", flush=True)
        pause_attempted = True

        try:
            response = adapter.stub.Pause(
                adapter.request, timeout=3.0
            )
            print("PAUSE_RESPONSE:", response)
            pause_ok = getattr(
                response, "status", None
            ) == 1

            if pause_ok:
                count, unique = observe(1.5)
                print("PAUSED_EGO_MESSAGES:", count)
                print("PAUSED_UNIQUE_STAMPS:", unique)

        except grpc.RpcError as exc:
            print("PAUSE_RPC_ERROR:", exc.code().name)
            print("DETAIL:", exc.details())

        finally:
            if pause_attempted:
                print("RESUME_RPC: SENDING", flush=True)
                try:
                    result = adapter.stub.Resume(
                        adapter.request, timeout=3.0
                    )
                    print("RESUME_RESPONSE:", result)
                    resume_ok = getattr(
                        result, "status", None
                    ) == 1
                except grpc.RpcError as exc:
                    print("RESUME_RPC_ERROR:",
                          exc.code().name)
                    print("DETAIL:", exc.details())

        if resume_ok:
            count, unique = observe(1.0)
            print("RESUMED_EGO_MESSAGES:", count)
            print("RESUMED_UNIQUE_STAMPS:", unique)

except Exception as exc:
    print("TEST_ERROR:", type(exc).__name__)
    print("DETAIL:", str(exc)[:400])

finally:
    if adapter is not None:
        adapter.close()
    node.destroy_node()
    rclpy.try_shutdown()

    print("===== FINAL RESULT =====")
    print("PAUSE_ATTEMPTED:", pause_attempted)
    print("PAUSE_RPC_SUCCESS:", pause_ok)
    print("RESUME_RPC_SUCCESS:", resume_ok)
    print("ACTUAL_PAUSE_EFFECT: REVIEW_REQUIRED")
    print("CTRL_CMD_PUBLISHED: NO")
    print("REAL_VEHICLE_BRAKING: NOT TESTED")
