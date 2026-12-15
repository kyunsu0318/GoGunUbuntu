#!/usr/bin/env python3
import sys
import time
import math
from pathlib import Path

import rclpy

ROOT = Path.home() / "morai_ws/tools"
sys.path.insert(0, str(ROOT))

from kcity_arbiter_ros_dryrun_v2 import ArbiterV2
from kcity_grpc_pause_adapter_v1 import PauseAdapter


def main():
    print("===== MORAI REAL PAUSE TEST =====", flush=True)

    rclpy.init()
    node = ArbiterV2()
    adapter = None
    pause_attempted = False
    pause_success = False
    resume_success = False
    frozen = False
    running_again = False

    try:
        end = time.monotonic() + 2.0
        speeds = []
        positions = []
        last_rx = None

        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)

            if node.fresh("ego", 0.5):
                rx = node.data["ego"][1]
                if rx != last_rx:
                    e = node.get("ego")
                    v = e.velocity
                    p = e.position
                    speeds.append(
                        math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)*3.6
                    )
                    positions.append((p.x,p.y,p.z))
                    last_rx = rx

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
        print("MAX_SPEED_KMH:",
              round(max(speeds), 5) if speeds else "NO_DATA")
        print("POSITION_CHANGE_M:", round(drift, 5))
        print("CTRL_PUBLISHERS:", owners)

        if not safe:
            print("ABORT: SAFETY CONDITIONS NOT MET")
            return

        adapter = PauseAdapter()
        adapter.connect()

        from morai.common import type_pb2

        get_timestamp = adapter.channel.unary_unary(
            "/morai_sim_api.simulator.Simulator/GetTimestamp",
            request_serializer=lambda x: x.SerializeToString(),
            response_deserializer=type_pb2.Int64Value.FromString
        )

        def timestamp():
            return get_timestamp(
                adapter.request, timeout=2.0
            ).value

        t0 = timestamp()
        time.sleep(0.7)
        t1 = timestamp()

        print("TIMESTAMP_BEFORE:", t0, t1)

        if t1 <= t0:
            print("ABORT: SIMULATOR TIME NOT ADVANCING")
            return

        print("PAUSE_RPC: SENDING", flush=True)
        pause_attempted = True

        response = adapter.stub.Pause(
            adapter.request, timeout=3.0
        )
        print("PAUSE_RESPONSE:", response)
        pause_success = getattr(response, "status", None) == 1

        if pause_success:
            p0 = timestamp()
            time.sleep(1.5)
            p1 = timestamp()

            print("TIMESTAMP_DURING_PAUSE:", p0, p1)
            frozen = p1 == p0
            print("SIM_TIME_FROZEN:", frozen)
        else:
            print("PAUSE_RESPONSE_SUCCESS: False")

    except Exception as exc:
        print("TEST_ERROR:", type(exc).__name__)
        print("DETAIL:", str(exc)[:400])

    finally:
        if pause_attempted and adapter is not None:
            try:
                print("RESUME_RPC: SENDING", flush=True)
                result = adapter.stub.Resume(
                    adapter.request, timeout=3.0
                )
                print("RESUME_RESPONSE:", result)
                resume_success = (
                    getattr(result, "status", None) == 1
                )

                if resume_success and "timestamp" in locals():
                    a = timestamp()
                    time.sleep(0.7)
                    b = timestamp()
                    running_again = b > a
                    print("TIMESTAMP_AFTER_RESUME:", a, b)

            except Exception as exc:
                print("RESUME_ERROR:", str(exc)[:400])

        if adapter is not None:
            adapter.close()

        node.destroy_node()
        rclpy.try_shutdown()

        print("===== FINAL RESULT =====")
        print("PAUSE_RPC_SUCCESS:", pause_success)
        print("SIM_TIME_FROZEN:", frozen)
        print("RESUME_RPC_SUCCESS:", resume_success)
        print("SIM_TIME_RESUMED:", running_again)

        passed = (
            pause_success
            and frozen
            and resume_success
            and running_again
        )

        print("REAL_PAUSE_TEST:",
              "PASS" if passed else "CHECK_REQUIRED")
        print("CTRL_CMD_PUBLISHED_BY_TEST: NO")
        print("REAL_VEHICLE_BRAKING: NOT TESTED")


if __name__ == "__main__":
    main()
