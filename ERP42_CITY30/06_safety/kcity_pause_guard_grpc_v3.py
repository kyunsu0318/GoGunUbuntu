#!/usr/bin/env python3
import sys
import time
import subprocess
import tempfile

import rclpy
from std_msgs.msg import String

from kcity_pause_guard_persistent_v2 import (
    PauseGuardV2, SOURCE
)
from kcity_grpc_pause_adapter_v1 import PauseAdapter


class PauseGuardV3(PauseGuardV2):
    def __init__(self, grpc_ready):
        super().__init__()
        self.grpc_ready = grpc_ready

        self.v3_pub = self.create_publisher(
            String,
            "/morai/kcity/pause_guard_v3/diagnostic",
            10
        )
        self.create_timer(0.2, self.publish_v3)

    def publish_v3(self):
        if self.latched:
            status = "PAUSE_INTENT_LATCHED_DRYRUN"
        elif self.armed:
            status = "LINK_ACTIVE_BLOCKED"
        else:
            status = "STARTUP_BLOCK"

        msg = String()
        msg.data = (
            f"STATUS={status};"
            f"GRPC_READY={int(self.grpc_ready)};"
            f"LINK_ESTABLISHED={int(self.armed)};"
            f"LATCHED={int(self.latched)};"
            "PAUSE_CALLED=NO;"
            "CTRL_OUTPUT=OFF"
        )
        self.v3_pub.publish(msg)


def run(self_test):
    adapter = None
    node = None
    child = None

    print("===== K-CITY PAUSE GUARD V3 =====")
    print("DRYRUN ONLY | NO PAUSE RPC", flush=True)

    try:
        adapter = PauseAdapter()
        grpc_ready = adapter.connect()

        print("GRPC_CLIENT_READY:", grpc_ready)
        print(
            "PAUSE_REQUEST_TYPE:",
            type(adapter.request).__name__
        )

        if not grpc_ready:
            return 1

        rclpy.init()
        node = PauseGuardV3(grpc_ready)

        if not self_test:
            print("MONITOR_ONLY: RUNNING")
            rclpy.spin(node)
            return 0

        if node.count_publishers("/ctrl_cmd") != 0:
            print("ABORT: CTRL PUBLISHER EXISTS")
            return 1

        with tempfile.TemporaryFile(mode="w+t") as log:
            child = subprocess.Popen(
                ["/usr/bin/python3", "-u", str(SOURCE)],
                stdout=log,
                stderr=subprocess.STDOUT
            )

            deadline = time.monotonic() + 10.0

            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)

                if node.armed:
                    break
                if child.poll() is not None:
                    break

            armed = node.armed
            alive_before_stop = child.poll() is None

            print("HEARTBEAT_ESTABLISHED:", armed)
            print("CHILD_ALIVE_BEFORE_STOP:",
                  alive_before_stop)

            if armed and alive_before_stop:
                child.terminate()
                child.wait(timeout=3)

            deadline = time.monotonic() + 4.0

            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if node.latched:
                    break

            owners = node.count_publishers("/ctrl_cmd")

            passed = (
                grpc_ready
                and armed
                and alive_before_stop
                and node.latched
                and child.poll() == 0
                and owners == 0
            )

            print("===== FINAL RESULT =====")
            print("GRPC_READY:", grpc_ready)
            print("LINK_LOSS_LATCHED:", node.latched)
            print("TEST_CHILD_EXIT:", child.poll())
            print("CTRL_PUBLISHERS:", owners)
            print("PAUSE_CALLED: NO")
            print("RESUME_CALLED: NO")
            print("ACTUATOR: OUTPUT OFF")
            print(
                "PAUSE_GUARD_V3:",
                "PASS" if passed else "CHECK_REQUIRED"
            )
            print("REAL_SIM_PAUSE: NOT VERIFIED")

            if not passed:
                log.seek(0)
                print("CHILD_LOG:", log.read()[-1500:])

            return 0 if passed else 1

    except Exception as exc:
        print("V3_ERROR:", type(exc).__name__)
        print("DETAIL:", str(exc)[:500])
        return 1

    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()

        if node is not None:
            node.destroy_node()
            rclpy.try_shutdown()

        if adapter is not None:
            adapter.close()


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--self-test":
        sys.exit(run(True))
    elif len(sys.argv) == 2 and sys.argv[1] == "--monitor":
        sys.exit(run(False))
    else:
        print("Usage: --self-test or --monitor")
        sys.exit(1)
