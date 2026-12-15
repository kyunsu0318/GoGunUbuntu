#!/usr/bin/env python3
import sys
import time
import subprocess
import importlib
from pathlib import Path

import grpc
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

TOPIC = "/morai/kcity/failover_diagnostic"
SOURCE = (
    Path.home() / "morai_ws/tools/kcity_failover_ros_v1.py"
)
ROOT = (
    Path.home()
    / "morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto"
)


def check_grpc_pause_client():
    sys.path.insert(0, str(ROOT))

    # 현재 설치된 protobuf 의존성 로딩 순서
    importlib.import_module("morai.common.enum_pb2")
    importlib.import_module(
        "morai.simulation.simulation_enum_pb2"
    )

    module = importlib.import_module(
        "morai.simulation.simulation_pb2_grpc"
    )

    channel = grpc.insecure_channel("127.0.0.1:7789")

    try:
        grpc.channel_ready_future(channel).result(timeout=3)
        stub = module.SimulationStub(channel)
        return callable(stub.Pause)
    finally:
        channel.close()


class PauseGuard(Node):
    def __init__(self):
        super().__init__("kcity_grpc_pause_guard_v1")

        self.valid_count = 0
        self.last_valid = None
        self.armed = False
        self.pause_intent = False
        self.previous = None

        self.sub = self.create_subscription(
            String, TOPIC, self.receive, 10
        )

        self.pub = self.create_publisher(
            String, "/morai/kcity/pause_guard/diagnostic", 10
        )

        self.create_timer(0.2, self.tick)

    def receive(self, msg):
        valid = (
            "ACTION=BLOCK_NO_OUTPUT" in msg.data
            and "LATCHED=True" in msg.data
        )

        if valid:
            self.valid_count += 1
            self.last_valid = time.monotonic()

    def tick(self):
        owners = self.count_publishers("/ctrl_cmd")
        publishers = self.count_publishers(TOPIC)

        fresh = (
            self.last_valid is not None
            and time.monotonic() - self.last_valid < 1.5
        )

        if (
            self.valid_count >= 3
            and fresh
            and publishers == 1
            and owners == 0
        ):
            self.armed = True

        # 한번 활성화된 뒤 신호가 끊기면 잠금 유지
        if self.armed and (
            not fresh or publishers != 1 or owners != 0
        ):
            self.pause_intent = True

        if owners != 0:
            self.pause_intent = True

        if self.pause_intent:
            status = "PAUSE_REQUEST_LATCHED_DRYRUN"
        elif self.armed:
            status = "LINK_ACTIVE_BLOCKED"
        else:
            status = "STARTUP_BLOCK"

        message = String()
        message.data = (
            f"STATUS={status} | "
            f"ARMED={self.armed} | "
            "PAUSE_CALLED=NO | CTRL_OUTPUT=OFF"
        )
        self.pub.publish(message)

        if status != self.previous:
            print("GUARD_STATUS:", status, flush=True)
            self.previous = status


def self_test():
    print("===== K-CITY gRPC PAUSE GUARD =====")
    print("DRY-RUN ONLY | NO PAUSE RPC", flush=True)

    try:
        grpc_ready = check_grpc_pause_client()
    except Exception as exc:
        grpc_ready = False
        print("GRPC_ERROR:", type(exc).__name__)
        print("DETAIL:", str(exc)[:300])

    print("GRPC_PAUSE_CLIENT:", grpc_ready, flush=True)

    if not grpc_ready:
        print("PAUSE_GUARD_TEST: CHECK_REQUIRED")
        return

    rclpy.init()
    node = PauseGuard()
    child = None

    try:
        if node.count_publishers("/ctrl_cmd") != 0:
            print("ABORT: CTRL PUBLISHER EXISTS")
            return

        child = subprocess.Popen(
            ["/usr/bin/python3", str(SOURCE)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )

        deadline = time.monotonic() + 18.0

        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)

            if (
                node.armed
                and node.pause_intent
                and child.poll() is not None
            ):
                break

        if child.poll() is not None:
            exit_code = child.returncode
        else:
            exit_code = None

        owners = node.count_publishers("/ctrl_cmd")

        passed = (
            grpc_ready
            and node.armed
            and node.pause_intent
            and exit_code == 0
            and owners == 0
        )

        print("===== FINAL RESULT =====")
        print("GRPC_CLIENT_READY:", grpc_ready)
        print("GUARD_ARMED:", node.armed)
        print("PAUSE_INTENT_LATCHED:", node.pause_intent)
        print("TEST_CHILD_EXIT:", exit_code)
        print("CTRL_PUBLISHERS:", owners)
        print("PAUSE_CALLED: NO")
        print("RESUME_CALLED: NO")
        print("ACTUATOR: OUTPUT OFF")
        print(
            "PAUSE_GUARD_TEST:",
            "PASS" if passed else "CHECK_REQUIRED"
        )
        print("REAL_SIMULATION_PAUSE: NOT VERIFIED")

    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    if "--self-test" in sys.argv:
        self_test()
    else:
        print("Use --self-test (dry-run only)")
