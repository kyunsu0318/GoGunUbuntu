#!/usr/bin/env python3
import sys
import time
import subprocess
import tempfile
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

HEARTBEAT = "/morai/kcity/failover_v2/heartbeat"
DIAG = "/morai/kcity/pause_guard_v2/diagnostic"
SOURCE = (
    Path.home()
    / "morai_ws/tools/kcity_failover_persistent_v2.py"
)

class PauseGuardV2(Node):
    def __init__(self):
        super().__init__("kcity_pause_guard_v2")
        self.last_rx = None
        self.last_seq = None
        self.valid_count = 0
        self.armed = False
        self.latched = False
        self.status = "STARTUP_BLOCK"
        self.previous = None

        self.sub = self.create_subscription(
            String, HEARTBEAT, self.receive, 10
        )
        self.pub = self.create_publisher(
            String, DIAG, 10
        )
        self.create_timer(0.1, self.tick)

    def receive(self, msg):
        try:
            data = dict(
                item.split("=", 1)
                for item in msg.data.split(";")
                if "=" in item
            )
            seq = int(data["SEQ"])
            valid = (
                data["MODE"] == "DRYRUN"
                and data["POLICY"] == "BLOCK"
                and data["LATCHED"] == "1"
                and data["OUTPUT"] == "OFF"
                and data["CTRL_PUBLISHERS"] == "0"
                and (
                    self.last_seq is None
                    or seq > self.last_seq
                )
            )
        except (KeyError, ValueError):
            valid = False

        if not valid:
            self.latched = True
            return

        self.last_seq = seq
        self.last_rx = time.monotonic()
        self.valid_count += 1

    def tick(self):
        owners = self.count_publishers("/ctrl_cmd")
        publishers = self.count_publishers(HEARTBEAT)

        fresh = (
            self.last_rx is not None
            and time.monotonic() - self.last_rx < 0.8
        )

        if (
            self.valid_count >= 3
            and fresh
            and publishers == 1
            and owners == 0
            and not self.latched
        ):
            self.armed = True

        if owners != 0 or publishers > 1:
            self.latched = True

        if self.armed and (
            not fresh or publishers != 1
        ):
            self.latched = True

        if self.latched:
            self.status = "PAUSE_REQUEST_LATCHED_DRYRUN"
        elif self.armed:
            self.status = "LINK_ACTIVE_BLOCKED"
        else:
            self.status = "STARTUP_BLOCK"

        msg = String()
        msg.data = (
            f"STATUS={self.status};"
            f"LATCHED={int(self.latched)};"
            "PAUSE_CALLED=NO;"
            "CTRL_OUTPUT=OFF"
        )
        self.pub.publish(msg)

        if self.status != self.previous:
            print("GUARD_STATUS:", self.status, flush=True)
            self.previous = self.status

def self_test():
    rclpy.init()
    node = PauseGuardV2()
    child = None

    try:
        if node.count_publishers("/ctrl_cmd") != 0:
            print("ABORT: CTRL PUBLISHER EXISTS")
            return

        with tempfile.TemporaryFile(mode="w+t") as log:
            child = subprocess.Popen(
                ["/usr/bin/python3", str(SOURCE)],
                stdout=log,
                stderr=subprocess.STDOUT
            )

            deadline = time.monotonic() + 12.0

            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if node.armed or child.poll() is not None:
                    break

            was_armed = node.armed

            if was_armed and child.poll() is None:
                child.terminate()
                child.wait(timeout=3)

            deadline = time.monotonic() + 4.0

            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if node.latched:
                    break

            owners = node.count_publishers("/ctrl_cmd")

            passed = (
                was_armed
                and node.latched
                and child.returncode == 0
                and owners == 0
            )

            print("===== FINAL RESULT =====")
            print("HEARTBEAT_ARMED:", was_armed)
            print("LINK_LOSS_LATCHED:", node.latched)
            print("TEST_CHILD_EXIT:", child.poll())
            print("CTRL_PUBLISHERS:", owners)
            print("PAUSE_CALLED: NO")
            print("ACTUATOR: OUTPUT OFF")
            print(
                "PERSISTENT_GUARD_DRYRUN:",
                "PASS" if passed else "CHECK_REQUIRED"
            )

            if not passed:
                log.seek(0)
                print("CHILD_LOG:", log.read()[-1500:])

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
    elif "--monitor" in sys.argv:
        rclpy.init()
        node = PauseGuardV2()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()
    else:
        print("Use --self-test or --monitor")
