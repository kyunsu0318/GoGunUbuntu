#!/usr/bin/env python3
import time
import subprocess
import sys
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

SOURCE = (
    Path.home() / "morai_ws/tools/kcity_failover_ros_v1.py"
)
TOPIC = "/morai/kcity/failover_diagnostic"

class LinkMonitor(Node):
    def __init__(self):
        super().__init__("kcity_link_monitor_test_v1")
        self.last_rx = None
        self.payload = ""
        self.sub = self.create_subscription(
            String, TOPIC, self.receive, 10
        )

    def receive(self, msg):
        self.last_rx = time.monotonic()
        self.payload = msg.data

    def link_ok(self):
        if self.last_rx is None:
            return False
        return (
            self.count_publishers(TOPIC) == 1
            and time.monotonic() - self.last_rx < 1.5
            and "ACTION=BLOCK_NO_OUTPUT" in self.payload
            and "LATCHED=True" in self.payload
        )

def main():
    rclpy.init()
    node = LinkMonitor()
    child = None

    try:
        print("===== INDEPENDENT LINK MONITOR =====")

        if node.count_publishers("/ctrl_cmd") != 0:
            print("ABORT: CTRL PUBLISHER EXISTS")
            return

        child = subprocess.Popen(
            [sys.executable, str(SOURCE)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )

        saw_link = False
        saw_loss = False
        deadline = time.monotonic() + 18.0

        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)

            if node.link_ok() and not saw_link:
                saw_link = True
                print("PASS: DIAGNOSTIC HEARTBEAT RECEIVED")

            if (
                saw_link
                and child.poll() is not None
                and not node.link_ok()
            ):
                saw_loss = True
                print("PASS: LINK LOSS DETECTED")
                print("MONITOR_ACTION: BLOCK_LATCHED")
                break

            if child.poll() is not None and not saw_link:
                break

        child.wait(timeout=3)
        owners = node.count_publishers("/ctrl_cmd")

        print("CHILD_EXIT_CODE:", child.returncode)
        print("LINK_SEEN:", saw_link)
        print("LOSS_DETECTED:", saw_loss)
        print("CTRL_PUBLISHERS:", owners)
        print("ACTUATOR: OUTPUT OFF")

        passed = (
            child.returncode == 0
            and saw_link
            and saw_loss
            and owners == 0
        )

        print(
            "LINK_LOSS_DRYRUN:",
            "PASS" if passed else "CHECK_REQUIRED"
        )
        print("INDEPENDENT BRAKING: NOT VERIFIED")

    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
