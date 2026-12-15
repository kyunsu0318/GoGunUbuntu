#!/usr/bin/env python3
import time
import sys
import subprocess
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

TOPIC = "/morai/kcity/failover_diagnostic"
DIAG = "/morai/kcity/stop_monitor/diagnostic"


class StopMonitor(Node):
    def __init__(self):
        super().__init__("kcity_stop_monitor_v1")

        self.last_rx = None
        self.payload = ""
        self.seen_good = False
        self.stop_latched = False
        self.status = "STARTUP_BLOCK"
        self.last_status = None

        self.sub = self.create_subscription(
            String, TOPIC, self.receive, 10
        )

        self.pub = self.create_publisher(
            String, DIAG, 10
        )

        self.create_timer(0.2, self.tick)

    def receive(self, msg):
        self.last_rx = time.monotonic()
        self.payload = msg.data

    def tick(self):
        linked = (
            self.last_rx is not None
            and time.monotonic() - self.last_rx < 1.5
            and self.count_publishers(TOPIC) == 1
            and "ACTION=BLOCK_NO_OUTPUT" in self.payload
            and "LATCHED=True" in self.payload
        )

        if linked:
            self.seen_good = True

        if self.seen_good and not linked:
            self.stop_latched = True

        owners = self.count_publishers("/ctrl_cmd")

        if owners != 0:
            self.stop_latched = True

        if self.stop_latched:
            self.status = "STOP_REQUEST_LATCHED_DRYRUN"
        elif linked:
            self.status = "LINK_OK_BLOCKED"
        else:
            self.status = "STARTUP_BLOCK"

        msg = String()
        msg.data = (
            f"STATUS={self.status} | "
            f"CTRL_PUBLISHERS={owners} | "
            "ACTUATOR=OFF"
        )
        self.pub.publish(msg)

        if self.status != self.last_status:
            print("MONITOR_STATUS:", self.status, flush=True)
            self.last_status = self.status


def self_test():
    rclpy.init()
    node = StopMonitor()
    child = None

    try:
        if node.count_publishers("/ctrl_cmd") != 0:
            print("ABORT: UNEXPECTED CTRL PUBLISHER")
            return

        source = (
            Path.home()
            / "morai_ws/tools/kcity_failover_ros_v1.py"
        )

        child = subprocess.Popen(
            [sys.executable, str(source)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )

        deadline = time.monotonic() + 18.0

        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)

            if (
                node.seen_good
                and node.stop_latched
                and child.poll() is not None
            ):
                break

        child.wait(timeout=3)

        owners = node.count_publishers("/ctrl_cmd")

        passed = (
            node.seen_good
            and node.stop_latched
            and child.returncode == 0
            and owners == 0
        )

        print("===== TEST RESULT =====")
        print("LINK_RECEIVED:", node.seen_good)
        print("STOP_LATCHED:", node.stop_latched)
        print("CHILD_EXIT_CODE:", child.returncode)
        print("CTRL_PUBLISHERS:", owners)
        print("ACTUATOR: OUTPUT OFF")
        print(
            "STOP_MONITOR_DRYRUN:",
            "PASS" if passed else "CHECK_REQUIRED"
        )
        print("REAL_BRAKING: NOT VERIFIED")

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


def main():
    if "--self-test" in sys.argv:
        self_test()
        return

    rclpy.init()
    node = StopMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
