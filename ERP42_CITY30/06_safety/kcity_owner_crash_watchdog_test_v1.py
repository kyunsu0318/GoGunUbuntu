#!/usr/bin/env python3
import sys
import time
import signal
import subprocess
import tempfile
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from kcity_output_owner_lock_v1 import acquire, release

ROOT = Path.home() / "morai_ws/tools"
SOURCE = ROOT / "kcity_shadow_owner_integrated_v1.py"
SHADOW = "/morai/kcity/arbiter/shadow_ctrl_cmd_v2"
DIAG = "/morai/kcity/arbiter/shadow_v2/diagnostic"


class CrashWatchdog(Node):
    def __init__(self):
        super().__init__("kcity_owner_crash_watchdog_test")
        self.count = 0
        self.last_valid = None
        self.latched = False

        self.sub = self.create_subscription(
            String, DIAG, self.on_diagnostic, 10
        )

    def on_diagnostic(self, msg):
        fields = dict(
            item.split("=", 1)
            for item in msg.data.split(";")
            if "=" in item
        )

        valid = (
            fields.get("POLICY") == "BLOCK"
            and fields.get("LATCHED") == "1"
            and fields.get("CTRL_OWNERS") == "0"
            and fields.get("REAL_OUTPUT") == "OFF"
        )

        if not valid:
            self.latched = True
            return

        self.count += 1
        self.last_valid = time.monotonic()

    def check_loss(self):
        if (
            self.last_valid is not None
            and time.monotonic() - self.last_valid > 0.8
        ):
            self.latched = True

        if self.count_publishers("/ctrl_cmd") != 0:
            self.latched = True


def main():
    rclpy.init()
    node = CrashWatchdog()
    child = None

    try:
        rclpy.spin_once(node, timeout_sec=0.3)

        if (
            node.count_publishers("/ctrl_cmd") != 0
            or node.count_publishers(SHADOW) != 0
            or node.count_publishers(DIAG) != 0
        ):
            print("ABORT: EXISTING PUBLISHER")
            return 1

        fd = acquire()
        if fd is None:
            print("ABORT: OWNER LOCK BUSY")
            return 1
        release(fd)

        print("===== OWNER CRASH WATCHDOG =====")
        print("TEST PROCESS ONLY | OUTPUT OFF", flush=True)

        with tempfile.TemporaryFile(mode="w+t") as log:
            child = subprocess.Popen(
                ["/usr/bin/python3", "-u",
                 str(SOURCE), "--run"],
                stdout=log,
                stderr=subprocess.STDOUT
            )

            armed = False
            deadline = time.monotonic() + 3.0

            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)

                if child.poll() is not None:
                    break

                if (
                    node.count >= 3
                    and not node.latched
                    and node.count_publishers(SHADOW) == 1
                    and node.count_publishers("/ctrl_cmd") == 0
                ):
                    armed = True
                    break

            print("WATCHDOG_ARMED:", armed)

            if armed and child.poll() is None:
                print("TEST_OWNER: SIGKILL", flush=True)
                child.kill()
                child.wait(timeout=3)

            deadline = time.monotonic() + 2.0

            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                node.check_loss()

                if node.latched:
                    break

            fd = acquire()
            lock_recovered = fd is not None
            if fd is not None:
                release(fd)

            owners = node.count_publishers("/ctrl_cmd")
            crashed = (
                child.poll() == -signal.SIGKILL
            )

            passed = (
                armed
                and crashed
                and node.latched
                and lock_recovered
                and owners == 0
            )

            print("===== FINAL RESULT =====")
            print("DIAGNOSTIC_MESSAGES:", node.count)
            print("TEST_OWNER_CRASHED:", crashed)
            print("LINK_LOSS_LATCHED:", node.latched)
            print("LOCK_RELEASED_AFTER_CRASH:", lock_recovered)
            print("CTRL_PUBLISHERS:", owners)
            print("STOP_REQUEST: DRYRUN_ONLY")
            print("REAL_BRAKE: NOT TESTED")
            print("CRASH_WATCHDOG_TEST:",
                  "PASS" if passed else "CHECK_REQUIRED")

            if not passed:
                log.seek(0)
                print("SOURCE_LOG:", log.read()[-1200:])

            return 0 if passed else 1

    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()

        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
