#!/usr/bin/env python3
import sys
import time
import subprocess
import tempfile

import rclpy
from rclpy.node import Node

from kcity_output_owner_lock_v1 import acquire, release
from kcity_output_arbiter_shadow_v2 import (
    ShadowArbiterV2, SHADOW
)


class LockedShadow(ShadowArbiterV2):
    def tick(self):
        # 다른 Shadow 발행자가 발견되면 추가 발행 차단
        if self.count_publishers(SHADOW) > 1:
            self.owner_fault = True
        super().tick()


def worker():
    fd = acquire()

    # 잠금 실패 시 ROS Publisher조차 생성하지 않음
    if fd is None:
        print("OWNER_LOCK_BUSY")
        print("SHADOW_PUBLISHED: 0")
        return 2

    node = None
    print("OWNER_LOCK_ACQUIRED", flush=True)

    try:
        rclpy.init()
        node = LockedShadow()

        deadline = time.monotonic() + 4.0

        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        owners = node.count_publishers("/ctrl_cmd")
        shadow_owners = node.count_publishers(SHADOW)
        gate = node.get("gate")
        op = node.get("op")

        blocked = (
            gate is not None
            and gate.data is True
            and op is not None
            and op.mode == 1
            and not op.is_autoware_control_enabled
        )

        passed = (
            node.sent >= 20
            and node.received >= 15
            and node.invalid == 0
            and node.drive_leaks == 0
            and not node.owner_fault
            and node.latched
            and blocked
            and owners == 0
            and shadow_owners == 1
            and node.get("supervisor") is not None
            and node.get("candidate") is not None
        )

        print("SHADOW_SENT:", node.sent)
        print("SHADOW_RECEIVED:", node.received)
        print("INVALID_MESSAGES:", node.invalid)
        print("SHADOW_PUBLISHERS:", shadow_owners)
        print("CTRL_PUBLISHERS:", owners)
        print("LOCKED_SHADOW:",
              "PASS" if passed else "FAIL")

        return 0 if passed else 1

    finally:
        if node is not None:
            node.destroy_node()
            rclpy.try_shutdown()

        release(fd)
        print("OWNER_LOCK_RELEASED", flush=True)


def self_test():
    print("===== LOCKED SHADOW INTEGRATION =====")
    print("REAL CTRL OUTPUT: OFF", flush=True)

    rclpy.init()
    probe = Node("kcity_locked_shadow_test_probe")
    child = None

    try:
        rclpy.spin_once(probe, timeout_sec=0.3)

        if (
            probe.count_publishers("/ctrl_cmd") != 0
            or probe.count_publishers(SHADOW) != 0
        ):
            print("ABORT: EXISTING CONTROL PUBLISHER")
            return 1

        with tempfile.TemporaryFile(mode="w+t") as log:
            child = subprocess.Popen(
                [sys.executable, __file__, "--run"],
                stdout=log,
                stderr=subprocess.STDOUT
            )

            deadline = time.monotonic() + 2.5
            a_active = False

            while time.monotonic() < deadline:
                rclpy.spin_once(probe, timeout_sec=0.1)

                if child.poll() is not None:
                    break

                if probe.count_publishers(SHADOW) == 1:
                    a_active = True
                    break

            print("OWNER_A_SHADOW_ACTIVE:", a_active)

            if not a_active:
                log.seek(0)
                print("OWNER_A_LOG:", log.read()[-1500:])
                return 1

            competitor = subprocess.run(
                [sys.executable, __file__, "--run"],
                capture_output=True,
                text=True,
                timeout=3
            )

            b_blocked = (
                competitor.returncode == 2
                and "OWNER_LOCK_BUSY" in competitor.stdout
                and "SHADOW_PUBLISHED: 0"
                in competitor.stdout
            )

            print("OWNER_B_BLOCKED:", b_blocked)

            ctrl_during = probe.count_publishers("/ctrl_cmd")
            shadow_during = probe.count_publishers(SHADOW)

            print("CTRL_DURING:", ctrl_during)
            print("SHADOW_DURING:", shadow_during)

            child.wait(timeout=8)

            log.seek(0)
            a_log = log.read()
            a_pass = (
                child.returncode == 0
                and "LOCKED_SHADOW: PASS" in a_log
            )

            print("OWNER_A_EXIT:", child.returncode)
            print("OWNER_A_RESULT:",
                  "PASS" if a_pass else "FAIL")

            if not a_pass:
                print("OWNER_A_LOG:", a_log[-1500:])

        # DDS의 이전 발행자 정보가 정리될 시간
        time.sleep(1.0)

        successor = subprocess.run(
            [sys.executable, __file__, "--run"],
            capture_output=True,
            text=True,
            timeout=9
        )

        c_pass = (
            successor.returncode == 0
            and "OWNER_LOCK_ACQUIRED"
            in successor.stdout
            and "LOCKED_SHADOW: PASS"
            in successor.stdout
        )

        print("OWNER_C_AFTER_RELEASE:",
              "PASS" if c_pass else "FAIL")

        if not c_pass:
            print("OWNER_C_LOG:",
                  successor.stdout[-1500:])
            print("OWNER_C_ERROR:",
                  successor.stderr[-500:])

        ctrl_final = probe.count_publishers("/ctrl_cmd")
        print("CTRL_FINAL:", ctrl_final)

        passed = (
            a_active
            and a_pass
            and b_blocked
            and c_pass
            and ctrl_during == 0
            and shadow_during == 1
            and ctrl_final == 0
        )

        print("===== FINAL RESULT =====")
        print("DUPLICATE_SHADOW_BLOCKED:", b_blocked)
        print("LOCK_HANDOVER:", c_pass)
        print("ACTUATOR: OUTPUT OFF")
        print(
            "OWNER_INTEGRATION:",
            "PASS" if passed else "CHECK_REQUIRED"
        )

        return 0 if passed else 1

    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()

        probe.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--run":
        sys.exit(worker())
    elif len(sys.argv) == 2 and sys.argv[1] == "--self-test":
        sys.exit(self_test())
    else:
        print("Use --self-test")
        sys.exit(1)
