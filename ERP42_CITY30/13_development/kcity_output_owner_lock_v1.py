#!/usr/bin/env python3
import os
import sys
import fcntl
import subprocess
from pathlib import Path

import rclpy
from rclpy.node import Node

LOCK_DIR = Path.home() / "morai_ws/state"
LOCK_FILE = LOCK_DIR / "kcity_output_owner.lock"


def acquire():
    LOCK_DIR.mkdir(parents=True, exist_ok=True)

    fd = os.open(
        str(LOCK_FILE),
        os.O_CREAT | os.O_RDWR,
        0o600
    )

    try:
        fcntl.flock(
            fd,
            fcntl.LOCK_EX | fcntl.LOCK_NB
        )
        return fd
    except BlockingIOError:
        os.close(fd)
        return None


def release(fd):
    if fd is not None:
        fcntl.flock(fd, fcntl.LOCK_UN)
        os.close(fd)


def ctrl_publishers():
    rclpy.init()
    node = Node("kcity_owner_lock_graph_probe")

    try:
        rclpy.spin_once(node, timeout_sec=0.2)
        return node.count_publishers("/ctrl_cmd")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def probe():
    fd = acquire()

    if fd is None:
        print("LOCK_PROBE: BUSY")
        return 2

    try:
        print("LOCK_PROBE: ACQUIRED")
        return 0
    finally:
        release(fd)


def self_test():
    print("===== OUTPUT OWNER LOCK V1 =====")
    print("MODE: OFFLINE OWNERSHIP TEST")

    before = ctrl_publishers()
    print("CTRL_PUBLISHERS_BEFORE:", before)

    if before != 0:
        print("ABORT: REAL CTRL PUBLISHER EXISTS")
        return 1

    fd = acquire()

    if fd is None:
        print("ABORT: OUTPUT LOCK ALREADY HELD")
        return 1

    busy_ok = False
    try:
        print("OWNER_A_LOCK: ACQUIRED")

        competitor = subprocess.run(
            [sys.executable, __file__, "--probe"],
            capture_output=True,
            text=True,
            timeout=5
        )

        print("OWNER_B:", competitor.stdout.strip())
        busy_ok = (
            competitor.returncode == 2
            and "BUSY" in competitor.stdout
        )

    finally:
        release(fd)
        print("OWNER_A_LOCK: RELEASED")

    after_release = subprocess.run(
        [sys.executable, __file__, "--probe"],
        capture_output=True,
        text=True,
        timeout=5
    )

    print("OWNER_AFTER_RELEASE:",
          after_release.stdout.strip())

    released_ok = (
        after_release.returncode == 0
        and "ACQUIRED" in after_release.stdout
    )

    after = ctrl_publishers()
    print("CTRL_PUBLISHERS_AFTER:", after)

    passed = (
        busy_ok
        and released_ok
        and before == 0
        and after == 0
    )

    print("DUPLICATE_OWNER_BLOCKED:", busy_ok)
    print("LOCK_REACQUIRED_AFTER_RELEASE:", released_ok)
    print("REAL_CTRL_OUTPUT: OFF")
    print("OWNER_LOCK_TEST:",
          "PASS" if passed else "CHECK_REQUIRED")

    return 0 if passed else 1


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--probe":
        sys.exit(probe())
    elif len(sys.argv) == 2 and sys.argv[1] == "--self-test":
        sys.exit(self_test())
    else:
        print("Use --self-test or --probe")
        sys.exit(1)
