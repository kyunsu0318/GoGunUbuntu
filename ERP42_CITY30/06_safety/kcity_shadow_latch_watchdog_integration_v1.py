#!/usr/bin/env python3
import os
import sys
import time
import json
import fcntl
import signal
import secrets
import tempfile
import subprocess
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from kcity_output_owner_lock_v1 import acquire, release
from kcity_output_arbiter_shadow_v2 import (
    ShadowArbiterV2, SHADOW
)


def atomic(path, obj):
    tmp = path.with_suffix(".tmp")
    with tmp.open("w") as f:
        json.dump(obj, f)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def read(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def with_state_lock(root, action):
    fd = os.open(
        str(root / "state_mutex.lock"),
        os.O_RDWR | os.O_CREAT, 0o600
    )
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        return action()
    finally:
        fcntl.flock(fd, fcntl.LOCK_UN)
        os.close(fd)


def claim(root, token):
    def change():
        path = root / "state.json"
        state = read(path)

        if state != {
            "status": "TEST_ONLY_ALLOWED",
            "token": token
        }:
            return False

        atomic(path, {
            "status": "CLAIMED",
            "token": token,
            "pid": os.getpid()
        })
        return True

    return with_state_lock(root, change)


def block(root, token):
    def change():
        path = root / "state.json"
        state = read(path)

        if state.get("token") != token:
            return False

        if state.get("status") == "BLOCKED":
            return True

        if state.get("status") != "CLAIMED":
            return False

        atomic(path, {
            "status": "BLOCKED",
            "token": token,
            "pid": state.get("pid"),
            "reason": "OWNER_HEARTBEAT_LOSS"
        })
        return True

    return with_state_lock(root, change)


def permitted(root, token, pid):
    state = read(root / "state.json")
    lease = read(root / "watchdog_lease.json")

    return (
        state.get("status") == "CLAIMED"
        and state.get("token") == token
        and state.get("pid") == pid
        and lease.get("token") == token
        and time.monotonic()
            - lease.get("monotonic", -1e9) < 0.6
    )


class TestOwner(ShadowArbiterV2):
    def __init__(self, root, token):
        self.root = root
        self.token = token
        self.owner_pid = os.getpid()
        super().__init__()

        topic = (
            f"/morai/kcity/test_latch/"
            f"{token}/heartbeat"
        )

        self.hb = self.create_publisher(
            String, topic, 10
        )
        self.create_timer(
            0.1, self.emit_heartbeat
        )

    def allowed(self):
        return (
            permitted(
                self.root,
                self.token,
                self.owner_pid
            )
            and self.count_publishers(
                "/ctrl_cmd"
            ) == 0
        )

    def tick(self):
        if self.allowed():
            super().tick()
        else:
            self.owner_fault = True

    def emit_heartbeat(self):
        if self.allowed():
            msg = String()
            msg.data = (
                f"{self.token}:{self.owner_pid}"
            )
            self.hb.publish(msg)


def run_owner(root, token):
    fd = acquire()

    if fd is None:
        print(
            "OWNER_START: BLOCKED_BY_OS_LOCK",
            flush=True
        )
        return 2

    node = None

    try:
        if not claim(root, token):
            print(
                "OWNER_START: "
                "BLOCKED_BY_PERSISTENT_CLAIM",
                flush=True
            )
            return 3

        if not permitted(
            root, token, os.getpid()
        ):
            print(
                "OWNER_START: "
                "BLOCKED_BY_WATCHDOG_LEASE",
                flush=True
            )
            return 4

        rclpy.init()
        node = TestOwner(root, token)

        print(
            "OWNER_START: SHADOW_ONLY",
            flush=True
        )

        while rclpy.ok():
            rclpy.spin_once(
                node, timeout_sec=0.1
            )

        return 0

    finally:
        if node is not None:
            node.destroy_node()
            rclpy.try_shutdown()

        release(fd)


class TestWatcher(Node):
    def __init__(self, root, token):
        super().__init__(
            "kcity_test_latch_watchdog"
        )

        self.root = root
        self.token = token
        self.count = 0
        self.last = None
        self.armed = False

        topic = (
            f"/morai/kcity/test_latch/"
            f"{token}/heartbeat"
        )

        self.sub = self.create_subscription(
            String,
            topic,
            self.on_hb,
            10
        )

    def on_hb(self, msg):
        state = read(
            self.root / "state.json"
        )

        expected = (
            f"{self.token}:"
            f"{state.get('pid')}"
        )

        if (
            state.get("status") == "CLAIMED"
            and msg.data == expected
        ):
            self.count += 1
            self.last = time.monotonic()

            if (
                self.count >= 3
                and not self.armed
            ):
                self.armed = True
                (
                    self.root / "watch_armed"
                ).write_text("YES")


def run_watcher(root, token):
    rclpy.init()
    node = TestWatcher(root, token)

    try:
        atomic(
            root / "watchdog_lease.json",
            {
                "token": token,
                "monotonic": time.monotonic()
            }
        )

        (
            root / "watch_ready"
        ).write_text("READY")

        print(
            "WATCHDOG_READY: True",
            flush=True
        )

        deadline = (
            time.monotonic() + 12
        )

        while time.monotonic() < deadline:
            rclpy.spin_once(
                node, timeout_sec=0.05
            )

            atomic(
                root / "watchdog_lease.json",
                {
                    "token": token,
                    "monotonic": time.monotonic()
                }
            )

            if (
                node.armed
                and time.monotonic()
                    - node.last > 0.8
            ):
                blocked = block(root, token)

                print(
                    "WATCHDOG_VALID_HEARTBEATS:",
                    node.count
                )
                print(
                    "WATCHDOG_PERSISTED_BLOCK:",
                    blocked
                )

                return 0 if blocked else 1

        print(
            "WATCHDOG_TIMEOUT_"
            "WITHOUT_CONFIRMED_LOSS"
        )
        return 1

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def wait_for(path, timeout, processes):
    deadline = (
        time.monotonic() + timeout
    )

    while time.monotonic() < deadline:
        if path.exists():
            return True

        if any(
            p.poll() is not None
            for p in processes
        ):
            return False

        time.sleep(0.05)

    return False


def self_test():
    print(
        "===== SHADOW LATCH WATCHDOG =====",
        flush=True
    )
    print(
        "TEST ONLY | REAL OUTPUT OFF",
        flush=True
    )

    rclpy.init()
    probe = Node(
        "kcity_latch_integration_probe"
    )

    owner = None
    watcher = None

    try:
        rclpy.spin_once(
            probe, timeout_sec=0.2
        )

        if (
            probe.count_publishers(
                "/ctrl_cmd"
            ) != 0
            or probe.count_publishers(
                SHADOW
            ) != 0
        ):
            print(
                "ABORT: EXISTING PUBLISHER"
            )
            return 1

        test_fd = acquire()

        if test_fd is None:
            print(
                "ABORT: OWNER LOCK BUSY"
            )
            return 1

        release(test_fd)

        with tempfile.TemporaryDirectory(
            prefix="kcity-integrated-test-"
        ) as dirname:

            root = Path(dirname)
            token = secrets.token_hex(6)

            atomic(
                root / "state.json",
                {
                    "status": "TEST_ONLY_ALLOWED",
                    "token": token
                }
            )

            with tempfile.TemporaryFile(
                mode="w+t"
            ) as log:

                watcher = subprocess.Popen(
                    [
                        sys.executable,
                        __file__,
                        "--watcher",
                        dirname,
                        token
                    ],
                    stdout=log,
                    stderr=subprocess.STDOUT
                )

                ready = wait_for(
                    root / "watch_ready",
                    5,
                    [watcher]
                )

                print(
                    "WATCHDOG_READY:",
                    ready,
                    flush=True
                )

                if not ready:
                    return 1

                owner = subprocess.Popen(
                    [
                        sys.executable,
                        __file__,
                        "--owner",
                        dirname,
                        token
                    ],
                    stdout=log,
                    stderr=subprocess.STDOUT
                )

                armed = wait_for(
                    root / "watch_armed",
                    8,
                    [owner, watcher]
                )

                print(
                    "WATCHDOG_ARMED:",
                    armed,
                    flush=True
                )

                if not armed:
                    return 1

                rclpy.spin_once(
                    probe, timeout_sec=0.1
                )

                shadow_active = (
                    probe.count_publishers(
                        SHADOW
                    ) == 1
                )

                print(
                    "SHADOW_OWNER_ACTIVE:",
                    shadow_active
                )

                if not shadow_active:
                    return 1

                owner.kill()
                owner.wait(timeout=3)

                killed = (
                    owner.returncode
                    == -signal.SIGKILL
                )

                print(
                    "TEST_OWNER_SIGKILL:",
                    killed,
                    flush=True
                )

                # 감시기가 BLOCKED 기록 전이어도
                # 이미 소비한 허가는 재사용할 수 없다.
                early = subprocess.run(
                    [
                        sys.executable,
                        __file__,
                        "--owner",
                        dirname,
                        token
                    ],
                    capture_output=True,
                    text=True,
                    timeout=3
                )

                early_block = (
                    early.returncode == 3
                )

                print(
                    "RESTART_BLOCKED_IMMEDIATELY:",
                    early_block,
                    flush=True
                )

                try:
                    watcher.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    print(
                        "WATCHDOG_TIMEOUT"
                    )

                state = read(
                    root / "state.json"
                )

                persisted = (
                    watcher.poll() == 0
                    and state.get(
                        "status"
                    ) == "BLOCKED"
                    and state.get(
                        "reason"
                    ) == "OWNER_HEARTBEAT_LOSS"
                )

                print(
                    "WATCHDOG_BLOCK_PERSISTED:",
                    persisted
                )

                later = subprocess.run(
                    [
                        sys.executable,
                        __file__,
                        "--owner",
                        dirname,
                        token
                    ],
                    capture_output=True,
                    text=True,
                    timeout=3
                )

                later_block = (
                    later.returncode == 3
                )

                ctrl = (
                    probe.count_publishers(
                        "/ctrl_cmd"
                    )
                )

                print(
                    "RESTART_BLOCKED_AFTER_LATCH:",
                    later_block
                )
                print(
                    "CTRL_PUBLISHERS:",
                    ctrl
                )

                passed = all([
                    armed,
                    shadow_active,
                    killed,
                    early_block,
                    persisted,
                    later_block,
                    ctrl == 0
                ])

                print(
                    "INTEGRATION_TEST:",
                    "PASS"
                    if passed
                    else "CHECK_REQUIRED"
                )

                if not passed:
                    log.seek(0)
                    print(
                        "CHILD_LOG:",
                        log.read()[-1600:]
                    )

                print(
                    "ACTUATOR: OUTPUT OFF"
                )
                print(
                    "REAL_BRAKE: NOT TESTED"
                )

                return 0 if passed else 1

    finally:
        for process in (owner, watcher):
            if (
                process is not None
                and process.poll() is None
            ):
                process.terminate()

                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()

        probe.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    if (
        len(sys.argv) == 2
        and sys.argv[1] == "--self-test"
    ):
        sys.exit(self_test())

    if (
        len(sys.argv) == 4
        and sys.argv[1] == "--owner"
    ):
        sys.exit(
            run_owner(
                Path(sys.argv[2]),
                sys.argv[3]
            )
        )

    if (
        len(sys.argv) == 4
        and sys.argv[1] == "--watcher"
    ):
        sys.exit(
            run_watcher(
                Path(sys.argv[2]),
                sys.argv[3]
            )
        )

    print("Use --self-test")
    sys.exit(1)
