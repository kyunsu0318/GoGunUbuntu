#!/usr/bin/env python3
import os
import sys
import json
import time
import fcntl
import signal
import tempfile
import subprocess
from pathlib import Path


def state_path(root):
    return root / "safety_state.json"


def write_state(root, status, reason):
    path = state_path(root)
    temp = root / "safety_state.tmp"

    with temp.open("w") as f:
        json.dump({
            "status": status,
            "reason": reason
        }, f)
        f.flush()
        os.fsync(f.fileno())

    os.replace(temp, path)

    directory_fd = os.open(str(root), os.O_RDONLY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)


def is_test_permitted(root):
    # 시험용 임시 디렉터리에서만 허가 가능
    if not root.name.startswith("kcity-latch-test-"):
        return False

    try:
        data = json.loads(state_path(root).read_text())
        return data.get("status") == "TEST_ONLY_ALLOWED"
    except (OSError, ValueError):
        return False


def take_lock(root):
    fd = os.open(
        str(root / "owner.lock"),
        os.O_CREAT | os.O_RDWR,
        0o600
    )
    try:
        fcntl.flock(
            fd, fcntl.LOCK_EX | fcntl.LOCK_NB
        )
        return fd
    except BlockingIOError:
        os.close(fd)
        return None


def release(fd):
    if fd is not None:
        fcntl.flock(fd, fcntl.LOCK_UN)
        os.close(fd)


def candidate(root, hold=False):
    if not is_test_permitted(root):
        print("OWNER_RESTART: BLOCKED_BY_SAFETY_LATCH")
        return 2

    fd = take_lock(root)
    if fd is None:
        print("OWNER_RESTART: BLOCKED_BY_OWNER_LOCK")
        return 3

    try:
        # 잠금 획득 직후 다시 상태 확인
        if not is_test_permitted(root):
            print("OWNER_RESTART: BLOCKED_AFTER_LOCK")
            return 2

        print("OWNER_LOCK: ACQUIRED", flush=True)

        if hold:
            (root / "owner_ready").write_text("READY")
            while True:
                time.sleep(0.2)

        return 0
    finally:
        release(fd)


def self_test():
    print("===== PERSISTENT SAFETY LATCH V1 =====")
    print("TEST ONLY | REAL OUTPUT OFF", flush=True)

    with tempfile.TemporaryDirectory(
        prefix="kcity-latch-test-"
    ) as directory:
        root = Path(directory)

        default_blocked = not is_test_permitted(root)

        # 테스트용 가상 승인 상태
        write_state(
            root, "TEST_ONLY_ALLOWED", "OFFLINE_TEST"
        )

        child = subprocess.Popen(
            [sys.executable, __file__,
             "--hold", str(root)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )

        try:
            end = time.monotonic() + 3.0
            while (
                not (root / "owner_ready").exists()
                and time.monotonic() < end
                and child.poll() is None
            ):
                time.sleep(0.05)

            owner_running = (
                (root / "owner_ready").exists()
                and child.poll() is None
            )

            print("OWNER_A_RUNNING:", owner_running)

            if not owner_running:
                print("LATCH_TEST: CHECK_REQUIRED")
                return 1

            child.kill()
            child.wait(timeout=3)

            crashed = (
                child.returncode == -signal.SIGKILL
            )

            # 독립 감시기가 장애를 감지했다고 가정한
            # 영구 잠금 기록 단계
            write_state(
                root, "BLOCKED", "OWNER_SIGKILL"
            )

            persisted = not is_test_permitted(root)

            fd = take_lock(root)
            lock_released = fd is not None
            release(fd)

            restart = subprocess.run(
                [sys.executable, __file__,
                 "--candidate", str(root)],
                capture_output=True,
                text=True,
                timeout=3
            )

            restart_blocked = (
                restart.returncode == 2
                and "BLOCKED_BY_SAFETY_LATCH"
                in restart.stdout
            )

            print("===== FINAL RESULT =====")
            print("DEFAULT_BLOCKED:", default_blocked)
            print("OWNER_SIGKILL_CONFIRMED:", crashed)
            print("OS_LOCK_RELEASED:", lock_released)
            print("SAFETY_LATCH_PERSISTED:", persisted)
            print("RESTART_BLOCKED:", restart_blocked)
            print("ACTUATOR: OUTPUT OFF")

            passed = all([
                default_blocked, crashed,
                lock_released, persisted,
                restart_blocked
            ])

            print(
                "PERSISTENT_LATCH_TEST:",
                "PASS" if passed else "CHECK_REQUIRED"
            )

            return 0 if passed else 1

        finally:
            if child.poll() is None:
                child.kill()
                child.wait()


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--self-test":
        sys.exit(self_test())
    elif len(sys.argv) == 3 and sys.argv[1] == "--hold":
        sys.exit(candidate(Path(sys.argv[2]), True))
    elif len(sys.argv) == 3 and sys.argv[1] == "--candidate":
        sys.exit(candidate(Path(sys.argv[2])))
    else:
        print("Use --self-test")
        sys.exit(1)
