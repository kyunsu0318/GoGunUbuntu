#!/usr/bin/env python3
"""Cross-transport lease. OFFLINE TEST ONLY."""
import fcntl
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class SafetySnapshot:
    morai_mode: int
    supervisor_ready: bool
    supervisor_fresh: bool
    independent_brake_verified: bool
    stop_requested: bool
    gate_paused: bool
    operation_autonomous: bool


def can_drive(s):
    return (
        s.morai_mode == 3
        and s.supervisor_ready
        and s.supervisor_fresh
        and s.independent_brake_verified
        and not s.stop_requested
        and not s.gate_paused
        and s.operation_autonomous
    )


class SharedOutputLease:
    def __init__(self, lock_path):
        self.lock_path = Path(lock_path)
        self.fd = None

    def acquire(self):
        if self.fd is not None:
            raise RuntimeError("LEASE_ALREADY_HELD")

        self.lock_path.parent.mkdir(
            parents=True, exist_ok=True
        )
        fd = os.open(
            str(self.lock_path),
            os.O_CREAT | os.O_RDWR, 0o600
        )

        try:
            fcntl.flock(
                fd, fcntl.LOCK_EX | fcntl.LOCK_NB
            )
        except BlockingIOError:
            os.close(fd)
            return False

        self.fd = fd
        return True

    def release(self):
        if self.fd is not None:
            fcntl.flock(self.fd, fcntl.LOCK_UN)
            os.close(self.fd)
            self.fd = None


def guarded_publish(snapshot, lease, sender):
    if not can_drive(snapshot):
        return "BLOCKED_SAFETY"

    if not lease.acquire():
        return "BLOCKED_OWNER_BUSY"

    try:
        if not can_drive(snapshot):
            return "BLOCKED_SAFETY"
        sender()
        return "SENT_BY_TEST_CALLBACK"
    finally:
        lease.release()


def main():
    # 가상의 모든 안전 조건 충족 상태
    safe = SafetySnapshot(
        3, True, True, True, False, False, True
    )

    # 현재 MORAI의 차단 상태를 모사한 입력
    live_like = SafetySnapshot(
        1, False, True, False, True, True, False
    )

    calls = []

    with tempfile.TemporaryDirectory(
        prefix="kcity_arbiter_test_"
    ) as folder:
        path = Path(folder) / "shared_output.lock"
        ros = SharedOutputLease(path)
        grpc = SharedOutputLease(path)

        result = guarded_publish(
            live_like, ros,
            lambda: calls.append("ros")
        )
        assert result == "BLOCKED_SAFETY"
        assert calls == []
        print("LIVE_LIKE_BLOCKED: PASS")

        assert ros.acquire()
        result = guarded_publish(
            safe, grpc,
            lambda: calls.append("grpc")
        )
        assert result == "BLOCKED_OWNER_BUSY"
        assert calls == []
        print("CROSS_TRANSPORT_EXCLUSION: PASS")
        ros.release()

        result = guarded_publish(
            safe, grpc,
            lambda: calls.append("grpc")
        )
        assert result == "SENT_BY_TEST_CALLBACK"
        assert calls == ["grpc"]
        print("LEASE_RELEASE_AND_REACQUIRE: PASS")

        result = guarded_publish(
            safe, ros,
            lambda: calls.append("ros")
        )
        assert result == "SENT_BY_TEST_CALLBACK"
        assert calls == ["grpc", "ros"]
        print("SECOND_TRANSPORT_AFTER_RELEASE: PASS")

    print("OFFLINE_SHARED_OUTPUT_CONTRACT: PASS")
    print("SIMULATOR_CONNECTED: NO")
    print("ROS_COMMAND_PUBLISHED: NO")
    print("GRPC_COMMAND_SENT: NO")


if __name__ == "__main__":
    main()
