#!/usr/bin/env python3
"""Offline stop-priority arbiter. NO VEHICLE OUTPUT."""
from dataclasses import dataclass
from enum import Enum


class Decision(str, Enum):
    DRIVE_CANDIDATE = "DRIVE_CANDIDATE"
    STOP_SELECTED = "STOP_SELECTED"
    BLOCKED_LATCHED = "BLOCKED_LATCHED"


@dataclass(frozen=True)
class Snapshot:
    morai_mode: int
    supervisor_ready: bool
    independent_brake_verified: bool
    stop_requested: bool
    gate_paused: bool
    operation_autonomous: bool
    received_at: float


class StopPriorityArbiter:
    def __init__(self, freshness_limit=0.5):
        self.freshness_limit = freshness_limit
        self.stop_latched = True
        self.last_reason = "STARTUP_UNVERIFIED"

    def safety_ok(self, s, now):
        return (
            s is not None
            and 0 <= now - s.received_at <= self.freshness_limit
            and s.morai_mode == 3
            and s.supervisor_ready
            and s.independent_brake_verified
            and not s.stop_requested
            and not s.gate_paused
            and s.operation_autonomous
        )

    def choose(self, snapshot, now, drive_candidate=False):
        if snapshot is None:
            self.stop_latched = True
            self.last_reason = "NO_SAFETY_DATA"
            return Decision.STOP_SELECTED

        if snapshot.stop_requested:
            self.stop_latched = True
            self.last_reason = "STOP_REQUEST_ACTIVE"
            return Decision.STOP_SELECTED

        if not self.safety_ok(snapshot, now):
            self.stop_latched = True
            self.last_reason = "SAFETY_UNVERIFIED"
            return Decision.STOP_SELECTED

        if self.stop_latched:
            self.last_reason = "MANUAL_RESET_REQUIRED"
            return Decision.BLOCKED_LATCHED

        if not drive_candidate:
            self.last_reason = "NO_DRIVE_CANDIDATE"
            return Decision.STOP_SELECTED

        self.last_reason = "CANDIDATE_SELECTED_OFFLINE"
        return Decision.DRIVE_CANDIDATE

    def reset_latch(self, snapshot, now, independent_approval=False):
        if not independent_approval:
            return False
        if not self.safety_ok(snapshot, now):
            return False
        self.stop_latched = False
        self.last_reason = "OFFLINE_RESET"
        return True


def snapshot(**changes):
    fields = dict(
        morai_mode=3,
        supervisor_ready=True,
        independent_brake_verified=True,
        stop_requested=False,
        gate_paused=False,
        operation_autonomous=True,
        received_at=100.0,
    )
    fields.update(changes)
    return Snapshot(**fields)


def main():
    a = StopPriorityArbiter()
    safe = snapshot()
    now = 100.1

    assert a.choose(safe, now, True) == Decision.BLOCKED_LATCHED
    print("STARTUP_FAIL_CLOSED: PASS")

    assert not a.reset_latch(safe, now)
    assert a.reset_latch(safe, now, independent_approval=True)
    assert a.choose(safe, now, True) == Decision.DRIVE_CANDIDATE
    print("OFFLINE_RESET_AND_CANDIDATE: PASS")

    stopped = snapshot(stop_requested=True)
    assert a.choose(stopped, now, True) == Decision.STOP_SELECTED
    assert a.stop_latched
    print("STOP_PRIORITY: PASS")

    assert a.choose(safe, now, True) == Decision.BLOCKED_LATCHED
    print("NO_AUTOMATIC_RESTART: PASS")

    assert a.choose(safe, 102.0, True) == Decision.STOP_SELECTED
    print("STALE_SAFETY_DATA: PASS")

    live_like = snapshot(
        morai_mode=1,
        supervisor_ready=False,
        independent_brake_verified=False,
        stop_requested=True,
        gate_paused=True,
        operation_autonomous=False,
    )
    assert a.choose(live_like, now, True) == Decision.STOP_SELECTED
    assert not a.reset_latch(
        live_like, now, independent_approval=True
    )
    print("CURRENT_BLOCKED_STATE: PASS")

    print("STOP_PRIORITY_ARBITER_V2: PASS")
    print("MOCK_SAFETY_DATA_ONLY: YES")
    print("ROS_CTRL_CMD_PUBLISHED: NO")
    print("MORAI_GRPC_COMMAND_SENT: NO")


if __name__ == "__main__":
    main()
