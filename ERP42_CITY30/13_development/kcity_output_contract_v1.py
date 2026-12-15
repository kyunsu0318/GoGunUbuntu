#!/usr/bin/env python3
"""K-City phase-1 integrated decision contract.

PURE PYTHON. It NEVER creates a ROS publisher, moves a vehicle, or grants
actuation authority. A BLOCK decision is not an active brake command.
"""
from dataclasses import dataclass
from typing import Tuple

@dataclass(frozen=True)
class Snapshot:
    # The phase-1 integration has no live approval path by design.
    live_authorized: bool = False
    simulator_only: bool = False
    exclusive_owner: bool = False
    ctrl_publishers: int = 0
    stop_received: bool = False
    stop_fresh: bool = False
    stop_requested: bool = True
    stop_latched: bool = True
    watchdog_alive: bool = False
    watchdog_fresh: bool = False
    guard_heartbeat_progressing: bool = False
    guard_heartbeat_fresh: bool = False
    guard_check_ready: bool = False
    gate_unpaused_fresh: bool = False
    operation_active_fresh: bool = False
    candidate_fresh: bool = False
    candidate_valid: bool = False

@dataclass(frozen=True)
class Decision:
    eligible: bool
    action: str
    blockers: Tuple[str, ...]


def decide(s: Snapshot) -> Decision:
    """Only expresses why driving is *ineligible* or logically eligible.

    It does NOT issue a brake: a ROS process can crash, and suppressing a
    command does not guarantee a moving simulator will stop.
    """
    problems = []
    if not s.simulator_only:
        problems.append('SIM_ONLY_NOT_CONFIRMED')
    if not s.live_authorized:
        problems.append('LIVE_AUTHORITY_NOT_IMPLEMENTED')
    if not s.exclusive_owner:
        problems.append('OUTPUT_LOCK_NOT_HELD')
    if s.ctrl_publishers != 1:
        problems.append('SINGLE_WRITER_NOT_ESTABLISHED')
    if not s.stop_received or not s.stop_fresh:
        problems.append('STOP_STATUS_MISSING_OR_STALE')
    if s.stop_requested:
        problems.append('STOP_REQUESTED')
    if s.stop_latched:
        problems.append('STOP_LATCHED')
    if not (s.watchdog_alive and s.watchdog_fresh):
        problems.append('WATCHDOG_NOT_FRESH_ALIVE')
    if not (s.guard_heartbeat_progressing and s.guard_heartbeat_fresh):
        problems.append('GUARD_HEARTBEAT_NOT_ADVANCING')
    if not s.guard_check_ready:
        problems.append('SAFETY_GUARD_NOT_READY')
    if not s.gate_unpaused_fresh:
        problems.append('GATE_NOT_VERIFIED_FRESH_UNPAUSED')
    if not s.operation_active_fresh:
        problems.append('OPERATION_NOT_VERIFIED_FRESH_ACTIVE')
    if not (s.candidate_fresh and s.candidate_valid):
        problems.append('CANDIDATE_INVALID_OR_STALE')
    if problems:
        return Decision(False, 'INHIBIT_ONLY', tuple(problems))
    # This logical state is impossible in the currently deployed project.
    # It is NOT a permission to create or use /ctrl_cmd publishers.
    return Decision(True, 'ELIGIBLE_IN_THEORY_NOT_ARMED', ())
