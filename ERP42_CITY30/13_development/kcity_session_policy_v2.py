#!/usr/bin/env python3
"""MORAI-only drive-session transition policy. No ROS imports or vehicle output.

This state machine models proposed authorization transitions. It does not
issue permission to actuate a vehicle or control the real stop guard.
"""
from dataclasses import dataclass, replace
from enum import Enum


class Phase(str, Enum):
    BLOCKED = 'BLOCKED'
    PREPARED = 'PREPARED'
    READY_TO_HANDOFF = 'READY_TO_HANDOFF'
    SIM_ACTIVE = 'SIM_ACTIVE'
    FAULT_LATCHED = 'FAULT_LATCHED'


@dataclass(frozen=True)
class Inputs:
    simulated_environment_verified: bool = False
    operator_ack: bool = False
    stationary: bool = False
    gear_drive: bool = False
    gate_paused: bool = True
    operation_stopped: bool = True
    gate_fresh: bool = False
    operation_fresh: bool = False
    stop_requested: bool = True
    stop_fresh: bool = False
    stop_latched: bool = True
    watchdog_alive_fresh: bool = False
    guard_alive_fresh: bool = False
    candidate_fresh_valid: bool = False
    exclusive_writer_verified: bool = False
    brake_fallback_verified: bool = False
    ctrl_publishers: int = 0
    session_id_verified: bool = False


@dataclass(frozen=True)
class Decision:
    phase: Phase
    release_request_eligible: bool
    live_drive_eligible: bool
    reason: str


def prepare_ok(x: Inputs) -> bool:
    return all((
        x.simulated_environment_verified,
        x.operator_ack, x.stationary, x.gear_drive,
        x.gate_paused, x.operation_stopped,
        x.gate_fresh, x.operation_fresh,
        x.stop_requested, x.stop_fresh, x.stop_latched,
        x.watchdog_alive_fresh, x.guard_alive_fresh,
        x.exclusive_writer_verified, x.brake_fallback_verified,
        x.ctrl_publishers == 0, x.session_id_verified,
    ))


def handoff_ok(x: Inputs) -> bool:
    return all((
        x.simulated_environment_verified, x.operator_ack,
        x.stationary, x.gear_drive,
        not x.gate_paused, not x.operation_stopped,
        x.gate_fresh, x.operation_fresh,
        not x.stop_requested, not x.stop_latched, x.stop_fresh,
        x.watchdog_alive_fresh, x.guard_alive_fresh,
        x.candidate_fresh_valid,
        x.exclusive_writer_verified, x.brake_fallback_verified,
        x.ctrl_publishers == 1, x.session_id_verified,
    ))


def step(phase: Phase, event: str, x: Inputs) -> Decision:
    """Explicit transitions; any uncertain condition keeps live driving denied."""
    if event == 'ABORT':
        return Decision(Phase.FAULT_LATCHED, False, False, 'ABORT_LATCHED')

    if phase is Phase.FAULT_LATCHED:
        if event == 'MANUAL_RESET' and all((
            x.operator_ack, x.stationary,
            x.gate_paused, x.operation_stopped,
            x.stop_requested, x.stop_latched,
            x.ctrl_publishers == 0,
        )):
            return Decision(Phase.BLOCKED, False, False, 'MANUAL_RESET_TO_BLOCKED')
        return Decision(Phase.FAULT_LATCHED, False, False, 'FAULT_REQUIRES_SAFE_MANUAL_RESET')

    if phase is Phase.BLOCKED:
        if event == 'PREPARE' and prepare_ok(x):
            return Decision(Phase.PREPARED, False, False, 'PREPARED_NO_OUTPUT')
        return Decision(Phase.BLOCKED, False, False, 'BLOCKED')

    if phase is Phase.PREPARED:
        if event == 'REQUEST_HANDOFF' and prepare_ok(x):
            return Decision(Phase.READY_TO_HANDOFF, True, False,
                            'RELEASE_REQUEST_ONLY_NOT_ACTUATION')
        if not prepare_ok(x):
            return Decision(Phase.FAULT_LATCHED, False, False, 'PREPARE_SAFETY_LOST')
        return Decision(Phase.PREPARED, False, False, 'WAIT_HANDOFF')

    if phase is Phase.READY_TO_HANDOFF:
        if event == 'CONFIRM_HANDOFF' and handoff_ok(x):
            return Decision(Phase.SIM_ACTIVE, False, True, 'THEORETICAL_SIM_PERMISSION_ONLY')
        if event == 'CANCEL':
            return Decision(Phase.BLOCKED, False, False, 'CANCELED')
        # A pending handshake may require changing stop/Gate/Operation, but
        # any unverified actuation remains prohibited until full confirmation.
        return Decision(Phase.READY_TO_HANDOFF, False, False, 'WAIT_VERIFIED_HANDOFF')

    if phase is Phase.SIM_ACTIVE:
        if event == 'TICK' and handoff_ok(x):
            return Decision(Phase.SIM_ACTIVE, False, True, 'THEORETICAL_SIM_PERMISSION_ONLY')
        return Decision(Phase.FAULT_LATCHED, False, False, 'ACTIVE_SAFETY_LOST')

    return Decision(Phase.FAULT_LATCHED, False, False, 'UNKNOWN_STATE')
