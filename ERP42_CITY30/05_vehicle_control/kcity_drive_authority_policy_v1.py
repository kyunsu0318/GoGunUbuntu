#!/usr/bin/env python3
"""K-City drive authority policy. No ROS actuation."""

from dataclasses import dataclass
import sys

@dataclass(frozen=True)
class Snapshot:
    gate_paused: bool
    gate_live_confirmed: bool
    operation_mode: int
    autoware_enabled: bool
    operation_in_transition: bool
    operation_live_confirmed: bool
    watchdog_alive: bool
    supervisor_clear: bool
    mrm_normal: bool
    ego_fresh: bool
    gear_drive: bool
    candidate_fresh: bool
    exclusive_owner: bool
    independent_brake_verified: bool
    fault_latched: bool

def blockers(s):
    reasons = []

    if s.gate_paused or not s.gate_live_confirmed:
        reasons.append("GATE_NOT_LIVE_APPROVED")
    if (s.operation_mode != 2
        or not s.autoware_enabled
        or s.operation_in_transition
        or not s.operation_live_confirmed):
        reasons.append("OPERATION_NOT_LIVE_APPROVED")
    if not s.watchdog_alive:
        reasons.append("WATCHDOG_LOST")
    if not s.supervisor_clear:
        reasons.append("SUPERVISOR_BLOCK")
    if not s.mrm_normal:
        reasons.append("MRM_NOT_NORMAL")
    if not s.ego_fresh:
        reasons.append("EGO_STALE")
    if not s.gear_drive:
        reasons.append("GEAR_NOT_DRIVE")
    if not s.candidate_fresh:
        reasons.append("CANDIDATE_STALE")
    if not s.exclusive_owner:
        reasons.append("OWNER_NOT_EXCLUSIVE")
    if not s.independent_brake_verified:
        reasons.append("INDEPENDENT_BRAKE_NOT_VERIFIED")
    if s.fault_latched:
        reasons.append("FAULT_LATCHED")

    return reasons

class DriveAuthority:
    def __init__(self):
        self.approved = False
        self.reapproval_required = True
        self.fault_latched = False

    def request_approval(self, snapshot, manual_confirmed=False):
        if self.fault_latched:
            return False

        if not manual_confirmed or blockers(snapshot):
            return False

        self.approved = True
        self.reapproval_required = False
        return True

    def permit(self, snapshot):
        reasons = blockers(snapshot)

        if reasons:
            if self.approved:
                self.fault_latched = True
            self.approved = False
            self.reapproval_required = True
            return False

        return (
            self.approved
            and not self.reapproval_required
            and not self.fault_latched
        )

def self_test():
    print("===== DRIVE AUTHORITY POLICY V1 =====")
    print("MODE: PURE LOGIC / NO ACTUATION")

    base = dict(
        gate_paused=False,
        gate_live_confirmed=True,
        operation_mode=2,
        autoware_enabled=True,
        operation_in_transition=False,
        operation_live_confirmed=True,
        watchdog_alive=True,
        supervisor_clear=True,
        mrm_normal=True,
        ego_fresh=True,
        gear_drive=True,
        candidate_fresh=True,
        exclusive_owner=True,
        independent_brake_verified=True,
        fault_latched=False,
    )

    def snap(**changes):
        return Snapshot(**(base | changes))

    a = DriveAuthority()
    checks = {}

    checks["BOOT_DENIED"] = not a.permit(snap())
    checks["NO_AUTO_APPROVAL"] = not a.request_approval(
        snap(), manual_confirmed=False
    )

    checks["STALE_OPERATION_DENIED"] = not a.request_approval(
        snap(operation_live_confirmed=False),
        manual_confirmed=True
    )

    checks["MISSING_BRAKE_DENIED"] = not a.request_approval(
        snap(independent_brake_verified=False),
        manual_confirmed=True
    )

    checks["EXPLICIT_APPROVAL"] = a.request_approval(
        snap(), manual_confirmed=True
    )
    checks["APPROVED_WHILE_HEALTHY"] = a.permit(snap())

    checks["WATCHDOG_LOSS_BLOCKS"] = not a.permit(
        snap(watchdog_alive=False)
    )
    checks["FAULT_LATCHED"] = a.fault_latched

    checks["NO_AUTO_REARM"] = not a.permit(snap())
    checks["REAPPROVAL_REJECTED"] = not a.request_approval(
        snap(), manual_confirmed=True
    )

    for key, valid in checks.items():
        print(key + ":", "PASS" if valid else "FAIL")

    passed = all(checks.values())

    print("===== RESULT =====")
    print("AUTHORITY_POLICY:", "PASS" if passed else "FAIL")
    print("ROS_PUBLISHERS_CREATED: NO")
    print("CONTROL_COMMAND_SENT: NO")
    print("LIVE_AUTHORITY_GRANTED: NO")
    print("PRODUCTION_INTEGRATION: NOT_YET")

    return 0 if passed else 1

if __name__ == "__main__":
    sys.exit(self_test())
