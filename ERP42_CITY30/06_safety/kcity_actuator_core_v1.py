#!/usr/bin/env python3
"""K-City actuator decision core. No ROS publishers."""

import math
import sys
from morai_ros2_msgs.msg import CtrlCmd


def safe_brake():
    cmd = CtrlCmd()
    cmd.longl_cmd_type = 1
    cmd.accel = 0.0
    cmd.brake = 1.0
    cmd.velocity = 0.0
    cmd.acceleration = 0.0
    cmd.front_steer = 0.0
    cmd.rear_steer = 0.0
    return cmd


def valid_candidate(cmd):
    if cmd is None:
        return False

    values = [
        cmd.accel, cmd.brake, cmd.velocity,
        cmd.acceleration,
        cmd.front_steer, cmd.rear_steer
    ]

    if not all(math.isfinite(float(v)) for v in values):
        return False

    if not (
        0 <= cmd.accel <= 1
        and 0 <= cmd.brake <= 1
        and -1 <= cmd.front_steer <= 1
        and -1 <= cmd.rear_steer <= 1
    ):
        return False

    if cmd.longl_cmd_type == 1:
        return (
            cmd.velocity == 0
            and cmd.accel == 0
            and cmd.brake > 0
        )

    if cmd.longl_cmd_type == 2:
        return (
            0 < cmd.velocity <= 1.0
            and cmd.accel == 0
            and cmd.brake == 0
        )

    return False


def select_command(
    candidate,
    *,
    stop_requested,
    watchdog_ok,
    guard_ready,
    authority_approved,
    candidate_fresh,
    exclusive_owner
):
    # 출력권 자체가 없으면 명령을 생성해도
    # 실제 발행을 허용하지 않는다.
    if not exclusive_owner:
        return None, "NO_OUTPUT_OWNERSHIP"

    # 안전 위반 시에는 주행 후보를 사용하지 않는다.
    if stop_requested:
        return safe_brake(), "STOP_REQUEST"

    if not watchdog_ok:
        return safe_brake(), "WATCHDOG_LOST"

    if not guard_ready:
        return safe_brake(), "GUARD_BLOCK"

    if not authority_approved:
        return safe_brake(), "AUTHORITY_DENIED"

    if not candidate_fresh:
        return safe_brake(), "CANDIDATE_STALE"

    if not valid_candidate(candidate):
        return safe_brake(), "INVALID_CANDIDATE"

    result = CtrlCmd()
    result.longl_cmd_type = candidate.longl_cmd_type
    result.accel = candidate.accel
    result.brake = candidate.brake
    result.velocity = candidate.velocity
    result.acceleration = candidate.acceleration
    result.front_steer = candidate.front_steer
    result.rear_steer = candidate.rear_steer

    return result, "VALID_CANDIDATE"


def self_test():
    print("===== KCITY ACTUATOR CORE V1 =====")
    print("MODE: PURE LOGIC / NO ACTUATION")

    drive = CtrlCmd()
    drive.longl_cmd_type = 2
    drive.velocity = 0.5
    drive.accel = 0.0
    drive.brake = 0.0

    base = dict(
        stop_requested=False,
        watchdog_ok=True,
        guard_ready=True,
        authority_approved=True,
        candidate_fresh=True,
        exclusive_owner=True
    )

    def run(**changes):
        args = base.copy()
        args.update(changes)
        return select_command(drive, **args)

    checks = {}

    cmd, reason = run(exclusive_owner=False)
    checks["NO_OWNER_DENIED"] = (
        cmd is None and reason == "NO_OUTPUT_OWNERSHIP"
    )

    cmd, reason = run(stop_requested=True)
    checks["STOP_REQUEST_BRAKES"] = (
        cmd is not None
        and cmd.longl_cmd_type == 1
        and cmd.brake == 1
        and cmd.accel == 0
    )

    cmd, reason = run(watchdog_ok=False)
    checks["WATCHDOG_LOSS_BRAKES"] = (
        cmd.brake == 1
    )

    cmd, reason = run(guard_ready=False)
    checks["GUARD_BLOCK_BRAKES"] = (
        cmd.brake == 1
    )

    cmd, reason = run(authority_approved=False)
    checks["AUTHORITY_DENIED_BRAKES"] = (
        cmd.brake == 1
    )

    cmd, reason = run(candidate_fresh=False)
    checks["STALE_CANDIDATE_BRAKES"] = (
        cmd.brake == 1
    )

    bad = CtrlCmd()
    bad.longl_cmd_type = 2
    bad.velocity = 5.0

    cmd, reason = select_command(
        bad, **base
    )

    checks["OVERSPEED_CANDIDATE_BRAKES"] = (
        cmd.brake == 1
    )

    cmd, reason = run()
    checks["VALID_DRIVE_SELECTED"] = (
        reason == "VALID_CANDIDATE"
        and cmd.longl_cmd_type == 2
        and cmd.velocity == 0.5
    )

    for name, ok in checks.items():
        print(name + ":", "PASS" if ok else "FAIL")

    passed = all(checks.values())

    print("===== RESULT =====")
    print("ACTUATOR_CORE:",
          "PASS" if passed else "FAIL")
    print("CHECKS_PASSED:",
          sum(checks.values()), "/", len(checks))
    print("ROS_PUBLISHERS_CREATED: NO")
    print("VEHICLE_CONTROL_SENT: NO")
    print("PRODUCTION_INTEGRATION: PENDING")

    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(self_test())
