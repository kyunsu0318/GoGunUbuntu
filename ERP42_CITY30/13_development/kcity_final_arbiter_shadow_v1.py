#!/usr/bin/env python3
import os
import sys
import json
import time
import math
import fcntl
from pathlib import Path
from datetime import datetime, timezone

import rclpy
from std_msgs.msg import String
from morai_ros2_msgs.msg import CtrlCmd
from autoware_vehicle_msgs.msg import ControlModeReport

from morai_safety_guard import MoraiSafetyGuard, MrmState
from autoware_vehicle_msgs.msg import GearReport
from kcity_drive_authority_policy_v1 import (
    DriveAuthority, Snapshot, blockers
)

HOME = Path.home()
STATE_DIR = HOME / "morai_ws/state"

# 기존 Owner Lock을 재사용한다.
LOCK = STATE_DIR / "kcity_output_owner.lock"

# 실제 운영 래치와 분리된 Shadow 전용 래치
LATCH = STATE_DIR / "kcity_final_shadow_latch_v1.json"

SHADOW = "/morai/kcity/final_arbiter_shadow_ctrl_cmd"


def latch_exists():
    # 파일이 존재하면 내용에 관계없이 차단한다.
    return LATCH.exists()


def write_latch(reason):
    if latch_exists():
        return

    payload = {
        "state": "BLOCKED",
        "reason": reason,
        "scope": "FINAL_ARBITER_SHADOW_ONLY",
        "time_utc": datetime.now(
            timezone.utc
        ).isoformat()
    }

    flags = (
        os.O_WRONLY | os.O_CREAT | os.O_EXCL
    )

    try:
        fd = os.open(str(LATCH), flags, 0o600)
    except FileExistsError:
        return

    with os.fdopen(fd, "w") as f:
        json.dump(payload, f, indent=2)
        f.flush()
        os.fsync(f.fileno())


class FinalShadow(MoraiSafetyGuard):
    def __init__(self):
        super().__init__()

        self.wd_status = None
        self.wd_at = None
        self.sent = 0
        self.received = 0
        self.invalid = 0

        self.create_subscription(
            String,
            "/morai/watchdog/status",
            self.on_watchdog,
            10
        )

        self.create_subscription(
            CtrlCmd,
            SHADOW,
            self.on_shadow,
            10
        )

        self.shadow_pub = None

        # AUTHORITY_POLICY_LIVE_V1
        # 주행 승인을 요청하지 않는 안전한 실시간 정책 연결
        self.authority = DriveAuthority()
        self.authority_blockers = []
        self.authority_permitted = False

    def on_watchdog(self, msg):
        self.wd_status = msg.data
        self.wd_at = time.monotonic()

    def on_shadow(self, msg):
        self.received += 1

        valid = (
            msg.longl_cmd_type == 1
            and msg.accel == 0.0
            and msg.brake == 1.0
            and msg.velocity == 0.0
            and msg.acceleration == 0.0
            and msg.front_steer == 0.0
            and msg.rear_steer == 0.0
        )

        if not valid:
            self.invalid += 1

    def safety_reasons(self):
        reasons = []

        gate = self.data.get("gate")
        op = self.data.get("operation")
        v5 = self.data.get("v5")
        candidate = self.data.get("candidate")
        ego = self.data.get("ego")

        if gate is None or gate.data is not True:
            reasons.append("GATE_NOT_PAUSED")

        if self.count_publishers(
            "/control/vehicle_cmd_gate/is_paused"
        ) != 1:
            reasons.append("GATE_OWNER_INVALID")

        if (
            op is None
            or op.mode != 1
            or op.is_autoware_control_enabled
            or op.is_in_transition
        ):
            reasons.append("OPERATION_NOT_STOP")

        if self.count_publishers(
            "/system/operation_mode/state"
        ) < 1:
            reasons.append("OPERATION_OWNER_MISSING")

        if (
            v5 is None
            or not self.fresh("v5", 0.7)
            or v5.mode != ControlModeReport.NOT_READY
        ):
            reasons.append("V5_NOT_IN_SAFE_MODE")

        if (
            self.wd_status != "ALIVE"
            or self.wd_at is None
            or time.monotonic() - self.wd_at > 0.6
            or self.count_publishers(
                "/morai/watchdog/status"
            ) != 1
        ):
            reasons.append("WATCHDOG_NOT_ALIVE")

        for key, limit in (
            ("ego", 0.5),
            ("gear", 1.0),
            ("candidate", 0.5),
            ("mrm", 1.0),
        ):
            if not self.fresh(key, limit):
                reasons.append(key.upper() + "_STALE")

        if ego is not None:
            v = ego.velocity
            speed = math.sqrt(
                v.x*v.x + v.y*v.y + v.z*v.z
            ) * 3.6

            if (
                not math.isfinite(speed)
                or speed > 0.2
            ):
                reasons.append("VEHICLE_MOVING")

        if candidate is None:
            reasons.append("CANDIDATE_MISSING")
        elif not (
            candidate.longl_cmd_type == 1
            and candidate.accel == 0.0
            and candidate.brake == 1.0
            and candidate.velocity == 0.0
            and candidate.front_steer == 0.0
            and candidate.rear_steer == 0.0
        ):
            reasons.append("CANDIDATE_NOT_BRAKE_ONLY")

        if self.count_publishers("/ctrl_cmd") != 0:
            reasons.append("REAL_CTRL_OWNER_PRESENT")

        if latch_exists():
            reasons.append("SHADOW_LATCH_BLOCKED")

        return reasons

    def authority_snapshot(self):
        # 현재 ROS 입력을 정책 객체에 전달한다.
        gate = self.data.get("gate")
        op = self.data.get("operation")
        mrm = self.data.get("mrm")
        gear = self.data.get("gear")

        wd_ok = (
            self.wd_status == "ALIVE"
            and self.wd_at is not None
            and time.monotonic() - self.wd_at <= 0.6
            and self.count_publishers(
                "/morai/watchdog/status"
            ) == 1
        )

        mrm_ok = (
            mrm is not None
            and self.fresh("mrm", 1.0)
            and mrm.state == MrmState.NORMAL
            and mrm.behavior == MrmState.NONE
        )

        gear_ok = (
            gear is not None
            and self.fresh("gear", 1.0)
            and gear.report == GearReport.DRIVE
        )

        return Snapshot(
            gate_paused=(
                gate is None or bool(gate.data)
            ),

            # 상태 메시지 수신만으로
            # 새로운 주행 승인을 인정하지 않는다.
            gate_live_confirmed=False,

            operation_mode=(
                int(op.mode) if op is not None else -1
            ),
            autoware_enabled=(
                bool(op.is_autoware_control_enabled)
                if op is not None else False
            ),
            operation_in_transition=(
                bool(op.is_in_transition)
                if op is not None else True
            ),
            operation_live_confirmed=False,

            watchdog_alive=wd_ok,

            # Supervisor의 독립 승인 신호는
            # 아직 연결되지 않았으므로 차단한다.
            supervisor_clear=False,

            mrm_normal=mrm_ok,
            ego_fresh=self.fresh("ego", 0.5),
            gear_drive=gear_ok,
            candidate_fresh=self.fresh(
                "candidate", 0.5
            ),

            # Shadow는 실제 제어권 소유자가 아니다.
            exclusive_owner=False,

            # 실제 독립 제동 시험은 아직 미완료.
            independent_brake_verified=False,

            fault_latched=latch_exists()
        )

    def publish_shadow_brake(self):
        msg = CtrlCmd()
        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )
        msg.longl_cmd_type = 1
        msg.accel = 0.0
        msg.brake = 1.0
        msg.velocity = 0.0
        msg.acceleration = 0.0
        msg.front_steer = 0.0
        msg.rear_steer = 0.0

        self.shadow_pub.publish(msg)
        self.sent += 1


def main():
    print("===== FINAL ARBITER SHADOW V1 =====")
    print("REAL_OUTPUT: OFF", flush=True)

    STATE_DIR.mkdir(parents=True, exist_ok=True)

    if latch_exists():
        print("START_REJECTED: SHADOW_LATCHED")
        print("LATCH_FILE:", LATCH)
        return 2

    lock_fd = LOCK.open("a+")

    try:
        try:
            fcntl.flock(
                lock_fd.fileno(),
                fcntl.LOCK_EX | fcntl.LOCK_NB
            )
        except BlockingIOError:
            print("START_REJECTED: OWNER_LOCK_BUSY")
            return 3

        print("OWNER_LOCK: ACQUIRED")

        rclpy.init()
        node = None

        try:
            node = FinalShadow()

            # ROS 구독과 상태 정보를 먼저 확보한다.
            deadline = time.monotonic() + 3.0

            while time.monotonic() < deadline:
                rclpy.spin_once(
                    node, timeout_sec=0.05
                )

            reasons = node.safety_reasons()

            # Guard 정책 자체는 현재 PAUSED 상태라
            # READY가 아닌 것이 정상이다.
            guard_reason = node.check()

            print("GUARD_POLICY:", guard_reason)
            print("PREFLIGHT_REASONS:",
                  reasons if reasons else "NONE")

            if reasons:
                print("PREFLIGHT: CHECK_REQUIRED")
                return 1

            if node.count_publishers(SHADOW) != 0:
                print("ABORT: SHADOW_OWNER_EXISTS")
                return 1

            print("PREFLIGHT: PASS")

            node.shadow_pub = node.create_publisher(
                CtrlCmd, SHADOW, 10
            )

            # 고정된 3초 동안 안전한 브레이크 후보만
            # Shadow 토픽으로 발행한다.
            start = time.monotonic()
            next_tick = start
            fault = None

            while time.monotonic() - start < 3.0:
                rclpy.spin_once(
                    node, timeout_sec=0.01
                )

                now = time.monotonic()
                if now < next_tick:
                    time.sleep(min(0.005, next_tick - now))
                    continue

                reasons = node.safety_reasons()

                # 실제 ROS 상태로 정책 차단 판단
                snapshot = node.authority_snapshot()
                node.authority_blockers = blockers(snapshot)
                node.authority_permitted = (
                    node.authority.permit(snapshot)
                )

                # Shadow 단계에서 실주행 승인 발생 시 차단
                if node.authority_permitted:
                    reasons.append(
                        "UNEXPECTED_AUTHORITY_GRANT"
                    )

                if node.count_publishers(SHADOW) != 1:
                    reasons.append(
                        "SHADOW_OWNER_CONFLICT"
                    )

                if reasons:
                    fault = ",".join(reasons)
                    print("RUNTIME_BLOCK:", fault)
                    write_latch(fault)
                    break

                node.publish_shadow_brake()
                next_tick = time.monotonic() + 0.05

            # 종료 전 ROS 수신 큐 처리
            for _ in range(10):
                rclpy.spin_once(
                    node, timeout_sec=0.05
                )

            passed = (
                fault is None
                and node.sent >= 15
                and node.received >= 10
                and node.invalid == 0
                and node.count_publishers(
                    "/ctrl_cmd"
                ) == 0
            )

            print("===== FINAL RESULT =====")
            print("POLICY_INTEGRATED: YES")
            print(
                "POLICY_BLOCKERS:",
                node.authority_blockers
            )
            print(
                "LIVE_AUTHORITY_GRANTED:",
                node.authority_permitted
            )
            print("MANUAL_APPROVAL_REQUESTED: NO")
            print("SHADOW_SENT:", node.sent)
            print("SHADOW_RECEIVED:", node.received)
            print("INVALID_MESSAGES:", node.invalid)
            print("PERSISTENT_SHADOW_LATCH:",
                  latch_exists())
            print("CTRL_PUBLISHERS:",
                  node.count_publishers("/ctrl_cmd"))

            print(
                "FINAL_ARBITER_SHADOW:",
                "PASS" if passed
                else "CHECK_REQUIRED"
            )

            print("REAL_CTRL_CMD_SENT: NO")
            print("GRPC_CONTROL_SENT: NO")
            print("GATE_CHANGED: NO")

            return 0 if passed else 1

        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()

    finally:
        fcntl.flock(
            lock_fd.fileno(), fcntl.LOCK_UN
        )
        lock_fd.close()
        print("OWNER_LOCK: RELEASED")


if __name__ == "__main__":
    sys.exit(main())
