#!/usr/bin/env python3
import time
import rclpy
from std_msgs.msg import String
from morai_ros2_msgs.msg import CtrlCmd

from kcity_arbiter_ros_dryrun_v2 import ArbiterV2
from kcity_safe_brake_contract_v1 import make_safe_brake

SHADOW = "/morai/kcity/arbiter/shadow_ctrl_cmd_v2"
DIAG = "/morai/kcity/arbiter/shadow_v2/diagnostic"


class ShadowArbiterV2(ArbiterV2):
    def __init__(self):
        super().__init__()

        self.sent = 0
        self.received = 0
        self.invalid = 0
        self.drive_leaks = 0
        self.owner_fault = False
        self.latched = True
        self.last_faults = []
        self.last_candidate = "UNKNOWN"

        self.shadow_pub = self.create_publisher(
            CtrlCmd, SHADOW, 10
        )
        self.diag_pub = self.create_publisher(
            String, DIAG, 10
        )

        self.shadow_sub = self.create_subscription(
            CtrlCmd, SHADOW, self.verify_shadow, 10
        )

        self.create_timer(0.1, self.tick)

    def candidate_type(self):
        candidate = self.get("candidate")

        if candidate is None:
            return "NO_DATA"

        if not self.fresh("candidate", 0.5):
            return "STALE"

        if not self.candidate_ok():
            return "INVALID"

        if candidate.longl_cmd_type == 1:
            return "BRAKE_CANDIDATE"

        if (
            candidate.longl_cmd_type == 2
            and candidate.velocity > 0
        ):
            return "DRIVE_CANDIDATE"

        return "OTHER"

    def verify_shadow(self, msg):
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

        if (
            msg.longl_cmd_type == 2
            and msg.velocity > 0
        ):
            self.drive_leaks += 1

    def tick(self):
        owners = self.count_publishers("/ctrl_cmd")

        if owners != 0:
            self.owner_fault = True

        try:
            policy, faults, supervisor = self.evaluate()
            candidate = self.candidate_type()
        except Exception as exc:
            policy = "ERROR"
            faults = ["EVALUATION_ERROR"]
            candidate = "UNKNOWN"

        self.last_faults = faults
        self.last_candidate = candidate

        # 잠금 해제 기능 없음.
        # 안전조건이 모두 좋아도 실제 주행 허가 금지.
        self.latched = True

        if owners == 0 and not self.owner_fault:
            brake = make_safe_brake()
            brake.header.stamp = (
                self.get_clock().now().to_msg()
            )
            self.shadow_pub.publish(brake)
            self.sent += 1

        diag = String()
        diag.data = (
            f"POLICY={policy};"
            f"CANDIDATE={candidate};"
            f"LATCHED=1;"
            f"CTRL_OWNERS={owners};"
            f"FAULTS={','.join(faults)};"
            f"REAL_OUTPUT=OFF"
        )
        self.diag_pub.publish(diag)

    def run_test(self):
        print("===== SHADOW ARBITER V2 =====")
        print("DRIVE OUTPUT: DISABLED", flush=True)

        deadline = time.monotonic() + 5.0

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        owners = self.count_publishers("/ctrl_cmd")
        gate = self.get("gate")
        op = self.get("op")

        safe_state = (
            gate is not None
            and gate.data is True
            and op is not None
            and op.mode == 1
            and not op.is_autoware_control_enabled
        )

        passed = (
            self.sent >= 20
            and self.received >= 15
            and self.invalid == 0
            and self.drive_leaks == 0
            and not self.owner_fault
            and owners == 0
            and safe_state
            and self.latched
            and self.get("supervisor") is not None
            and self.get("candidate") is not None
        )

        print("===== FINAL RESULT =====")
        print("CANDIDATE_TYPE:", self.last_candidate)
        print("FINAL_FAULTS:",
              ",".join(self.last_faults) or "NONE")
        print("SHADOW_SENT:", self.sent)
        print("SHADOW_RECEIVED:", self.received)
        print("INVALID_MESSAGES:", self.invalid)
        print("DRIVE_LEAKS:", self.drive_leaks)
        print("OWNER_FAULT:", self.owner_fault)
        print("LATCHED:", self.latched)
        print("GATE_AND_OPERATION_BLOCKED:", safe_state)
        print("CTRL_PUBLISHERS:", owners)
        print("REAL_OUTPUT: OFF")
        print(
            "SHADOW_ARBITER_V2:",
            "PASS" if passed else "CHECK_REQUIRED"
        )


def main():
    rclpy.init()
    node = ShadowArbiterV2()

    try:
        if node.count_publishers("/ctrl_cmd") != 0:
            print("ABORT: UNEXPECTED CTRL PUBLISHER")
        else:
            node.run_test()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
