#!/usr/bin/env python3
import time
import rclpy

from morai_ros2_msgs.msg import CtrlCmd
from kcity_arbiter_ros_dryrun_v2 import ArbiterV2
from kcity_safe_brake_contract_v1 import make_safe_brake

SHADOW = "/morai/kcity/arbiter/shadow_ctrl_cmd"


class ShadowArbiter(ArbiterV2):
    def __init__(self):
        super().__init__()

        self.tx = 0
        self.rx = 0
        self.invalid = 0
        self.blocked = True
        self.hazard = False

        self.shadow_pub = self.create_publisher(
            CtrlCmd, SHADOW, 10
        )

        self.shadow_sub = self.create_subscription(
            CtrlCmd, SHADOW, self.on_shadow, 10
        )

        self.create_timer(0.1, self.tick_shadow)

    def on_shadow(self, msg):
        self.rx += 1

        valid = (
            msg.longl_cmd_type == 1
            and msg.accel == 0.0
            and msg.brake == 1.0
            and msg.velocity == 0.0
            and msg.front_steer == 0.0
            and msg.rear_steer == 0.0
        )

        if not valid:
            self.invalid += 1

    def tick_shadow(self):
        if self.count_publishers("/ctrl_cmd") != 0:
            self.hazard = True
            return

        policy, faults, supervisor = self.evaluate()

        if policy != "BLOCK":
            self.hazard = True
            return

        brake = make_safe_brake()
        brake.header.stamp = (
            self.get_clock().now().to_msg()
        )

        # 절대로 /ctrl_cmd에 발행하지 않는다.
        self.shadow_pub.publish(brake)
        self.tx += 1

    def run_test(self):
        print("===== SHADOW ARBITER V1 =====")
        print("REAL ACTUATOR: DISABLED", flush=True)

        end = time.monotonic() + 5.0

        while time.monotonic() < end:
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
            self.tx >= 10
            and self.rx >= 10
            and self.invalid == 0
            and not self.hazard
            and owners == 0
            and safe_state
        )

        print("===== FINAL RESULT =====")
        print("SHADOW_SENT:", self.tx)
        print("SHADOW_RECEIVED:", self.rx)
        print("INVALID_MESSAGES:", self.invalid)
        print("GATE_AND_OPERATION_BLOCKED:", safe_state)
        print("CTRL_PUBLISHERS:", owners)
        print("REAL_OUTPUT: OFF")
        print(
            "SHADOW_ARBITER:",
            "PASS" if passed else "CHECK_REQUIRED"
        )


def main():
    rclpy.init()
    node = ShadowArbiter()

    try:
        if node.count_publishers("/ctrl_cmd") != 0:
            print("ABORT: ACTUAL CTRL PUBLISHER EXISTS")
        else:
            node.run_test()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
