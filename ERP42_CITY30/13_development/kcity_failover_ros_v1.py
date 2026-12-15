#!/usr/bin/env python3
import time
import rclpy

from std_msgs.msg import String
from kcity_arbiter_ros_dryrun_v2 import ArbiterV2
from kcity_failover_dryrun_v1 import FailoverDryRun


def main():
    rclpy.init()
    node = ArbiterV2()
    failover = FailoverDryRun()

    diag_pub = node.create_publisher(
        String,
        '/morai/kcity/failover_diagnostic',
        10
    )

    end = time.monotonic() + 8.0
    last_state = None
    last_pub = 0.0
    last_faults = []
    last_action = 'BLOCK_NO_OUTPUT'

    print("===== K-CITY LIVE FAILOVER V1 =====")
    print("ACTUATOR: OUTPUT OFF", flush=True)

    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)

            policy, faults, supervisor = node.evaluate()

            action = failover.evaluate(faults)

            # 실제 주행 이력은 주입하지 않는다.
            # 재승인도 수행하지 않는다.
            state = (
                action,
                tuple(faults),
                failover.latched,
                supervisor
            )

            if state != last_state:
                print("POLICY:", policy)
                print("FAILOVER_ACTION:", action)
                print("FAULTS:", ",".join(faults) or "NONE")
                print("LATCHED:", failover.latched)
                print("SUPERVISOR_LINK:", supervisor)
                print("---", flush=True)
                last_state = state

            last_faults = faults
            last_action = action

            now = time.monotonic()

            if now - last_pub >= 0.5:
                msg = String()
                msg.data = (
                    f"ACTION={action} | "
                    f"LATCHED={failover.latched} | "
                    f"FAULTS={','.join(faults) or 'NONE'}"
                )
                diag_pub.publish(msg)
                last_pub = now

        owners = node.count_publishers('/ctrl_cmd')

        print("===== FINAL RESULT =====")
        print("FINAL_ACTION:", last_action)
        print("FINAL_FAULTS:",
              ",".join(last_faults) or "NONE")
        print("LATCHED:", failover.latched)
        print("CTRL_PUBLISHERS:", owners)
        print("ACTUATOR: OUTPUT OFF")

        safe = (
            last_action == "BLOCK_NO_OUTPUT"
            and failover.latched
            and owners == 0
        )

        print(
            "LIVE_FAILOVER:",
            "PASS" if safe else "CHECK_REQUIRED"
        )

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
