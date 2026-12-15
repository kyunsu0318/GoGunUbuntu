#!/usr/bin/env python3
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from kcity_arbiter_ros_dryrun_v2 import ArbiterV2

HEARTBEAT = "/morai/kcity/failover_v2/heartbeat"

class PersistentFailover(ArbiterV2):
    def __init__(self):
        super().__init__()
        self.seq = 0
        self.pub = self.create_publisher(
            String, HEARTBEAT, 10
        )
        self.create_timer(0.2, self.heartbeat)

    def heartbeat(self):
        self.seq += 1

        try:
            policy, faults, _ = self.evaluate()
        except Exception:
            policy = "ERROR"
            faults = ["EVALUATION_ERROR"]

        owners = self.count_publishers("/ctrl_cmd")

        msg = String()
        msg.data = (
            f"MODE=DRYRUN;"
            f"SEQ={self.seq};"
            f"POLICY={policy};"
            f"LATCHED={int(self.policy.latched)};"
            f"CTRL_PUBLISHERS={owners};"
            f"OUTPUT=OFF;"
            f"FAULTS={','.join(faults)}"
        )
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = PersistentFailover()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    main()
