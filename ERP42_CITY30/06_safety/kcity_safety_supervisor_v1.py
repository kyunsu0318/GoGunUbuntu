import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String, UInt64

class SafetySupervisor(Node):
    def __init__(self):
        super().__init__('kcity_safety_supervisor_v1')

        self.stop_request = None
        self.stop_at = None
        self.guard_at = None
        self.reason = 'UNKNOWN'

        self.pub = self.create_publisher(
            String,
            '/morai/kcity/safety_supervisor/status',
            10
        )

        self.create_subscription(
            Bool,
            '/morai/kcity/independent_stop_request',
            self.on_stop, 10
        )
        self.create_subscription(
            String,
            '/morai/kcity/independent_stop_reason',
            self.on_reason, 10
        )
        self.create_subscription(
            UInt64,
            '/morai/guard_relay/heartbeat',
            self.on_guard, 10
        )
        self.create_timer(0.2, self.tick)

    def on_stop(self, msg):
        self.stop_request = bool(msg.data)
        self.stop_at = time.monotonic()

    def on_reason(self, msg):
        self.reason = msg.data

    def on_guard(self, msg):
        self.guard_at = time.monotonic()

    def tick(self):
        now = time.monotonic()

        stop_fresh = (
            self.stop_at is not None
            and now - self.stop_at < 1.0
        )
        guard_fresh = (
            self.guard_at is not None
            and now - self.guard_at < 1.0
        )

        pubs = self.count_ctrl_publishers()
        blockers = []

        if not stop_fresh:
            blockers.append('STOP_SIGNAL_STALE')
        elif self.stop_request:
            blockers.append('STOP_REQUEST_ACTIVE')

        if not guard_fresh:
            blockers.append('GUARD_HEARTBEAT_STALE')

        if pubs is None:
            blockers.append('CTRL_GRAPH_UNAVAILABLE')
        elif pubs > 1:
            blockers.append('MULTIPLE_CTRL_PUBLISHERS')

        # 실제 독립 제동 효과는 아직 검증되지 않음
        blockers.append('INDEPENDENT_BRAKE_NOT_VERIFIED')

        state = 'BLOCKED' if blockers else 'READY'
        output = (
            f'{state} | {",".join(blockers)}'
            f' | ctrl_publishers={pubs}'
            f' | reason={self.reason}'
        )

        self.pub.publish(String(data=output))
        self.get_logger().info(
            output, throttle_duration_sec=2.0
        )

    def count_ctrl_publishers(self):
        try:
            return self.count_publishers('/ctrl_cmd')
        except Exception:
            return None

def main():
    rclpy.init()
    node = SafetySupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
