import sys
import time
import grpc
import rclpy
import importlib
from pathlib import Path
from rclpy.node import Node
from autoware_vehicle_msgs.msg import GearReport

# MORAI 공식 gRPC 프로토콜 로드
root = (
    Path.home() / "morai_ws/morai_grpc_official"
    / "scripts/lib/grpc/src/proto"
)
sys.path.insert(0, str(root))

from morai.common import type_pb2
from morai.common import object_info_pb2
from morai.actor import actor_enum_pb2
from morai.map import link_info_pb2
from morai.infrastructure import infrastructure_enum_pb2
from morai.actor.actor_pb2_grpc import ActorStub
from morai.actor.actor_get_pb2 import GetAllActorsFilter


class MoraiGrpcGearBridge(Node):
    def __init__(self):
        super().__init__("morai_grpc_gear_bridge")

        self.pub = self.create_publisher(
            GearReport,
            "/vehicle/status/gear_status",
            10
        )

        self.channel = grpc.insecure_channel(
            "127.0.0.1:7789"
        )
        self.stub = ActorStub(self.channel)
        self.request = GetAllActorsFilter(vehicle=True)

        self.last_gear = None
        self.last_warning = 0.0

        self.create_timer(0.25, self.update_gear)

        self.get_logger().info(
            "MORAI gRPC 실제 기어 브리지 시작"
        )

    def update_gear(self):
        try:
            result = self.stub.GetAllActorsState(
                self.request,
                timeout=0.7
            )

            egos = [
                s for s in result.states
                if s.actor_info.id.value == "Ego"
            ]

            if len(egos) != 1:
                raise ValueError("Ego 차량 식별 실패")

            state = egos[0]
            gear = state.vehicle_state.gear_mode

            enum_type = (
                state.vehicle_state.DESCRIPTOR
                .fields_by_name["gear_mode"].enum_type
            )
            desc = enum_type.values_by_number.get(gear)

            if desc is None:
                raise ValueError("알 수 없는 기어 코드")

            gear_name = desc.name

            mapping = {
                "GEAR_MODE_P": GearReport.PARK,
                "GEAR_MODE_R": GearReport.REVERSE,
                "GEAR_MODE_N": GearReport.NEUTRAL,
                "GEAR_MODE_D": GearReport.DRIVE,
            }

            if gear_name not in mapping:
                raise ValueError(
                    f"지원하지 않는 기어: {gear_name}"
                )

            msg = GearReport()
            msg.stamp = self.get_clock().now().to_msg()
            msg.report = mapping[gear_name]
            self.pub.publish(msg)

            if gear_name != self.last_gear:
                self.get_logger().info(
                    f"실제 기어 확인: {gear_name}"
                )
                self.last_gear = gear_name

        except Exception as exc:
            # 조회 실패 시 이전 기어를 재발행하지 않음
            now = time.monotonic()
            if now - self.last_warning >= 5:
                self.get_logger().warn(
                    f"기어 조회 실패, 발행 중단: {exc}"
                )
                self.last_warning = now


def main():
    rclpy.init()
    node = MoraiGrpcGearBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
