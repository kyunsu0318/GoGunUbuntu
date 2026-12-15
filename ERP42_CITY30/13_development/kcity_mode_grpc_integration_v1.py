#!/usr/bin/env python3
"""Isolated gRPC test. No simulator or ROS connection."""
from concurrent import futures
import grpc

from kcity_mode_transition_contract_offline_v1 import (
    KEYBOARD, AUTO, make_request
)
from morai.actor.actor_set_pb2 import VehicleControlModeParam
from morai.actor.actor_get_pb2 import CurVehicleControlMode
from morai.common.object_info_pb2 import ObjectInfo
from morai.common.result_pb2 import Result


class FakeServer:
    def __init__(self, accept=True, apply=True):
        self.mode = KEYBOARD
        self.accept = accept
        self.apply = apply

    def set_mode(self, request, context):
        if not self.accept:
            return Result(status=0)
        if self.apply:
            self.mode = request.mode
        return Result(status=1)

    def get_mode(self, request, context):
        return CurVehicleControlMode(mode=self.mode)


def test_case(name, accept, apply, expected):
    fake = FakeServer(accept, apply)
    server = grpc.server(
        futures.ThreadPoolExecutor(max_workers=2)
    )

    handlers = {
        "SetVehicleControlMode":
            grpc.unary_unary_rpc_method_handler(
                fake.set_mode,
                request_deserializer=VehicleControlModeParam.FromString,
                response_serializer=Result.SerializeToString,
            ),
        "GetVehicleControlMode":
            grpc.unary_unary_rpc_method_handler(
                fake.get_mode,
                request_deserializer=ObjectInfo.FromString,
                response_serializer=CurVehicleControlMode.SerializeToString,
            ),
    }

    server.add_generic_rpc_handlers((
        grpc.method_handlers_generic_handler(
            "morai_sim_api.actor.Actor", handlers
        ),
    ))

    port = server.add_insecure_port("127.0.0.1:0")
    if port <= 0:
        raise RuntimeError("MOCK_SERVER_BIND_FAILED")

    server.start()
    channel = grpc.insecure_channel(
        f"127.0.0.1:{port}"
    )

    try:
        ego = ObjectInfo()
        ego.id.value = "Ego"
        ego.object_type = 1

        set_mode = channel.unary_unary(
            "/morai_sim_api.actor.Actor/SetVehicleControlMode",
            request_serializer=lambda m: m.SerializeToString(),
            response_deserializer=Result.FromString,
        )
        get_mode = channel.unary_unary(
            "/morai_sim_api.actor.Actor/GetVehicleControlMode",
            request_serializer=lambda m: m.SerializeToString(),
            response_deserializer=CurVehicleControlMode.FromString,
        )

        response = set_mode(
            make_request(ego, AUTO), timeout=2
        )
        observed = get_mode(ego, timeout=2)

        success = (
            response.status == 1
            and observed.mode == AUTO
        )
        passed = success == expected

        print(
            f"{name}: {'PASS' if passed else 'FAIL'} "
            f"| accepted={response.status == 1} "
            f"| observed_mode={observed.mode}"
        )

        if not passed:
            raise RuntimeError(f"{name}_FAILED")
    finally:
        channel.close()
        server.stop(0).wait()


def main():
    test_case("GRPC_SUCCESS", True, True, True)
    test_case("GRPC_REJECT", False, False, False)
    test_case("GRPC_MODE_MISMATCH", True, False, False)

    print("GRPC_INTEGRATION_TEST: PASS")
    print("LIVE_MORAI_CONNECTED: NO")
    print("MODE_CHANGED_IN_SIMULATOR: NO")
    print("VEHICLE_COMMAND_SENT: NO")


if __name__ == "__main__":
    main()
