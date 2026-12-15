#!/usr/bin/env python3
"""Live MORAI mode observer. No mode change."""
import sys
import grpc
from pathlib import Path

ROOT = Path.home() / "morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto"
sys.path.insert(0, str(ROOT))

from kcity_morai_mode_probe_light import load

actor_get = load("morai/actor/actor_get.proto")
actor_enum_pb2 = load("morai/actor/actor_enum.proto")

GetAllActorsFilter = actor_get.GetAllActorsFilter
ActorStates = actor_get.ActorStates
CurVehicleControlMode = actor_get.CurVehicleControlMode

KEYBOARD = actor_enum_pb2.VEHICLE_CONTROL_KEYBOARD
AUTO = actor_enum_pb2.VEHICLE_CONTROL_AUTO_MODE


def main():
    channel = grpc.insecure_channel("127.0.0.1:7789")

    try:
        grpc.channel_ready_future(channel).result(timeout=3)

        get_all = channel.unary_unary(
            "/morai_sim_api.actor.Actor/GetAllActorsState",
            request_serializer=lambda m: m.SerializeToString(),
            response_deserializer=ActorStates.FromString
        )
        get_mode = channel.unary_unary(
            "/morai_sim_api.actor.Actor/GetVehicleControlMode",
            request_serializer=lambda m: m.SerializeToString(),
            response_deserializer=CurVehicleControlMode.FromString
        )

        request = GetAllActorsFilter()
        request.vehicle = True
        states = get_all(request, timeout=3)

        ego = [
            s.actor_info for s in states.states
            if s.actor_info.id.value == "Ego"
            and s.actor_info.object_type == 1
        ]

        if len(ego) != 1:
            raise RuntimeError("EGO_NOT_UNIQUE")

        mode = get_mode(ego[0], timeout=3).mode

        print("MORAI_MODE:", mode)
        print("KEYBOARD_MODE:", mode == KEYBOARD)
        print("AUTO_MODE:", mode == AUTO)
        print("MODE_TRANSITION_AUTHORIZED: NO")
        print("SET_VEHICLE_CONTROL_MODE_CALLED: NO")
        print("VEHICLE_COMMAND_SENT: NO")
        print("RESULT: BLOCKED_INDEPENDENT_BRAKE_UNVERIFIED")

    finally:
        channel.close()


if __name__ == "__main__":
    main()
