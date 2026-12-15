#!/usr/bin/env python3
"""Offline MORAI mode transition contract test. No network."""
import sys
from pathlib import Path

ROOT = Path.home() / "morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto"
sys.path.insert(0, str(ROOT))

from morai.actor import actor_enum_pb2
from morai.actor.actor_set_pb2 import VehicleControlModeParam
from morai.actor.actor_get_pb2 import CurVehicleControlMode
from morai.common.object_info_pb2 import ObjectInfo
from morai.common.result_pb2 import Result

KEYBOARD = actor_enum_pb2.VEHICLE_CONTROL_KEYBOARD
AUTO = actor_enum_pb2.VEHICLE_CONTROL_AUTO_MODE


def make_request(ego, target):
    if target not in (KEYBOARD, AUTO):
        raise ValueError("UNSUPPORTED_MODE")

    if ego.id.value != "Ego" or ego.object_type != 1:
        raise ValueError("INVALID_EGO")

    request = VehicleControlModeParam(mode=target)
    request.actor_info.CopyFrom(ego)
    return request


def request_and_verify(set_mode, get_mode, ego, target):
    request = make_request(ego, target)
    response = set_mode(request)

    if response.status != 1:
        return False, "SERVER_REJECTED"

    observed = get_mode(ego)

    if observed.mode != target:
        return False, "MODE_MISMATCH"

    return True, "MODE_CONFIRMED"


class FakeMorai:
    def __init__(self, accept=True, apply=True):
        self.mode = KEYBOARD
        self.accept = accept
        self.apply = apply

    def set_mode(self, request):
        if not self.accept:
            return Result(status=0)

        if self.apply:
            self.mode = request.mode

        return Result(status=1)

    def get_mode(self, ego):
        return CurVehicleControlMode(mode=self.mode)


def main():
    ego = ObjectInfo()
    ego.id.value = "Ego"
    ego.object_type = 1

    tests = [
        ("SUCCESS", True, True, True),
        ("SERVER_REJECT", False, False, False),
        ("MODE_MISMATCH", True, False, False),
    ]

    for name, accept, apply, expected in tests:
        fake = FakeMorai(
            accept=accept, apply=apply
        )

        ok, reason = request_and_verify(
            fake.set_mode, fake.get_mode, ego, AUTO
        )

        passed = ok == expected

        print(
            f"{name}: {'PASS' if passed else 'FAIL'} | {reason}"
        )

        if not passed:
            raise SystemExit(1)

    print("OFFLINE_CONTRACT_TEST: PASS")
    print("LIVE_MORAI_CONNECTED: NO")
    print("LIVE_MODE_CHANGED: NO")
    print("VEHICLE_COMMAND_SENT: NO")


if __name__ == "__main__":
    main()
