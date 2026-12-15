#!/usr/bin/env python3
import sys
import importlib
from pathlib import Path

PROTO = (
    Path.home()
    / "morai_ws/morai_grpc_official"
    / "scripts/lib/grpc/src/proto"
)

sys.path.insert(0, str(PROTO))

print("===== GRPC BRAKE OFFLINE V1 =====")
print("MODE: LOCAL SERIALIZATION ONLY")

try:
    # 일부 protobuf 의존성을 먼저 등록
    importlib.import_module("morai.common.enum_pb2")

    control = importlib.import_module(
        "morai.actor.actor_control_pb2"
    )

    cmd = control.VehicleCtrlCmd()

    # 기존 Gear Bridge에서 사용한 Ego 식별자
    # 실제 ControlVehicle 대상 적합성은 미검증
    cmd.actor_info.id.value = "Ego"

    cmd.long_cmd_type = 1
    cmd.throttle = 0.0
    cmd.brake = 1.0
    cmd.steer = 0.0
    cmd.velocity = 0.0
    cmd.acceleration = 0.0
    cmd.frame = 0

    raw = cmd.SerializeToString()

    restored = control.VehicleCtrlCmd()
    restored.ParseFromString(raw)

    valid = (
        restored == cmd
        and restored.actor_info.id.value == "Ego"
        and restored.long_cmd_type == 1
        and restored.throttle == 0.0
        and restored.brake == 1.0
        and restored.steer == 0.0
        and restored.velocity == 0.0
        and restored.acceleration == 0.0
        and restored.frame == 0
    )

    object_field = (
        cmd.actor_info.DESCRIPTOR
        .fields_by_name["object_type"]
    )

    object_enum = object_field.enum_type

    print("MESSAGE_TYPE:", cmd.DESCRIPTOR.full_name)
    print("ACTOR_IDENTIFIER:", restored.actor_info.id.value)
    print("LONG_CMD_TYPE:", restored.long_cmd_type)
    print("THROTTLE:", restored.throttle)
    print("BRAKE:", restored.brake)
    print("STEER:", restored.steer)

    print("SERIALIZED_BYTES:", len(raw))
    print("ROUNDTRIP_VALID:", valid)

    print("===== OBJECT TYPE OPTIONS =====")
    for value in object_enum.values:
        print(value.name, "=", value.number)

    print("===== UNRESOLVED CONTRACT =====")
    print("OBJECT_TYPE_SELECTED: NO")
    print("CLIENT_KEY_VERIFIED: NO")
    print("SERVER_ACCEPTANCE_VERIFIED: NO")

    print("===== FINAL RESULT =====")
    print(
        "OFFLINE_BRAKE_CONTRACT:",
        "PASS" if valid else "CHECK_REQUIRED"
    )

except Exception as exc:
    print("TEST_ERROR:", type(exc).__name__)
    print("DETAIL:", str(exc)[:600])
    print("OFFLINE_BRAKE_CONTRACT: CHECK_REQUIRED")
    sys.exit(1)

finally:
    print("GRPC_REQUESTS_SENT: 0")
    print("ROS_COMMANDS_SENT: 0")
    print("REAL_BRAKE: NOT TESTED")
