#!/usr/bin/env python3
"""Live mode round trip. No vehicle control command."""
import sys
import grpc
from kcity_morai_mode_probe_light import load

actor_get = load("morai/actor/actor_get.proto")
actor_set = load("morai/actor/actor_set.proto")
result_pb = load("morai/common/result.proto")

channel = grpc.insecure_channel("127.0.0.1:7789")

def rpc(name, response_type):
    return channel.unary_unary(
        "/morai_sim_api.actor.Actor/" + name,
        request_serializer=lambda m: m.SerializeToString(),
        response_deserializer=response_type.FromString,
    )

get_all = rpc("GetAllActorsState", actor_get.ActorStates)
get_mode = rpc(
    "GetVehicleControlMode",
    actor_get.CurVehicleControlMode,
)
set_mode = rpc("SetVehicleControlMode", result_pb.Result)

f = actor_get.GetAllActorsFilter()
f.vehicle = True
states = get_all(f, timeout=3).states
ego = [
    a for a in states
    if a.actor_info.id.value == "Ego"
    and a.actor_info.object_type == 1
]

if len(states) != 1 or len(ego) != 1:
    sys.exit("ABORT: EGO_NOT_ISOLATED")

info = ego[0].actor_info
initial = get_mode(info, timeout=3).mode
print("INITIAL_MODE:", initial, flush=True)

if initial != 1:
    sys.exit("ABORT: INITIAL_MODE_NOT_KEYBOARD")

def change(target):
    p = actor_set.VehicleControlModeParam()
    p.actor_info.CopyFrom(info)
    p.mode = target
    return set_mode(p, timeout=3).status == 1

attempted = False
restored = False
accepted = False
observed = None

try:
    attempted = True
    accepted = change(3)
    observed = get_mode(info, timeout=3).mode
    print("AUTO_ACCEPTED:", accepted, flush=True)
    print("AUTO_OBSERVED:", observed, flush=True)
finally:
    if attempted:
        try:
            restore_accepted = change(1)
            restored_mode = get_mode(info, timeout=3).mode
            restored = (
                restore_accepted and restored_mode == 1
            )
            print(
                "RESTORE_ACCEPTED:",
                restore_accepted,
                flush=True,
            )
            print(
                "RESTORED_MODE:",
                restored_mode,
                flush=True,
            )
            print(
                "KEYBOARD_RESTORED:",
                restored,
                flush=True,
            )
        except Exception as e:
            print(
                "CRITICAL_RESTORE_ERROR:",
                repr(e),
                flush=True,
            )
    channel.close()

if not restored:
    sys.exit("CRITICAL: KEYBOARD_RESTORE_UNCONFIRMED")

if not accepted or observed != 3:
    sys.exit("FAIL: AUTO_TRANSITION_UNCONFIRMED")

print("LIVE_MODE_ROUNDTRIP: PASS")
print("BRAKE_COMMAND_SENT: NO")
print("THROTTLE_COMMAND_SENT: NO")
