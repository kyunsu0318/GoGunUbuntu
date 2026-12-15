#!/usr/bin/env python3
"""Read-only MORAI brake-state observer."""
import grpc
from kcity_morai_mode_probe_light import load

actor_get = load('morai/actor/actor_get.proto')

channel = grpc.insecure_channel('127.0.0.1:7789')

try:
    grpc.channel_ready_future(channel).result(timeout=3)

    get_all = channel.unary_unary(
        '/morai_sim_api.actor.Actor/GetAllActorsState',
        request_serializer=lambda x: x.SerializeToString(),
        response_deserializer=actor_get.ActorStates.FromString
    )

    req = actor_get.GetAllActorsFilter()
    req.vehicle = True
    states = get_all(req, timeout=3)

    ego = [
        s for s in states.states
        if s.actor_info.id.value == 'Ego'
        and s.actor_info.object_type == 1
    ]

    if len(ego) != 1:
        raise RuntimeError('EGO_NOT_UNIQUE')

    s = ego[0]

    print('EGO_ID:', s.actor_info.id.value)
    print('BRAKE_INPUT:', float(s.vehicle_state.brake))
    print('THROTTLE_INPUT:', float(s.vehicle_state.throttle))
    print('GEAR_MODE:', s.vehicle_state.gear_mode)
    print('READ_ONLY: YES')
    print('VEHICLE_COMMAND_SENT: NO')
    print('BRAKE_OBSERVER: PASS')

finally:
    channel.close()
