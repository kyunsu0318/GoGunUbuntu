from pathlib import Path
import sys

root = Path.home() / 'morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto'
if str(root) not in sys.path:
    sys.path.insert(0, str(root))

from morai.common import type_pb2, object_info_pb2
from morai.actor import actor_enum_pb2
from morai.map import link_info_pb2
from morai.infrastructure import infrastructure_enum_pb2
from morai.actor.actor_set_pb2 import VehicleGear, VehicleControlModeParam

AUTOWARE_TO_MORAI_GEAR = {
    22: actor_enum_pb2.GEAR_MODE_P,
    20: actor_enum_pb2.GEAR_MODE_R,
    1: actor_enum_pb2.GEAR_MODE_N,
    2: actor_enum_pb2.GEAR_MODE_D,
}

def build_gear_request(actor_info, autoware_gear):
    if autoware_gear not in AUTOWARE_TO_MORAI_GEAR:
        raise ValueError('Unsupported gear')
    if actor_info.id.value != 'Ego' or actor_info.object_type != 1:
        raise ValueError('Target must be the MORAI Ego vehicle')
    request = VehicleGear(
        gear=AUTOWARE_TO_MORAI_GEAR[autoware_gear]
    )
    request.actor_info.CopyFrom(actor_info)
    return request

def build_control_mode_request(actor_info, mode):
    allowed = {
        actor_enum_pb2.VEHICLE_CONTROL_KEYBOARD,
        actor_enum_pb2.VEHICLE_CONTROL_AUTO_MODE,
    }
    if mode not in allowed:
        raise ValueError('Unsupported control mode')
    if actor_info.id.value != 'Ego' or actor_info.object_type != 1:
        raise ValueError('Target must be the MORAI Ego vehicle')
    request = VehicleControlModeParam(mode=mode)
    request.actor_info.CopyFrom(actor_info)
    return request
