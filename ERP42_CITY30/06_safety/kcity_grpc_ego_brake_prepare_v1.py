#!/usr/bin/env python3
import sys
import ast
import time
import math
import grpc
import rclpy
import importlib
from pathlib import Path
from google.protobuf.descriptor_pb2 import FileDescriptorProto

ROOT = Path.home() / "morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path.home() / "morai_ws/tools"))

from kcity_arbiter_ros_dryrun_v2 import ArbiterV2

loaded = set()

def load_proto(proto):
    if proto.startswith("google/"):
        return None

    name = proto[:-6].replace("/", ".") + "_pb2"
    if proto in loaded:
        return importlib.import_module(name)

    path = ROOT / proto.replace(".proto", "_pb2.py")
    tree = ast.parse(path.read_text())

    descriptor = None
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "AddSerializedFile"
            and node.args
            and isinstance(node.args[0], ast.Constant)
            and isinstance(node.args[0].value, bytes)
        ):
            descriptor = FileDescriptorProto()
            descriptor.ParseFromString(node.args[0].value)
            break

    if descriptor is None:
        raise RuntimeError("Descriptor missing: " + proto)

    for dependency in descriptor.dependency:
        load_proto(dependency)

    module = importlib.import_module(name)
    loaded.add(proto)
    return module

def main():
    print("===== EGO GRPC BRAKE PREPARE V1 =====")
    print("MODE: READ ONLY + LOCAL MESSAGE BUILD", flush=True)

    rclpy.init()
    node = ArbiterV2()
    channel = None

    try:
        speeds = []
        positions = []
        last_rx = None
        deadline = time.monotonic() + 2.0

        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not node.fresh("ego", 0.5):
                continue

            rx = node.data["ego"][1]
            if rx == last_rx:
                continue

            last_rx = rx
            ego = node.get("ego")
            v = ego.velocity
            p = ego.position

            speeds.append(
                math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z) * 3.6
            )
            positions.append((p.x, p.y, p.z))

        gate = node.get("gate")
        op = node.get("op")
        owners = node.count_publishers("/ctrl_cmd")
        drift = (
            math.dist(positions[0], positions[-1])
            if len(positions) >= 2 else float("inf")
        )

        safe = (
            len(speeds) >= 10
            and all(math.isfinite(s) for s in speeds)
            and max(speeds) <= 0.2
            and math.isfinite(drift)
            and drift <= 0.05
            and node.fresh("gear", 1.0)
            and gate is not None
            and gate.data is True
            and op is not None
            and op.mode == 1
            and not op.is_autoware_control_enabled
            and owners == 0
        )

        print("SAFETY_STATE:", "PASS" if safe else "FAIL")
        print("CTRL_PUBLISHERS:", owners)

        if not safe:
            return 1

        actor_get = load_proto("morai/actor/actor_get.proto")
        actor_ctrl = load_proto("morai/actor/actor_control.proto")

        channel = grpc.insecure_channel("127.0.0.1:7789")
        grpc.channel_ready_future(channel).result(timeout=3)

        get_all = channel.unary_unary(
            "/morai_sim_api.actor.Actor/GetAllActorsState",
            request_serializer=lambda m: m.SerializeToString(),
            response_deserializer=actor_get.ActorStates.FromString
        )

        request = actor_get.GetAllActorsFilter()
        request.vehicle = True

        actors = get_all(request, timeout=3)

        matches = [
            s.actor_info for s in actors.states
            if (
                s.actor_info.id.value == "Ego"
                and s.actor_info.object_type == 1
            )
        ]

        print("EGO_MATCHES:", len(matches))

        if len(matches) != 1:
            return 1

        info = matches[0]

        cmd = actor_ctrl.VehicleCtrlCmd()
        cmd.actor_info.CopyFrom(info)
        cmd.long_cmd_type = 1
        cmd.throttle = 0.0
        cmd.brake = 1.0
        cmd.steer = 0.0
        cmd.velocity = 0.0
        cmd.acceleration = 0.0
        cmd.frame = 0

        raw = cmd.SerializeToString()
        restored = actor_ctrl.VehicleCtrlCmd()
        restored.ParseFromString(raw)

        valid = (
            restored == cmd
            and restored.actor_info == info
            and restored.actor_info.id.value == "Ego"
            and restored.actor_info.object_type == 1
            and restored.long_cmd_type == 1
            and restored.throttle == 0.0
            and restored.brake == 1.0
            and restored.steer == 0.0
        )

        print("SERVER_EGO_ID:", info.id.value)
        print("SERVER_OBJECT_TYPE:", info.object_type)
        print("BRAKE_TYPE:", cmd.long_cmd_type)
        print("THROTTLE:", cmd.throttle)
        print("BRAKE:", cmd.brake)
        print("MESSAGE_ROUNDTRIP:", valid)

        print(
            "EGO_BRAKE_PREPARE:",
            "PASS" if valid else "CHECK_REQUIRED"
        )

        return 0 if valid else 1

    except Exception as exc:
        print("PREPARE_ERROR:", type(exc).__name__)
        print("DETAIL:", str(exc)[:400])
        return 1

    finally:
        if channel is not None:
            channel.close()

        node.destroy_node()
        rclpy.try_shutdown()

        print("CONTROL_VEHICLE_CALLED: NO")
        print("SET_CONTROL_MODE_CALLED: NO")
        print("ROS_CTRL_CMD_PUBLISHED: NO")
        print("REAL_BRAKING: NOT TESTED")

if __name__ == "__main__":
    sys.exit(main())
