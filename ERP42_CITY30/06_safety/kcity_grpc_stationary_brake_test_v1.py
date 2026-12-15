#!/usr/bin/env python3
import sys, ast, math, time, importlib, grpc, rclpy
from pathlib import Path
from google.protobuf.descriptor_pb2 import FileDescriptorProto

ROOT = Path.home() / "morai_ws/morai_grpc_official/scripts/lib/grpc/src/proto"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path.home() / "morai_ws/tools"))

from kcity_arbiter_ros_dryrun_v2 import ArbiterV2

loaded = set()

def load(proto):
    if proto.startswith("google/"):
        return None
    name = proto[:-6].replace("/", ".") + "_pb2"
    if proto in loaded:
        return importlib.import_module(name)

    p = ROOT / proto.replace(".proto", "_pb2.py")
    tree = ast.parse(p.read_text())
    desc = None

    for x in ast.walk(tree):
        if (isinstance(x, ast.Call)
            and isinstance(x.func, ast.Attribute)
            and x.func.attr == "AddSerializedFile"
            and x.args
            and isinstance(x.args[0], ast.Constant)
            and isinstance(x.args[0].value, bytes)):
            desc = FileDescriptorProto()
            desc.ParseFromString(x.args[0].value)
            break

    if desc is None:
        raise RuntimeError("Missing descriptor: " + proto)

    for dependency in desc.dependency:
        load(dependency)

    module = importlib.import_module(name)
    loaded.add(proto)
    return module


def main():
    print("===== STATIONARY GRPC BRAKE TEST =====", flush=True)
    print("ONE BRAKE REQUEST | NO DRIVE | NO MODE CHANGE")

    rclpy.init()
    node = ArbiterV2()
    channel = None
    sent = False

    try:
        speeds, positions, baseline_brakes = [], [], []
        last_rx = None
        end = time.monotonic() + 2.0

        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not node.fresh("ego", 0.5):
                continue
            rx = node.data["ego"][1]
            if rx == last_rx:
                continue
            last_rx = rx
            e = node.get("ego")
            v, p = e.velocity, e.position
            speeds.append(math.sqrt(
                v.x*v.x + v.y*v.y + v.z*v.z
            ) * 3.6)
            positions.append((p.x, p.y, p.z))
            baseline_brakes.append(float(e.brake))

        gate, op = node.get("gate"), node.get("op")
        owners = node.count_publishers("/ctrl_cmd")
        shadow = node.count_publishers(
            "/morai/kcity/arbiter/shadow_ctrl_cmd_v2"
        )
        drift = (
            math.dist(positions[0], positions[-1])
            if len(positions) >= 2 else float("inf")
        )

        safe = (
            len(speeds) >= 20
            and all(math.isfinite(x) for x in speeds)
            and max(speeds) <= 0.2
            and math.isfinite(drift) and drift <= 0.05
            and max(baseline_brakes) < 0.2
            and node.fresh("gear", 1.0)
            and gate is not None and gate.data is True
            and op is not None and op.mode == 1
            and not op.is_autoware_control_enabled
            and node.get("supervisor") is not None
            and owners == 0 and shadow == 0
        )

        print("PREFLIGHT:", "PASS" if safe else "FAIL")
        print("CTRL_PUBLISHERS:", owners)
        print("SHADOW_PUBLISHERS:", shadow)
        print("MAX_SPEED_KMH:",
              round(max(speeds), 6) if speeds else "NO_DATA")
        print("POSITION_DRIFT_M:", round(drift, 5))
        print("INITIAL_ROS_BRAKE:",
              round(baseline_brakes[-1], 4)
              if baseline_brakes else "NO_DATA")

        if not safe:
            print("ABORT: NO BRAKE REQUEST SENT")
            return 1

        actor_get = load("morai/actor/actor_get.proto")
        actor_ctrl = load("morai/actor/actor_control.proto")
        common = load("morai/common/object_info.proto")
        result_pb = load("morai/common/result.proto")

        channel = grpc.insecure_channel("127.0.0.1:7789")
        grpc.channel_ready_future(channel).result(timeout=3)

        get_all = channel.unary_unary(
            "/morai_sim_api.actor.Actor/GetAllActorsState",
            request_serializer=lambda m: m.SerializeToString(),
            response_deserializer=actor_get.ActorStates.FromString
        )

        get_mode = channel.unary_unary(
            "/morai_sim_api.actor.Actor/GetVehicleControlMode",
            request_serializer=lambda m: m.SerializeToString(),
            response_deserializer=actor_get.CurVehicleControlMode.FromString
        )

        request = actor_get.GetAllActorsFilter()
        request.vehicle = True
        actors = get_all(request, timeout=3)

        matches = [
            s for s in actors.states
            if s.actor_info.id.value == "Ego"
            and s.actor_info.object_type == 1
        ]

        if len(actors.states) != 1 or len(matches) != 1:
            print("ABORT: EGO NOT ISOLATED")
            return 1

        ego_info = common.ObjectInfo()
        ego_info.CopyFrom(matches[0].actor_info)
        mode = get_mode(ego_info, timeout=3)

        print("EGO_ID:", ego_info.id.value)
        print("MORAI_MODE:", mode.mode)

        if mode.mode != 3:
            print("ABORT: MORAI NOT IN AUTO_MODE")
            return 1

        cmd = actor_ctrl.VehicleCtrlCmd()
        cmd.actor_info.CopyFrom(ego_info)
        cmd.long_cmd_type = 1
        cmd.throttle = 0.0
        cmd.brake = 1.0
        cmd.steer = 0.0
        cmd.velocity = 0.0
        cmd.acceleration = 0.0
        cmd.frame = 0

        print("===== MANUAL CONFIRMATION =====", flush=True)
        print("정지 상태 MORAI Ego에 brake=1.0을 1회 전송합니다.")
        answer = input("진행하려면 BRAKE 입력 (그 외 취소): ").strip()

        if answer != "BRAKE":
            print("CANCELLED: NO COMMAND SENT")
            return 0

        # 승인 직후 핵심 차단 상태 재확인
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.02)

        g, o = node.get("gate"), node.get("op")
        if not (
            g is not None and g.data is True
            and o is not None and o.mode == 1
            and not o.is_autoware_control_enabled
            and node.fresh("ego", 0.5)
            and node.count_publishers("/ctrl_cmd") == 0
            and node.count_publishers(
                "/morai/kcity/arbiter/shadow_ctrl_cmd_v2"
            ) == 0
        ):
            print("ABORT: CONDITIONS CHANGED")
            return 1

        rpc = channel.unary_unary(
            "/morai_sim_api.actor.Actor/ControlVehicle",
            request_serializer=lambda m: m.SerializeToString(),
            response_deserializer=result_pb.Result.FromString
        )

        # GRPC_SHARED_BRAKE_LOCK_V1
        # Stop Guard / V5와 동일한 잠금 사용
        import os
        import fcntl

        lock_path = (
            Path.home()
            / "morai_ws/state/kcity_output_owner.lock"
        )
        lock_path.parent.mkdir(
            parents=True, exist_ok=True
        )

        fd = os.open(
            str(lock_path),
            os.O_RDWR | os.O_CREAT,
            0o600
        )

        try:
            try:
                fcntl.flock(
                    fd, fcntl.LOCK_EX | fcntl.LOCK_NB
                )
            except BlockingIOError:
                print(
                    "BRAKE_REQUEST_BLOCKED: OUTPUT_OWNER_BUSY"
                )
                return 1

            # 잠금 확보 후 출력 발행자 수 재확인
            if node.count_publishers("/ctrl_cmd") != 0:
                print(
                    "BRAKE_REQUEST_BLOCKED: CTRL_CMD_OWNER_ACTIVE"
                )
                return 1

            # KCITY_BRAKE_LAST_MOMENT_RECHECK_V1
            # 출력 잠금 보유 중 MORAI 모드와 ROS 상태 재확인
            current_mode = get_mode(ego_info, timeout=3.0)
            print("MODE_RECHECK:", current_mode.mode)

            if current_mode.mode != 3:
                print("ABORT: AUTO_MODE_LOST")
                return 1

            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.02)

            gate_now = node.get("gate")
            op_now = node.get("op")

            conditions_ok = (
                gate_now is not None
                and gate_now.data is True
                and op_now is not None
                and op_now.mode == 1
                and not op_now.is_autoware_control_enabled
                and node.fresh("ego", 0.5)
                and node.count_publishers("/ctrl_cmd") == 0
                and node.count_publishers(
                    "/morai/kcity/arbiter/shadow_ctrl_cmd_v2"
                ) == 0
            )

            if not conditions_ok:
                print("ABORT: FINAL_SAFETY_RECHECK_FAILED")
                return 1

            print("FINAL_SAFETY_RECHECK: PASS")

            sent = True
            print(
                "CONTROL_VEHICLE: SENDING BRAKE",
                flush=True
            )
            reply = rpc(cmd, timeout=3.0)

        finally:
            os.close(fd)


        accepted = reply.status == 1
        print("SERVER_RESPONSE:", reply)
        print("SERVER_ACCEPTED:", accepted)

        ros_brakes, grpc_brakes = [], []
        end = time.monotonic() + 2.5
        last_rx = None

        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

            if node.fresh("ego", 0.5):
                rx = node.data["ego"][1]
                if rx != last_rx:
                    ros_brakes.append(float(node.get("ego").brake))
                    last_rx = rx

            if len(ros_brakes) % 10 == 0:
                try:
                    s = get_all(request, timeout=1)
                    for x in s.states:
                        if x.actor_info.id.value == "Ego":
                            grpc_brakes.append(
                                float(x.vehicle_state.brake)
                            )
                except grpc.RpcError:
                    pass

        ros_max = max(ros_brakes) if ros_brakes else None
        grpc_max = max(grpc_brakes) if grpc_brakes else None

        observed = (
            (ros_max is not None and ros_max >= 0.8)
            or (grpc_max is not None and grpc_max >= 0.8)
        )

        print("===== FINAL RESULT =====")
        print("ROS_BRAKE_MAX:", ros_max)
        print("GRPC_BRAKE_MAX:", grpc_max)
        print("BRAKE_INPUT_OBSERVED:", observed)
        print("STATIONARY_BRAKE_TEST:",
              "PASS" if accepted and observed
              else "CHECK_REQUIRED")
        print("DECELERATION_TEST: NOT PERFORMED")
        return 0 if accepted and observed else 1

    except Exception as exc:
        print("TEST_ERROR:", type(exc).__name__)
        print("DETAIL:", str(exc)[:500])
        return 1

    finally:
        if channel is not None:
            channel.close()
        node.destroy_node()
        rclpy.try_shutdown()
        print("BRAKE_REQUEST_ATTEMPTED:", sent)
        print("ROS_CTRL_CMD_PUBLISHED: NO")
        print("MODE_CHANGED: NO")


if __name__ == "__main__":
    sys.exit(main())
