#!/usr/bin/env python3
"""Stationary MORAI brake feedback test with mode restoration."""
import os
import sys
import time
import fcntl
import subprocess
from pathlib import Path

import rclpy
from kcity_live_mode_roundtrip_preflight_v1 import Preflight

CHILD = r'''
import os
import time
import sys
import grpc
from kcity_morai_mode_probe_light import load

fd = int(os.environ["KCITY_TEST_LOCK_FD"])
os.fstat(fd)

actor_get = load("morai/actor/actor_get.proto")
actor_set = load("morai/actor/actor_set.proto")
actor_ctrl = load("morai/actor/actor_control.proto")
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
    actor_get.CurVehicleControlMode
)
set_mode = rpc("SetVehicleControlMode", result_pb.Result)
control = rpc("ControlVehicle", result_pb.Result)

def ego_state():
    req = actor_get.GetAllActorsFilter()
    req.vehicle = True
    states = get_all(req, timeout=3).states
    matches = [
        x for x in states
        if x.actor_info.id.value == "Ego"
        and x.actor_info.object_type == 1
    ]
    if len(states) != 1 or len(matches) != 1:
        raise RuntimeError("EGO_NOT_ISOLATED")
    return matches[0]

ego = ego_state()
info = ego.actor_info

def mode():
    return get_mode(info, timeout=3).mode

def change(target):
    p = actor_set.VehicleControlModeParam()
    p.actor_info.CopyFrom(info)
    p.mode = target
    return set_mode(p, timeout=3).status == 1

# KCITY_V2_P_GEAR_REQUIREMENT
# 제어권 전환 전 P 기어 확인
initial_ego = ego_state()
initial_gear = int(
    initial_ego.vehicle_state.gear_mode
)
print("INITIAL_GEAR:", initial_gear, flush=True)

if initial_gear != 1:
    sys.exit("ABORT: PARK_GEAR_REQUIRED")

initial = mode()
print("INITIAL_MODE:", initial, flush=True)

if initial != 1:
    sys.exit("ABORT: INITIAL_MODE_NOT_KEYBOARD")

restored = False
brake_accepted = False
feedback_verified = False

try:
    if not change(3):
        raise RuntimeError("AUTO_TRANSITION_REJECTED")
    if mode() != 3:
        raise RuntimeError("AUTO_NOT_CONFIRMED")

    print("AUTO_MODE: CONFIRMED", flush=True)

    cmd = actor_ctrl.VehicleCtrlCmd()
    cmd.actor_info.CopyFrom(info)
    cmd.long_cmd_type = 1
    cmd.throttle = 0.0
    cmd.brake = 1.0
    cmd.steer = 0.0
    cmd.velocity = 0.0
    cmd.acceleration = 0.0
    cmd.frame = 0

    print("BRAKE_REQUEST: SENDING", flush=True)
    response = control(cmd, timeout=3)
    brake_accepted = response.status == 1
    print("BRAKE_ACCEPTED:", brake_accepted, flush=True)

    if brake_accepted:
        samples = []
        feedback_start = time.monotonic()

        while time.monotonic() - feedback_start < 2.0:
            state = ego_state()
            vehicle = state.vehicle_state
            samples.append((
                round(
                    time.monotonic() - feedback_start, 4
                ),
                int(vehicle.gear_mode),
                float(vehicle.brake),
                float(vehicle.throttle),
            ))
            time.sleep(0.02)

        print(
            "FEEDBACK_FORMAT: seconds,gear,brake,throttle"
        )
        print("FEEDBACK_SAMPLE_COUNT:", len(samples))
        print("FEEDBACK_FIRST_10:", samples[:10])
        print("FEEDBACK_LAST_10:", samples[-10:])

        print("BRAKE_FEEDBACK_SAMPLES:", samples, flush=True)
        feedback_verified = any(x[2] >= 0.8 for x in samples)
        print(
            "BRAKE_FEEDBACK_VERIFIED:",
            feedback_verified, flush=True
        )

finally:
    for attempt in range(3):
        try:
            accepted = change(1)
            observed = mode()
            restored = accepted and observed == 1
            print(
                "RESTORE_ATTEMPT:", attempt + 1,
                "MODE:", observed,
                "OK:", restored, flush=True
            )
            if restored:
                break
        except Exception as exc:
            print("RESTORE_ERROR:", repr(exc), flush=True)
        time.sleep(0.2)

    channel.close()

if not restored:
    sys.exit("CRITICAL: KEYBOARD_RESTORE_UNCONFIRMED")

if not brake_accepted or not feedback_verified:
    sys.exit("FAIL: BRAKE_FEEDBACK_UNVERIFIED")

print("LIVE_STATIONARY_BRAKE_TEST: PASS")
print("KEYBOARD_RESTORED: True")
print("THROTTLE_COMMAND: 0.0")
'''

def main():
    rclpy.init()
    node = Preflight()
    fd = None

    try:
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        if not node.check():
            print("ABORT: PREFLIGHT_BLOCKED")
            return 1

        print("실제 MORAI에 brake=1.0을 1회 전송합니다.")

        if input("승인하려면 BRAKE-TEST 입력: ").strip() != "BRAKE-TEST":
            print("CANCELLED: NO COMMAND SENT")
            return 0

        path = (
            Path.home()
            / "morai_ws/state/kcity_output_owner.lock"
        )
        path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(
            str(path), os.O_RDWR | os.O_CREAT, 0o600
        )

        try:
            fcntl.flock(
                fd, fcntl.LOCK_EX | fcntl.LOCK_NB
            )
        except BlockingIOError:
            print("ABORT: OUTPUT_LEASE_BUSY")
            return 1

        for _ in range(5):
            rclpy.spin_once(
                node, timeout_sec=0.05
            )

        if not node.check():
            print("ABORT: FINAL_PREFLIGHT_BLOCKED")
            return 1

        env = os.environ.copy()
        env["KCITY_TEST_LOCK_FD"] = str(fd)

        proc = subprocess.run(
            [
                str(
                    Path.home()
                    / "morai_ws/gear_bridge_venv/bin/python"
                ),
                "-u", "-c", CHILD
            ],
            env=env,
            pass_fds=(fd,),
        )
        return proc.returncode

    finally:
        if fd is not None:
            os.close(fd)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
