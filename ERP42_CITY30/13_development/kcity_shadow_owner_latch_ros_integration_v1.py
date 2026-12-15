#!/usr/bin/env python3
import copy
import fcntl
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

TOPIC = "/morai/kcity/owner_latched_shadow_test_v1"
TOOLS = Path.home() / "morai_ws/tools"

def get_node():
    import rclpy
    sys.path.insert(0, str(TOOLS))
    from kcity_arbiter_ros_dryrun_v2 import ArbiterV2
    return rclpy, ArbiterV2

def safe(node):
    gate = node.get("gate")
    op = node.get("op")
    ego = node.get("ego")
    candidate = node.get("candidate")

    if not (
        gate is not None and gate.data is True
        and op is not None and op.mode == 1
        and not op.is_autoware_control_enabled
        and ego is not None
        and candidate is not None
        and node.fresh("ego", 0.5)
        and node.fresh("gear", 1.0)
        and node.fresh("candidate", 0.5)
        and node.count_publishers("/ctrl_cmd") == 0
    ):
        return False, candidate

    v = ego.velocity
    speed = math.sqrt(
        v.x*v.x + v.y*v.y + v.z*v.z
    ) * 3.6

    return math.isfinite(speed) and speed <= 0.2, candidate

def owner(lock, latch):
    if latch.exists():
        print("OWNER_REJECTED: LATCHED", flush=True)
        return 7

    with lock.open("a+") as fd:
        try:
            fcntl.flock(
                fd, fcntl.LOCK_EX | fcntl.LOCK_NB
            )
        except BlockingIOError:
            print("OWNER_REJECTED: LOCK_BUSY", flush=True)
            return 8

        if latch.exists():
            print("OWNER_REJECTED: LATCHED", flush=True)
            return 7

        rclpy, ArbiterV2 = get_node()
        rclpy.init()
        node = ArbiterV2()
        pub = None
        published = 0
        start = time.monotonic()

        try:
            while time.monotonic() - start < 9:
                rclpy.spin_once(
                    node, timeout_sec=0.05
                )

                if latch.exists():
                    print("OWNER_STOP: LATCHED", flush=True)
                    return 7

                healthy, candidate = safe(node)

                if not healthy:
                    if published:
                        print("OWNER_STOP: SAFETY_LOST",
                              flush=True)
                        return 9
                    continue

                if pub is None:
                    pub = node.create_publisher(
                        type(candidate), TOPIC, 10
                    )
                    print("SHADOW_PUBLISHER_READY: YES",
                          flush=True)

                msg = copy.deepcopy(candidate)
                msg.longl_cmd_type = 1
                msg.accel = 0.0
                msg.brake = 1.0
                msg.front_steer = 0.0
                msg.rear_steer = 0.0
                msg.velocity = 0.0
                msg.acceleration = 0.0

                if latch.exists():
                    print("OWNER_STOP: LATCHED", flush=True)
                    return 7

                pub.publish(msg)
                published += 1

                if published == 1:
                    print("SHADOW_FIRST_MESSAGE: BRAKE_ONLY",
                          flush=True)

            print("OWNER_TIMEOUT: NO_LATCH", flush=True)
            return 10

        finally:
            if pub is not None:
                node.destroy_publisher(pub)
            node.destroy_node()
            rclpy.try_shutdown()

def test():
    rclpy, ArbiterV2 = get_node()

    print("===== LIVE ROS SHADOW INTEGRATION =====",
          flush=True)
    print("REAL_CONTROL: OFF")

    rclpy.init()
    node = ArbiterV2()
    seen = []
    bad = []
    child = None

    try:
        end = time.monotonic() + 2.5

        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

        ok, candidate = safe(node)

        existing_pub = node.count_publishers(TOPIC)
        existing_sub = node.count_subscribers(TOPIC)

        ok = (
            ok
            and existing_pub == 0
            and existing_sub == 0
        )

        print("LIVE_PREFLIGHT:",
              "PASS" if ok else "FAIL")
        print("CTRL_PUBLISHERS:",
              node.count_publishers("/ctrl_cmd"))
        print("EXISTING_TEST_TOPIC_PUB:", existing_pub)
        print("EXISTING_TEST_TOPIC_SUB:", existing_sub)

        if not ok:
            return 1

        def on_shadow(m):
            seen.append(m)

            if not (
                m.longl_cmd_type == 1
                and m.accel == 0.0
                and m.brake == 1.0
                and m.front_steer == 0.0
                and m.rear_steer == 0.0
                and m.velocity == 0.0
                and m.acceleration == 0.0
            ):
                bad.append(m)

        node.create_subscription(
            type(candidate), TOPIC, on_shadow, 10
        )

        with tempfile.TemporaryDirectory(
            prefix="kcity_live_shadow_gate_"
        ) as directory:

            base = Path(directory)
            lock = base / "owner.lock"
            latch = base / "latch.json"

            args = [
                sys.executable,
                __file__,
                "--owner",
                str(lock),
                str(latch)
            ]

            try:
                child = subprocess.Popen(
                    args,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True
                )

                deadline = time.monotonic() + 3.5

                while time.monotonic() < deadline:
                    rclpy.spin_once(
                        node, timeout_sec=0.05
                    )
                    if child.poll() is not None:
                        break

                print("SHADOW_MESSAGES:", len(seen))
                print("UNSAFE_SHADOW_MESSAGES:", len(bad))

                if (
                    child.poll() is not None
                    or len(seen) < 5
                    or bad
                ):
                    if child.poll() is not None:
                        out, _ = child.communicate(timeout=2)
                        print("OWNER_OUTPUT:", out[-1200:])
                    print("INTEGRATION_RESULT: CHECK_REQUIRED")
                    return 1

                contender = subprocess.run(
                    args,
                    capture_output=True,
                    text=True,
                    timeout=3
                )

                exclusive = (
                    contender.returncode == 8
                    and "OWNER_REJECTED: LOCK_BUSY"
                    in contender.stdout
                )

                print("SECOND_OWNER_REJECTED:", exclusive)

                if not exclusive:
                    return 1

                payload = {
                    "state": "BLOCKED",
                    "reason": "TEST_LATCH_INJECTED",
                    "scope": "ISOLATED_SHADOW_ONLY"
                }

                temp = base / "latch.tmp"
                temp.write_text(json.dumps(payload))
                os.replace(temp, latch)

                print("TEST_LATCH_INJECTED: YES")

                output, _ = child.communicate(timeout=3)

                stopped = (
                    child.returncode == 7
                    and "OWNER_STOP: LATCHED" in output
                )

                print("OWNER_STOPPED_ON_LATCH:", stopped)

                # 기존 구독자의 대기 메시지는 판정에서 제외한다.
                # Owner 종료 이후 새 구독자를 만들어 검증한다.
                fresh_received = []

                fresh_sub = node.create_subscription(
                    type(candidate),
                    TOPIC,
                    lambda msg: fresh_received.append(msg),
                    10
                )

                probe_deadline = time.monotonic() + 1.5

                while time.monotonic() < probe_deadline:
                    rclpy.spin_once(
                        node, timeout_sec=0.05
                    )

                remaining_pubs = node.count_publishers(TOPIC)

                print(
                    "FRESH_SUBSCRIBER_MESSAGES:",
                    len(fresh_received)
                )
                print(
                    "SHADOW_PUBLISHERS_AFTER_STOP:",
                    remaining_pubs
                )

                quiet = (
                    remaining_pubs == 0
                    and len(fresh_received) == 0
                )

                node.destroy_subscription(fresh_sub)

                print("SHADOW_QUIET_AFTER_LATCH:", quiet)

                restart = subprocess.run(
                    args,
                    capture_output=True,
                    text=True,
                    timeout=3
                )

                rejected = (
                    restart.returncode == 7
                    and "OWNER_REJECTED: LATCHED"
                    in restart.stdout
                )

                print("RESTART_REJECTED:", rejected)

                final_owners = node.count_publishers(
                    "/ctrl_cmd"
                )
                print("CTRL_PUBLISHERS_FINAL:",
                      final_owners)

                passed = (
                    len(seen) >= 5
                    and not bad
                    and exclusive
                    and stopped
                    and quiet
                    and rejected
                    and final_owners == 0
                )

                print("===== FINAL RESULT =====")
                print(
                    "SHADOW_OWNER_LATCH_ROS_INTEGRATION:",
                    "PASS" if passed else "CHECK_REQUIRED"
                )
                print("PRODUCTION_LOCK_CHANGED: NO")
                print("PRODUCTION_LATCH_CHANGED: NO")
                print("REAL_CTRL_CMD_SENT: NO")
                print("GRPC_CONTROL_SENT: NO")

                return 0 if passed else 1

            finally:
                if child is not None and child.poll() is None:
                    child.terminate()
                    try:
                        child.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        child.kill()
                        child.wait(timeout=2)

    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "--owner":
        sys.exit(owner(
            Path(sys.argv[2]),
            Path(sys.argv[3])
        ))
    elif len(sys.argv) == 2 and sys.argv[1] == "--test":
        sys.exit(test())
    else:
        sys.exit("Usage: --test")
