#!/usr/bin/env python3
import sys
import json
import time
import math
import socket
import tempfile
import subprocess
import os

from pathlib import Path
from datetime import datetime, timezone
from collections import deque

STATE = (
    Path.home()
    / "morai_ws/state/kcity_runtime_watchdog_shadow_v1.json"
)

def is_blocked(path):
    try:
        return json.loads(path.read_text()).get("state") == "BLOCKED"
    except FileNotFoundError:
        return False
    except (ValueError, OSError):
        return True

def latch(path, reasons):
    if is_blocked(path):
        return False

    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "state": "BLOCKED",
        "since_utc": datetime.now(timezone.utc).isoformat(),
        "reasons": sorted(set(reasons)),
        "scope": "SHADOW_DIAGNOSTIC_ONLY"
    }

    temporary = path.with_name(
        path.name + ".tmp." + str(os.getpid())
    )

    try:
        with temporary.open("x") as f:
            json.dump(payload, f, indent=2)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temporary, path)
    finally:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass

    return True

def self_test():
    print("===== WATCHDOG SELF TEST =====")

    with tempfile.TemporaryDirectory() as directory:
        p = Path(directory) / "state.json"

        assert not is_blocked(p)
        assert latch(p, ["SIMULATOR_DOWN"])
        assert is_blocked(p)
        assert not latch(p, ["HEALTH_RESTORED"])

        data = json.loads(p.read_text())
        assert data["reasons"] == ["SIMULATOR_DOWN"]

        p.write_text("{BROKEN JSON")
        assert is_blocked(p)

    print("FAULT_INJECTION: PASS")
    print("RESTART_PERSISTENCE: PASS")
    print("CORRUPT_STATE_FAIL_CLOSED: PASS")
    print("REAL_CONTROL_COMMAND: NONE")

def simulator_running():
    try:
        p = subprocess.run(
            ["ps", "-eo", "args="],
            capture_output=True,
            text=True,
            timeout=1.5,
            check=True
        )
        return any(
            "/Project/Simulator/" in line
            and "Simulator.x86_64" in line
            for line in p.stdout.splitlines()
        )
    except (subprocess.SubprocessError, OSError):
        return False

def grpc_ready():
    try:
        with socket.create_connection(
            ("127.0.0.1", 7789), timeout=0.25
        ):
            return True
    except OSError:
        return False

def observe():
    if is_blocked(STATE):
        print("SHADOW_LATCH: ALREADY_BLOCKED")
        print("FILE:", STATE)
        print("AUTO_CLEAR: NO")
        return 2

    import rclpy

    sys.path.insert(
        0, str(Path.home() / "morai_ws/tools")
    )
    from kcity_arbiter_ros_dryrun_v2 import ArbiterV2

    print("===== LIVE SHADOW WATCHDOG =====")
    print("MONITOR_SECONDS: 10")
    print("NO_ACTUATION: YES", flush=True)

    rclpy.init()
    node = None

    consecutive_faults = 0
    fault_samples = 0
    checks = 0
    motion = deque()

    start = time.monotonic()
    next_check = start + 2.0
    last_print = start
    blocked = False

    try:
        node = ArbiterV2()

        while time.monotonic() - start < 10.0:
            rclpy.spin_once(
                node, timeout_sec=0.025
            )

            now = time.monotonic()
            if now < next_check:
                continue

            next_check = now + 0.25

            gate = node.get("gate")
            op = node.get("op")
            ego = node.get("ego")
            issues = []

            if not simulator_running():
                issues.append("SIMULATOR_DOWN")

            if not grpc_ready():
                issues.append("GRPC_TCP_DOWN")

            if not node.fresh("ego", 0.5) or ego is None:
                issues.append("EGO_STALE")
            else:
                v = ego.velocity
                p = ego.position

                speed = math.sqrt(
                    v.x*v.x + v.y*v.y + v.z*v.z
                ) * 3.6

                if not math.isfinite(speed) or speed > 0.2:
                    issues.append("VEHICLE_SPEED")

                motion.append((
                    now, (p.x, p.y, p.z)
                ))

                while (
                    motion
                    and now - motion[0][0] > 4.0
                ):
                    motion.popleft()

                if (
                    len(motion) >= 2
                    and now - motion[0][0] > 3.5
                ):
                    drift = math.dist(
                        motion[0][1],
                        motion[-1][1]
                    )
                    if drift > 0.05:
                        issues.append("POSITION_DRIFT")

            if not node.fresh("gear", 1.0):
                issues.append("GEAR_STALE")

            if not node.fresh("candidate", 0.5):
                issues.append("V5_CANDIDATE_STALE")

            if gate is None or gate.data is not True:
                issues.append("GATE_NOT_PAUSED")

            if (
                op is None
                or op.mode != 1
                or op.is_autoware_control_enabled
            ):
                issues.append("OPERATION_NOT_STOP")

            if node.count_publishers("/ctrl_cmd") != 0:
                issues.append("CTRL_PUBLISHER_PRESENT")

            checks += 1

            if issues:
                consecutive_faults += 1
                fault_samples += 1
            else:
                consecutive_faults = 0

            if now - last_print >= 2.0:
                print(
                    "CHECK:", checks,
                    "CONSECUTIVE_FAULTS:",
                    consecutive_faults,
                    "ISSUES:",
                    ",".join(issues) or "NONE",
                    flush=True
                )
                last_print = now

            if consecutive_faults >= 3:
                latch(STATE, issues)
                blocked = True

                print(
                    "SHADOW_LATCH_WRITTEN: BLOCKED"
                )
                print("FAULTS:", ",".join(issues))
                break

        print("===== WATCHDOG RESULT =====")
        print("OBSERVATION_CHECKS:", checks)
        print("FAULT_SAMPLES:", fault_samples)
        print(
            "SHADOW_LATCH:",
            "BLOCKED" if is_blocked(STATE)
            else "NOT_TRIGGERED"
        )
        print(
            "WATCHDOG_SHADOW:",
            "CHECK_REQUIRED" if blocked or checks < 8
            else "PASS"
        )
        print("REAL_CTRL_OUTPUT: OFF")
        print("REAL_BRAKE_COMMAND: NOT_SENT")
        print(
            "PRODUCTION_ARBITER_LINK: NOT_CONNECTED"
        )

        return 2 if blocked or checks < 8 else 0

    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("Use --self-test or --observe")

    if sys.argv[1] == "--self-test":
        self_test()
    elif sys.argv[1] == "--observe":
        sys.exit(observe())
    else:
        sys.exit("Unknown option")
