#!/usr/bin/env python3
import sys, os, time, math, json, fcntl
import signal, tempfile, subprocess
from pathlib import Path

TOOLS = Path.home() / "morai_ws/tools"
sys.path.insert(0, str(TOOLS))

def owner(lock, state, heartbeat):
    if state.exists():
        print("OWNER_REJECTED: BLOCKED")
        return 7

    with lock.open("a+") as f:
        try:
            fcntl.flock(
                f.fileno(),
                fcntl.LOCK_EX | fcntl.LOCK_NB
            )
        except BlockingIOError:
            print("OWNER_REJECTED: LOCK_BUSY")
            return 8

        if state.exists():
            return 7

        while True:
            temp = heartbeat.with_suffix(".tmp")
            temp.write_text(str(time.monotonic()))
            os.replace(temp, heartbeat)
            time.sleep(0.1)

def watcher(lock, state, heartbeat):
    faults = 0

    for _ in range(60):
        age = float("inf")

        try:
            value = float(heartbeat.read_text())
            age = time.monotonic() - value
        except (OSError, ValueError):
            pass

        if age > 0.5:
            faults += 1
        else:
            faults = 0

        if faults >= 3:
            payload = {
                "state": "BLOCKED",
                "reason": "TEST_OWNER_HEARTBEAT_LOST",
                "scope": "ISOLATED_TEST_ONLY"
            }

            try:
                with state.open("x") as f:
                    json.dump(payload, f)
                    f.flush()
                    os.fsync(f.fileno())
            except FileExistsError:
                pass

            print("WATCHER_LATCH: BLOCKED", flush=True)
            return 0

        time.sleep(0.1)

    print("WATCHER_TIMEOUT: NO_FAULT")
    return 1

def live_preflight():
    import rclpy
    from kcity_arbiter_ros_dryrun_v2 import ArbiterV2

    rclpy.init()
    node = ArbiterV2()

    try:
        speeds = []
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
            v = node.get("ego").velocity
            speeds.append(
                math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)*3.6
            )

        gate = node.get("gate")
        op = node.get("op")
        owners = node.count_publishers("/ctrl_cmd")

        passed = (
            len(speeds) >= 20
            and all(math.isfinite(v) for v in speeds)
            and max(speeds) <= 0.2
            and node.fresh("gear", 1.0)
            and node.fresh("candidate", 0.5)
            and gate is not None
            and gate.data is True
            and op is not None
            and op.mode == 1
            and not op.is_autoware_control_enabled
            and owners == 0
        )

        print(
            "LIVE_PREFLIGHT:",
            "PASS" if passed else "FAIL"
        )
        print("CTRL_PUBLISHERS:", owners)
        return passed

    finally:
        node.destroy_node()
        rclpy.try_shutdown()

def test():
    print("===== LIVE OWNER WATCHDOG TEST V2 =====")
    print("MODE: ISOLATED SHADOW", flush=True)

    if not live_preflight():
        print("ABORT: SAFETY PREFLIGHT FAILED")
        return 1

    with tempfile.TemporaryDirectory(
        prefix="kcity_shadow_owner_"
    ) as directory:

        base = Path(directory)
        lock = base / "owner.lock"
        state = base / "state.json"
        heartbeat = base / "heartbeat.txt"

        args = [str(lock), str(state), str(heartbeat)]
        owner_proc = None
        watch_proc = None

        try:
            owner_proc = subprocess.Popen(
                [sys.executable, __file__, "--owner", *args],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL
            )

            deadline = time.monotonic() + 3.0

            while (
                not heartbeat.exists()
                and time.monotonic() < deadline
                and owner_proc.poll() is None
            ):
                time.sleep(0.05)

            if not heartbeat.exists():
                print("TEST_OWNER_START: FAIL")
                return 1

            print("TEST_OWNER_HEARTBEAT: ACTIVE")

            watch_proc = subprocess.Popen(
                [sys.executable, __file__, "--watch", *args],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True
            )

            time.sleep(1.0)

            healthy = (
                owner_proc.poll() is None
                and watch_proc.poll() is None
                and not state.exists()
            )
            print("WATCHER_HEALTHY:", healthy)

            if not healthy:
                return 1

            print("INJECT_FAULT: TEST_OWNER_SIGKILL_ONLY")
            os.kill(owner_proc.pid, signal.SIGKILL)
            owner_proc.wait(timeout=3)

            watch_output, _ = watch_proc.communicate(
                timeout=5
            )
            print(watch_output.strip())

            blocked = False
            if state.exists():
                try:
                    data = json.loads(state.read_text())
                    blocked = (
                        data.get("state") == "BLOCKED"
                        and data.get("reason")
                        == "TEST_OWNER_HEARTBEAT_LOST"
                    )
                except (ValueError, OSError):
                    pass

            print("PERSISTENT_TEST_LATCH:", blocked)

            restart = subprocess.run(
                [sys.executable, __file__, "--owner", *args],
                capture_output=True,
                text=True,
                timeout=3
            )

            rejected = (
                restart.returncode == 7
                and "OWNER_REJECTED: BLOCKED"
                in restart.stdout
            )

            print("OWNER_RESTART_REJECTED:", rejected)

            passed = (
                healthy
                and blocked
                and rejected
                and watch_proc.returncode == 0
            )

            print("===== FINAL RESULT =====")
            print(
                "LIVE_SHADOW_INTEGRATION:",
                "PASS" if passed else "CHECK_REQUIRED"
            )
            print("MORAI_KILLED: NO")
            print("REAL_CTRL_CMD_PUBLISHED: NO")
            print("REAL_BRAKE_SENT: NO")
            print("PRODUCTION_LATCH_CHANGED: NO")

            return 0 if passed else 1

        except Exception as exc:
            print("TEST_ERROR:", type(exc).__name__)
            print("DETAIL:", str(exc)[:300])
            return 1

        finally:
            for proc in (owner_proc, watch_proc):
                if proc is not None and proc.poll() is None:
                    proc.kill()
                    proc.wait(timeout=3)

if __name__ == "__main__":
    if len(sys.argv) == 5 and sys.argv[1] == "--owner":
        sys.exit(owner(*map(Path, sys.argv[2:])))
    elif len(sys.argv) == 5 and sys.argv[1] == "--watch":
        sys.exit(watcher(*map(Path, sys.argv[2:])))
    elif len(sys.argv) == 2 and sys.argv[1] == "--test":
        sys.exit(test())
    else:
        sys.exit("Usage: --test")
