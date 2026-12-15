#!/usr/bin/env python3
"""Read-only live safety integration. No vehicle output."""
import subprocess
import time
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
from std_msgs.msg import Bool, String
from tier4_control_msgs.msg import IsPaused
from autoware_adapi_v1_msgs.msg import OperationModeState
from kcity_stop_priority_arbiter_v2 import (
    StopPriorityArbiter, Snapshot
)

PYTHON = "/home/a/morai_ws/gear_bridge_venv/bin/python"
PROBE = "/home/a/morai_ws/tools/kcity_morai_mode_probe_light.py"


def read_morai_mode():
    result = subprocess.run(
        [PYTHON, "-u", PROBE],
        capture_output=True,
        text=True,
        timeout=8
    )
    if result.returncode != 0:
        return None

    values = {}
    for line in result.stdout.splitlines():
        if ":" in line:
            key, value = line.split(":", 1)
            values[key.strip()] = value.strip()

    if values.get("CONTROL_MODE_QUERY") != "PASS":
        return None

    return int(values["MORAI_CONTROL_MODE"])


class LiveSafetyObserver(Node):
    def __init__(self, mode):
        super().__init__(
            "kcity_stop_priority_live_observer_v3"
        )
        self.status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.mode = mode
        self.arbiter = StopPriorityArbiter()
        self.data = {}
        self.timestamps = {}

        self.create_subscription(
            Bool,
            "/morai/kcity/independent_stop_request",
            lambda msg: self.store(
                "stop", bool(msg.data)
            ),
            10
        )
        self.create_subscription(
            String,
            "/morai/kcity/safety_supervisor/status",
            lambda msg: self.store(
                "supervisor", msg.data
            ),
            10
        )
        self.create_subscription(
            IsPaused,
            "/control/vehicle_cmd_gate/is_paused",
            lambda msg: self.store(
                "gate", getattr(msg, "data", None)
            ),
            self.status_qos
        )
        self.create_subscription(
            OperationModeState,
            "/system/operation_mode/state",
            lambda msg: self.store("operation", msg),
            self.status_qos
        )

        self.create_timer(1.0, self.tick)
        print("LIVE_OBSERVER: STARTED", flush=True)
        print("MORAI_MODE_OBSERVED:", mode, flush=True)
        print("VEHICLE_OUTPUT: DISABLED", flush=True)

    def store(self, key, value):
        self.data[key] = value
        self.timestamps[key] = time.monotonic()

    def tick(self):
        now = time.monotonic()

        # V3_STOP_FIRST_FIX_V1
        # 최신 정지 요청은 다른 상태의 만료보다 우선한다.
        # 실제 차량 제어 명령은 보내지 않는다.
        stop_at = self.timestamps.get("stop")
        stop_is_fresh = (
            stop_at is not None
            and 0 <= now - stop_at <= 2.0
        )
        if (
            stop_is_fresh
            and self.data.get("stop") is True
        ):
            self.arbiter.stop_latched = True
            self.arbiter.last_reason = "STOP_REQUEST_ACTIVE"
            print(
                "DECISION: STOP_SELECTED | "
                "REASON: STOP_REQUEST_ACTIVE | "
                "LATCHED: True | ACTUATION: NONE",
                flush=True
            )
            return

        required = (
            "stop", "supervisor", "gate", "operation"
        )
        fresh = all(
            key in self.timestamps
            and now - self.timestamps[key] <= 2.0
            for key in required
        )

        if not fresh or self.mode is None:
            self.arbiter.choose(None, now)
            missing = [
                key for key in required
                if key not in self.timestamps
                or now - self.timestamps[key] > 2.0
            ]
            never_received = [
                key for key in required
                if key not in self.timestamps
            ]
            stale = [
                key for key in required
                if key in self.timestamps
                and now - self.timestamps[key] > 2.0
            ]
            ages = {
                key: round(now - self.timestamps[key], 1)
                for key in stale
            }

            print(
                "DECISION: STOP_SELECTED | "
                "REASON: SAFETY_INPUT_UNVERIFIED | "
                f"NEVER_RECEIVED: {never_received} | "
                f"STALE_INPUTS: {ages} | "
                "ACTUATION: NONE",
                flush=True
            )
            return

        op = self.data["operation"]
        supervisor = self.data["supervisor"]

        # 안전 승인이나 제동 검증을 임의로 생성하지 않음
        supervisor_ready = (
            supervisor.strip() == "READY"
        )
        independent_brake_verified = False

        snapshot = Snapshot(
            morai_mode=self.mode,
            supervisor_ready=supervisor_ready,
            independent_brake_verified=(
                independent_brake_verified
            ),
            stop_requested=self.data["stop"],
            gate_paused=(
                self.data["gate"] is not False
            ),
            operation_autonomous=(
                op.mode == 2
                and op.is_autoware_control_enabled
                and not op.is_in_transition
            ),
            received_at=min(
                self.timestamps[key]
                for key in required
            )
        )

        decision = self.arbiter.choose(
            snapshot, now, drive_candidate=False
        )

        print(
            f"DECISION: {decision.value} | "
            f"REASON: {self.arbiter.last_reason} | "
            f"STOP_REQUEST: {self.data['stop']} | "
            f"SUPERVISOR: {supervisor} | "
            "ACTUATION: NONE",
            flush=True
        )


def main():
    try:
        mode = read_morai_mode()
    except Exception as exc:
        mode = None
        print(
            "MODE_PROBE_ERROR:",
            type(exc).__name__
        )

    rclpy.init()
    node = LiveSafetyObserver(mode)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
