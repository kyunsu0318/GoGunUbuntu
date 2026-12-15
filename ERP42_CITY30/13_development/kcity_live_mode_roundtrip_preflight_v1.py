#!/usr/bin/env python3
"""ROS preflight before MORAI mode round trip."""
import math
import subprocess
import time
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)
from std_msgs.msg import Bool, String
from tier4_control_msgs.msg import IsPaused
from autoware_adapi_v1_msgs.msg import OperationModeState
from morai_ros2_msgs.msg import EgoVehicleStatus
from autoware_internal_debug_msgs.msg import Float64Stamped


class Preflight(Node):
    def __init__(self):
        super().__init__("kcity_mode_roundtrip_preflight")
        self.values = {}
        self.stamps = {}

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        for typ, topic, key, profile in (
            (
                Bool,
                "/morai/kcity/independent_stop_request",
                "stop", 10,
            ),
            (
                String,
                "/morai/kcity/safety_supervisor/status",
                "supervisor", 10,
            ),
            (
                IsPaused,
                "/control/vehicle_cmd_gate/is_paused",
                "gate", qos,
            ),
            (
                OperationModeState,
                "/system/operation_mode/state",
                "op", qos,
            ),
            (
                EgoVehicleStatus,
                "/ego_vehicle_status",
                "ego", 10,
            ),
        ):
            self.create_subscription(
                typ, topic,
                lambda msg, k=key: self.store(k, msg),
                profile,
            )

        self.create_subscription(
            Float64Stamped,
            "/control/vehicle_cmd_gate/debug/processing_time_ms",
            lambda msg: self.store("gate_tick", msg),
            10,
        )

    def store(self, key, msg):
        self.values[key] = msg
        self.stamps[key] = time.monotonic()

    def check(self):
        now = time.monotonic()
        v = self.values
        conditions = {}

        conditions["ALL_INPUTS_RECEIVED"] = all(
            k in v
            for k in (
                "stop", "supervisor",
                "gate", "op", "ego"
            )
        )

        conditions["STOP_REQUEST_ACTIVE"] = (
            "stop" in v
            and v["stop"].data is True
            and now - self.stamps["stop"] < 2
        )

        conditions["SUPERVISOR_BLOCKED"] = (
            "supervisor" in v
            and "BLOCKED" in v["supervisor"].data
            and now - self.stamps["supervisor"] < 2
        )

        conditions["GATE_PAUSED"] = (
            "gate" in v
            and v["gate"].data is True
        )

        conditions["AUTOWARE_STOP"] = (
            "op" in v
            and v["op"].mode == 1
            and not v["op"].is_autoware_control_enabled
            and not v["op"].is_in_transition
        )

        stationary = False
        if (
            "ego" in v
            and now - self.stamps["ego"] < 0.5
        ):
            vel = v["ego"].velocity
            speed = math.sqrt(
                vel.x**2 + vel.y**2 + vel.z**2
            )
            stationary = (
                math.isfinite(speed)
                and speed < 0.02
            )
            print(
                "EGO_SPEED_MPS:",
                round(speed, 6)
            )

        conditions["EGO_STATIONARY"] = stationary

        conditions["NO_CTRL_PUBLISHER"] = (
            self.count_publishers("/ctrl_cmd") == 0
        )

        conditions["NO_SHADOW_PUBLISHER"] = (
            self.count_publishers(
                "/morai/kcity/arbiter/shadow_ctrl_cmd_v2"
            ) == 0
        )

        conditions["GATE_PUBLISHER_PRESENT"] = (
            self.count_publishers(
                "/control/vehicle_cmd_gate/is_paused"
            ) == 1
        )

        conditions["OP_PUBLISHER_PRESENT"] = (
            self.count_publishers(
                "/system/operation_mode/state"
            ) == 1
        )


        # Event-driven state: source must belong to the live process.
        # Do not require the state to be periodically republished.
        import os

        def process_start(marker):
            try:
                with open("/proc/stat") as f:
                    boot = next(
                        float(line.split()[1])
                        for line in f if line.startswith("btime ")
                    )
                hz = os.sysconf("SC_CLK_TCK")
                found = []
                for item in os.listdir("/proc"):
                    if not item.isdigit():
                        continue
                    try:
                        base = "/proc/" + item
                        with open(base + "/cmdline", "rb") as f:
                            exe = f.read().split(b"\\0")[0].decode()
                        if marker not in exe:
                            continue
                        with open(base + "/stat") as f:
                            stat = f.read()
                        fields = stat[stat.rfind(")") + 2:].split()
                        found.append(boot + int(fields[19]) / hz)
                    except (OSError, ValueError, IndexError):
                        continue
                return found[0] if len(found) == 1 else None
            except (OSError, ValueError, StopIteration):
                return None

        def state_from_live_process(key, marker):
            msg = v.get(key)
            stamp = getattr(msg, "stamp", None)
            started = process_start(marker)
            if stamp is None or started is None:
                return False
            ts = stamp.sec + stamp.nanosec * 1e-9
            return math.isfinite(ts) and started - 2 <= ts <= time.time() + 2

        conditions["GATE_STATE_CURRENT_PROCESS"] = state_from_live_process(
            "gate", "/autoware_vehicle_cmd_gate/vehicle_cmd_gate_exe"
        )
        conditions["OP_STATE_CURRENT_PROCESS"] = state_from_live_process(
            "op",
            "/autoware_operation_mode_transition_manager/"
            "autoware_operation_mode_transition_manager_exe",
        )

        tick = v.get("gate_tick")
        tick_stamp = getattr(tick, "stamp", None)
        tick_fresh = False
        if tick_stamp is not None:
            tick_age = time.time() - (
                tick_stamp.sec + tick_stamp.nanosec * 1e-9
            )
            tick_fresh = (
                0 <= tick_age < 2
                and now - self.stamps["gate_tick"] < 2
            )
        conditions["GATE_LOOP_LIVE"] = tick_fresh

        try:
            response = subprocess.run(
                [
                    "ros2", "param", "get",
                    "/autoware_operation_mode_transition_manager",
                    "use_sim_time",
                ],
                capture_output=True, text=True, timeout=3,
            )
            conditions["OP_NODE_RESPONSIVE"] = (
                response.returncode == 0
                and "value is:" in response.stdout.lower()
            )
        except (OSError, subprocess.TimeoutExpired):
            conditions["OP_NODE_RESPONSIVE"] = False

        for key, ok in conditions.items():
            print(
                f"{key}: "
                f"{'PASS' if ok else 'BLOCKED'}"
            )

        return all(conditions.values())


def main():
    print("LIVE_SIMULATOR_TARGET: 127.0.0.1:7789")
    print("MODE_CHANGE_ONLY: YES")
    print("실제 실행 중인 MORAI 제어 모드가 변경됩니다.")

    answer = input(
        "차량 정지·주변 안전·단독 시험 확인 후 "
        "MODE-TEST 입력: "
    ).strip()

    if answer != "MODE-TEST":
        print("CANCELLED: NO COMMAND SENT")
        return 0

    rclpy.init()
    node = Preflight()

    try:
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            rclpy.spin_once(
                node, timeout_sec=0.05
            )

        if not node.check():
            print(
                "ABORT: ROS_SAFETY_PREFLIGHT_BLOCKED"
            )
            return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    print("ROS_PREFLIGHT: PASS", flush=True)

    result = subprocess.run(
        [
            "/home/a/morai_ws/gear_bridge_venv/bin/python",
            "-u",
            "/home/a/morai_ws/tools/"
            "kcity_live_mode_roundtrip_rpc_v1.py",
        ],
        timeout=20,
    )
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
