# KCITY_GATE_ISPAUSED_TYPE_FIX_V1
#!/usr/bin/env python3
"""Independent stop-request guard. No vehicle actuation."""

import os
import json
import time
import argparse
import fcntl
import math
from pathlib import Path
from datetime import datetime, timezone

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)
from std_msgs.msg import Bool, String, UInt64
from tier4_control_msgs.msg import IsPaused
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus

STATE = Path.home() / "morai_ws/state"
SESSION = STATE / "kcity_live_drive_session.json"
LATCH = STATE / "kcity_independent_stop_latch_v1.json"

REQUEST_TOPIC = "/morai/kcity/independent_stop_request"
REASON_TOPIC = "/morai/kcity/independent_stop_reason"

# KCITY_GUARD_HANG_FAIL_CLOSED_V1
def classify_guard_fault(
    seen_before, heartbeat_alive,
    lost_seconds, process_absent
):
    if not seen_before:
        return "NOT_OBSERVED"

    if heartbeat_alive:
        return "HEALTHY"

    if lost_seconds < 0.4:
        return "HEARTBEAT_GRACE"

    if process_absent:
        return "PROCESS_EXITED"

    return "PROCESS_UNRESPONSIVE"



def latch_stop(reason):
    STATE.mkdir(parents=True, exist_ok=True)

    payload = {
        "blocked": True,
        "reason": reason,
        "time_utc": datetime.now(timezone.utc).isoformat()
    }

    try:
        fd = os.open(
            str(LATCH),
            os.O_WRONLY | os.O_CREAT | os.O_EXCL,
            0o600
        )
    except FileExistsError:
        return

    with os.fdopen(fd, "w") as f:
        json.dump(payload, f, indent=2)
        f.flush()
        os.fsync(f.fileno())


class IndependentStopGuard(Node):
    def __init__(self):
        super().__init__("kcity_independent_stop_guard_v1")

        self.guard_at = None
        self.guard_seq = None
        self.watchdog_at = None
        self.watchdog_state = None
        self.ticks = 0
        self.last_report = 0.0

        # KCITY_BRAKE_ONLY_OUTPUT_V1
        # 기본 실행에서는 절대로 실제 출력을 생성하지 않는다.
        self.brake_pub = None
        self.brake_lock_fd = None
        self.ego_msg = None
        self.ego_at = None
        self.gear_report = None
        self.gear_at = None

        # KCITY_STATIONARY_FAILOVER_V1
        # 기본 실행에서 실제 비상 제동 출력은 비활성화
        self.failover_test_enabled = (
            os.environ.get("KCITY_FAILOVER_STATIONARY_TEST")
            == "ARMED_SIM_ONLY"
        )
        # KCITY_MOVING_FAILOVER_SIM_ARM_V1
        # 기본 OFF. 실제 차량 및 일반 실행에서는 사용 금지.
        self.moving_failover_armed = (
            os.environ.get("KCITY_MOVING_FAILOVER_SIM_ONLY")
            == "ARMED_SIM_ONLY"
        )
        self.failover_seen_guard = False
        self.failover_missing_since = None
        self.failover_engaged = False
        self.failover_state = "MONITORING"
        self.failover_diag = None
        self.relay_owner_status = None
        self.relay_owner_at = None
        self.last_claimed_owner_at = None
        self.failover_diag_at = None
        self.failover_gate = None
        self.failover_operation = None
        self.failover_op_sub = None

        self.create_subscription(
            IsPaused,
            "/control/vehicle_cmd_gate/is_paused",
            self.on_failover_gate,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
        )

        self.create_subscription(
            String,
            "/morai/guard_relay/watchdog_diagnostic",
            self.on_failover_diag,
            10
        )

        self.create_subscription(
            EgoVehicleStatus,
            "/ego_vehicle_status",
            self.on_ego,
            QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT
            )
        )

        # KCITY_MOVING_GEAR_INPUT_V1
        from autoware_vehicle_msgs.msg import GearReport
        self.create_subscription(
            GearReport,
            "/vehicle/status/gear_status",
            self.on_gear_report,
            10
        )

        # KCITY_RELAY_OWNER_TELEMETRY_V1
        # 자체 보고값 수신 전용. 주행 허가에는 사용하지 않음.
        self.create_subscription(
            String,
            "/morai/kcity/session/status",
            self.on_relay_owner_status,
            10
        )

        self.create_subscription(
            UInt64,
            "/morai/guard_relay/heartbeat",
            self.on_guard_heartbeat,
            10
        )

        self.create_subscription(
            String,
            "/morai/watchdog/status",
            self.on_watchdog,
            10
        )

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.stop_pub = self.create_publisher(
            Bool, REQUEST_TOPIC, qos
        )

        self.reason_pub = self.create_publisher(
            String, REASON_TOPIC, qos
        )

        self.create_timer(0.1, self.tick)

    def on_relay_owner_status(self, msg):
        self.relay_owner_status = msg.data
        self.relay_owner_at = time.monotonic()

        # KCITY_PREFAULT_OWNER_EVIDENCE_V1
        # Guard Relay의 자체 보고 기록.
        # 이것만으로 출력권을 승인하지 않는다.
        parts = {}
        for item in msg.data.split("|"):
            if "=" in item:
                key, value = item.strip().split("=", 1)
                parts[key.strip()] = value.strip()

        owner_claimed = (
            parts.get("output") == "ON"
            and parts.get("control_owned") == "True"
            and parts.get("lease_held") == "True"
            and parts.get("ctrl_publishers") == "1"
        )

        # 정상 하트비트가 확인된 동안의 기록만 저장.
        if (
            owner_claimed
            and self.guard_at is not None
            and time.monotonic() - self.guard_at < 0.6
        ):
            self.last_claimed_owner_at = time.monotonic()

    def on_guard_heartbeat(self, msg):
        self.guard_seq = msg.data
        self.guard_at = time.monotonic()

    def on_watchdog(self, msg):
        self.watchdog_state = msg.data
        self.watchdog_at = time.monotonic()

    def on_ego(self, msg):
        self.ego_msg = msg
        self.ego_at = time.monotonic()

    def on_gear_report(self, msg):
        self.gear_report = msg
        self.gear_at = time.monotonic()

    def ego_is_stationary(self):
        if self.ego_msg is None or self.ego_at is None:
            return False

        if time.monotonic() - self.ego_at > 0.5:
            return False

        v = self.ego_msg.velocity
        speed = math.sqrt(
            v.x*v.x + v.y*v.y + v.z*v.z
        ) * 3.6

        return math.isfinite(speed) and speed < 0.1

    def begin_brake_only_test(self, *, preflight_confirmed=False):
        # 호출자가 별도 Gate/Operation 사전 점검을
        # 완료한 정지 상태 시험에서만 사용할 수 있다.
        if not preflight_confirmed:
            return False

        if self.brake_pub is not None:
            return False

        if SESSION.exists() or LATCH.exists():
            return False

        if not self.ego_is_stationary():
            return False

        if (
            self.guard_at is None
            or time.monotonic() - self.guard_at > 0.6
            or self.watchdog_state != "ALIVE"
            or self.watchdog_at is None
            or time.monotonic() - self.watchdog_at > 0.6
        ):
            return False

        if self.count_publishers("/ctrl_cmd") != 0:
            return False

        lock_path = STATE / "kcity_output_owner.lock"
        STATE.mkdir(parents=True, exist_ok=True)

        fd = None

        try:
            fd = os.open(
                str(lock_path),
                os.O_RDWR | os.O_CREAT,
                0o600
            )

            fcntl.flock(
                fd, fcntl.LOCK_EX | fcntl.LOCK_NB
            )

            if self.count_publishers("/ctrl_cmd") != 0:
                os.close(fd)
                return False

            self.brake_lock_fd = fd
            self.brake_pub = self.create_publisher(
                CtrlCmd, "/ctrl_cmd", 10
            )

            return True

        except (OSError, RuntimeError):
            if fd is not None:
                os.close(fd)
            self.brake_lock_fd = None
            return False

    def send_brake_only(self):
        # KCITY_BRAKE_AFTER_LATCH_FIX_V1
        # 이미 확보한 제동 출력권은 장애 래치가
        # 생성되어도 제동 명령을 계속 허용한다.
        # 가속/조향을 절대로 생성하지 않는 출력 함수
        if (
            self.brake_pub is None
            or self.brake_lock_fd is None
            or self.count_publishers("/ctrl_cmd") != 1
        ):
            return False

        cmd = CtrlCmd()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.longl_cmd_type = 1
        cmd.velocity = 0.0
        cmd.acceleration = 0.0
        cmd.accel = 0.0
        cmd.brake = 1.0
        cmd.front_steer = 0.0
        cmd.rear_steer = 0.0

        self.brake_pub.publish(cmd)
        return True

    def finish_brake_only_test(self):
        if self.brake_pub is not None:
            self.destroy_publisher(self.brake_pub)
            self.brake_pub = None

        if self.brake_lock_fd is not None:
            fcntl.flock(
                self.brake_lock_fd, fcntl.LOCK_UN
            )
            os.close(self.brake_lock_fd)
            self.brake_lock_fd = None


    def on_failover_gate(self, msg):
        self.failover_gate = bool(msg.data)

    def on_failover_diag(self, msg):
        self.failover_diag = msg.data
        self.failover_diag_at = time.monotonic()

    def on_failover_operation(self, msg):
        self.failover_operation = msg

    def discover_failover_operation(self):
        if self.failover_op_sub is not None:
            return

        types = dict(
            self.get_topic_names_and_types()
        ).get("/system/operation_mode/state", [])

        if len(types) != 1:
            return

        try:
            from rosidl_runtime_py.utilities import get_message

            cls = get_message(types[0])
            self.failover_op_sub = self.create_subscription(
                cls,
                "/system/operation_mode/state",
                self.on_failover_operation,
                QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL
                )
            )
        except (ImportError, RuntimeError, ValueError):
            return

    def moving_failover_speed_eligible(self):
        """SIM 전용 저속 후보 확인. 이 함수는 출력권을 승인하지 않는다."""
        if self.ego_msg is None or self.ego_at is None:
            return False

        if time.monotonic() - self.ego_at > 0.5:
            return False

        v = self.ego_msg.velocity
        speed = math.sqrt(
            v.x*v.x + v.y*v.y + v.z*v.z
        ) * 3.6

        return (
            math.isfinite(speed)
            and 0.1 <= speed <= 3.0
        )

    def moving_failover_preflight(self, now):
        # 장애 직전 Guard Relay 출력권 기록 확인.
        # 이 기록은 독립 검증이 아닌 추가 차단 조건이다.
        if (
            self.last_claimed_owner_at is None
            or self.failover_missing_since is None
            or self.last_claimed_owner_at >
               self.failover_missing_since
            or self.failover_missing_since -
               self.last_claimed_owner_at > 2.0
        ):
            return False

        """SIM 전용 주행 장애 후보 검사. 출력 승인은 하지 않는다."""
        # KCITY_EMERGENCY_SESSION_SEPARATION_V1
        # 세션이나 정지 래치 존재 여부만으로
        # 독립 긴급제동 후보를 거부하지 않는다.
        # 프로세스 종료, 출력권, 속도, 기어 조건은 유지.

        # 정지 시험과 주행 시험은 동시에 활성화하지 않음
        if self.failover_test_enabled:
            return False

        if not self.moving_failover_speed_eligible():
            return False

        # KCITY_MOVING_GEAR_CHECK_V1
        # 최신 D 기어 정보가 없으면 주행 중 인계 후보 거부.
        from autoware_vehicle_msgs.msg import GearReport

        if (
            self.gear_report is None
            or self.gear_at is None
            or now - self.gear_at > 0.5
            or self.gear_report.report != GearReport.DRIVE
        ):
            return False

        if self.brake_pub is not None:
            return False

        if self.failover_engaged:
            return False

        if not self.failover_seen_guard:
            return False

        if self.failover_missing_since is None:
            return False

        if now - self.failover_missing_since < 0.4:
            return False

        if not self.guard_relay_process_absent():
            return False

        if self.count_publishers("/ctrl_cmd") != 0:
            return False

        return True

    def stationary_failover_preflight(self, now):
        # 실제 주행 중 자동 제동 승인에는 사용 금지.
        # 정지 상태 MORAI 제한 시험에만 사용.
        if not self.failover_test_enabled:
            return False

        if SESSION.exists() or LATCH.exists():
            return False

        if not self.ego_is_stationary():
            return False

        if self.failover_gate is not True:
            return False

        op = self.failover_operation

        if (
            op is None
            or getattr(op, "mode", None) != 1
            or getattr(
                op, "is_autoware_control_enabled", True
            )
        ):
            return False

        if (
            self.failover_diag_at is None
            or now - self.failover_diag_at > 1.8
            or "OUTPUT_OFF" not in self.failover_diag
            or "STOP_BLOCK" not in self.failover_diag
        ):
            return False

        if self.count_publishers("/ctrl_cmd") != 0:
            return False

        # 기존 제어 프로세스가 실제로 종료됐는지 확인
        if not self.guard_relay_process_absent():
            return False

        # 상태 토픽의 발행자가 살아 있는지도 확인
        if (
            self.count_publishers(
                "/control/vehicle_cmd_gate/is_paused"
            ) != 1
            or self.count_publishers(
                "/system/operation_mode/state"
            ) != 1
        ):
            return False

        return True


    # KCITY_FAILOVER_PROCESS_GUARD_V2
    def guard_relay_process_absent(self):
        # 하트비트만 끊겼는지 실제 프로세스가 종료됐는지 구분
        target = str(
            Path.home()
            / "morai_ws/tools/morai_guard_relay.py"
        )

        try:
            entries = list(Path("/proc").iterdir())
        except OSError:
            return False

        for proc in entries:
            if not proc.name.isdigit():
                continue

            try:
                args = [
                    x for x in
                    (proc / "cmdline").read_bytes()
                    .decode(errors="replace").split("\0")
                    if x
                ]
            except OSError:
                continue

            if (
                args
                and target in args
                and "python" in Path(args[0]).name
            ):
                return False

        return True

    def acquire_failover_brake(self):
        # Guard·Watchdog 정상 조건은 여기서 요구하지 않음.
        # 실제 장애 시에는 둘 다 끊길 수 있기 때문.
        if self.brake_pub is not None:
            return False

        if not self.guard_relay_process_absent():
            return False

        if self.count_publishers("/ctrl_cmd") != 0:
            return False

        fd = None
        pub = None

        try:
            path = STATE / "kcity_output_owner.lock"
            STATE.mkdir(parents=True, exist_ok=True)

            fd = os.open(
                str(path),
                os.O_RDWR | os.O_CREAT,
                0o600
            )

            fcntl.flock(
                fd,
                fcntl.LOCK_EX | fcntl.LOCK_NB
            )

            if (
                self.count_publishers("/ctrl_cmd") != 0
                or not self.guard_relay_process_absent()
            ):
                os.close(fd)
                return False

            pub = self.create_publisher(
                CtrlCmd,
                "/ctrl_cmd",
                10
            )

            self.brake_lock_fd = fd
            self.brake_pub = pub
            self.failover_engaged = True

            return True

        except (OSError, RuntimeError):
            if pub is not None:
                self.destroy_publisher(pub)

            if fd is not None:
                os.close(fd)

            return False

    def failover_tick(self, now, guard_alive):
        if self.failover_test_enabled:
            self.discover_failover_operation()

        if guard_alive:
            self.failover_seen_guard = True

            if not self.failover_engaged:
                self.failover_missing_since = None
                self.failover_state = "MONITORING"

        elif (
            self.failover_seen_guard
            and self.failover_missing_since is None
        ):
            self.failover_missing_since = now

        # 제동권을 획득한 후에는 Guard가 복구되더라도
        # 자동으로 제동권을 반환하지 않는다.
        # KCITY_MOVING_BRAKE_FEEDBACK_V1
        if self.failover_engaged:
            sent = self.send_brake_only()

            if not sent:
                self.failover_state = "BRAKE_OUTPUT_UNCONFIRMED"

            elif self.moving_failover_armed:
                feedback_fresh = (
                    self.ego_msg is not None
                    and self.ego_at is not None
                    and now - self.ego_at < 0.5
                )

                if (
                    feedback_fresh
                    and math.isfinite(float(self.ego_msg.brake))
                    and float(self.ego_msg.brake) >= 0.8
                ):
                    self.failover_state = (
                        "BRAKE_FEEDBACK_CONFIRMED"
                    )
                else:
                    self.failover_state = (
                        "BRAKE_SENT_FEEDBACK_PENDING"
                    )
            else:
                self.failover_state = "BRAKE_ACTIVE"

            return

        if self.failover_missing_since is None:
            return

        if now - self.failover_missing_since < 0.4:
            self.failover_state = "GUARD_LOSS_PENDING"
            return

        # KCITY_FAILOVER_MODE_GATE_V1
        # 두 시험 모드 모두 기본 OFF.
        if not (
            self.failover_test_enabled
            or self.moving_failover_armed
        ):
            self.failover_state = "FAULT_DETECTED_OUTPUT_OFF"
            return

        # KCITY_MOVING_FAILOVER_SIM_HANDOFF_V1
        # 정지 전용 절차와 분리된 시뮬레이터 시험 경로.
        # 기본 실행에서는 이 분기에 진입하지 않는다.
        if self.moving_failover_armed:
            if not self.moving_failover_preflight(now):
                self.failover_state = "MOVING_TAKEOVER_BLOCKED"
                return

            # KCITY_MOVING_FIRST_BRAKE_V1
            # 출력권 확보 직후 첫 브레이크 명령 발행.
            if self.acquire_failover_brake():
                if self.send_brake_only():
                    self.failover_state = "MOVING_BRAKE_ACTIVE"
                else:
                    self.failover_state = (
                        "MOVING_BRAKE_OUTPUT_UNCONFIRMED"
                    )
            else:
                self.failover_state = "MOVING_TAKEOVER_LOCK_DENIED"
            return

        if not self.stationary_failover_preflight(now):
            self.failover_state = "TAKEOVER_PREFLIGHT_BLOCKED"
            return

        if self.acquire_failover_brake():
            self.failover_state = "TAKEOVER_LOCK_ACQUIRED"
        else:
            self.failover_state = "TAKEOVER_LOCK_DENIED"

    def tick(self):
        now = time.monotonic()
        self.ticks += 1

        guard_alive = (
            self.guard_at is not None
            and now - self.guard_at < 0.6
            and self.count_publishers(
                "/morai/guard_relay/heartbeat"
            ) == 1
        )

        watchdog_alive = (
            self.watchdog_state == "ALIVE"
            and self.watchdog_at is not None
            and now - self.watchdog_at < 0.6
            and self.count_publishers(
                "/morai/watchdog/status"
            ) == 1
        )

        ctrl_pubs = self.count_publishers("/ctrl_cmd")

        reasons = []

        # 현재 버전에는 실제 주행 승인 경로가 없다.
        # 따라서 어떤 상태에서도 정지 요청을 해제하지 않는다.
        reasons.append("LIVE_OUTPUT_NOT_AUTHORIZED")

        # 예기치 않은 실제 출력자가 나타나면 영구 차단 기록
        # 자신의 브레이크 전용 시험 발행자만 예외로 처리.
        # 다른 발행자가 추가되면 기존처럼 영구 차단.
        expected_pubs = (
            1 if self.brake_pub is not None else 0
        )

        discovery_grace = (
            self.failover_engaged
            and ctrl_pubs == 0
            and self.brake_pub is not None
            and self.failover_missing_since is not None
            and now - self.failover_missing_since < 2.0
        )

        if ctrl_pubs != expected_pubs and not discovery_grace:
            reasons.append("UNEXPECTED_CTRL_PUBLISHER")
            latch_stop("UNEXPECTED_CTRL_PUBLISHER")

        # 향후 사용될 실제 주행 세션 기록이 존재하면,
        # 승인 경로 미연결 상태이므로 차단한다.
        if SESSION.exists():
            reasons.append("UNVERIFIED_ACTIVE_SESSION")
            latch_stop("UNVERIFIED_ACTIVE_SESSION")

            if not guard_alive:
                reasons.append("GUARD_HEARTBEAT_LOST")

            if not watchdog_alive:
                reasons.append("WATCHDOG_LOST")

        if LATCH.exists():
            reasons.append("PERSISTENT_STOP_LATCH")

        self.failover_tick(now, guard_alive)

        # KCITY_GUARD_HANG_FAIL_CLOSED_V1
        # 프로세스가 살아 있는 장애는 종료 장애와
        # 구분하고 출력권 인계를 허용하지 않는다.
        lost_seconds = (
            now - self.failover_missing_since
            if self.failover_missing_since is not None
            else 0.0
        )

        confirmed_loss = (
            self.failover_seen_guard
            and not guard_alive
            and lost_seconds >= 0.4
        )

        process_absent = (
            self.guard_relay_process_absent()
            if confirmed_loss
            else False
        )

        self.guard_fault_kind = classify_guard_fault(
            self.failover_seen_guard,
            guard_alive,
            lost_seconds,
            process_absent
        )

        if self.guard_fault_kind == "PROCESS_UNRESPONSIVE":
            reasons.append(
                "GUARD_UNRESPONSIVE_NO_TAKEOVER"
            )
            if not self.failover_engaged:
                self.failover_state = (
                    "HANG_FAIL_CLOSED_NO_TAKEOVER"
                )

        elif self.guard_fault_kind == "PROCESS_EXITED":
            reasons.append("GUARD_PROCESS_EXITED")

        # KCITY_MOVING_FAILOVER_DETECTION_V2
        # 장애 분류 이후 상태를 기록해 덮어쓰기 방지.
        # 출력권 인계 또는 제동은 활성화하지 않는다.
        if (
            confirmed_loss
            and self.moving_failover_speed_eligible()
            and not self.failover_engaged
        ):
            reasons.append("MOVING_FAILOVER_NOT_ARMED")
            self.failover_state = (
                "MOVING_FAULT_DETECTED_OUTPUT_OFF"
            )

        request = Bool()
        request.data = True
        self.stop_pub.publish(request)

        reason = String()
        reason.data = ",".join(reasons)
        self.reason_pub.publish(reason)

        if now - self.last_report >= 1.0:
            self.last_report = now

            print(
                "STOP_REQUESTED: True",
                "| GUARD_ALIVE:", guard_alive,
                "| WATCHDOG_ALIVE:", watchdog_alive,
                "| CTRL_PUBS:", ctrl_pubs,
                "| LATCHED:", LATCH.exists(),
                "| FAILOVER:", self.failover_state,
                "| GATE_PAUSED:", self.failover_gate,
                "| GUARD_FAULT:", self.guard_fault_kind,
                "| OWNER_TELEMETRY_FRESH:",
                (
                    self.relay_owner_at is not None
                    and now - self.relay_owner_at < 1.5
                ),
                flush=True
            )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--seconds", type=float, default=0
    )
    args = parser.parse_args()

    print("===== INDEPENDENT STOP GUARD V1 =====")
    print("MODE: STOP REQUEST ONLY")
    print("REAL_CTRL_PUBLISHER: NEVER", flush=True)

    rclpy.init()
    node = IndependentStopGuard()

    try:
        start = time.monotonic()

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

            if (
                args.seconds > 0
                and time.monotonic() - start >= args.seconds
            ):
                break

        print("===== FINAL RESULT =====")
        print("MONITOR_TICKS:", node.ticks)
        print("STOP_REQUEST_ONLY: YES")
        print("STOP_TOPIC_SUBSCRIBERS:",
              node.count_subscribers(REQUEST_TOPIC))
        print("CTRL_PUBLISHERS:",
              node.count_publishers("/ctrl_cmd"))
        print("PERSISTENT_LATCH:", LATCH.exists())
        print("REAL_BRAKE_ACTUATION: NOT_IMPLEMENTED")
        print("VEHICLE_COMMAND_SENT: NO")

    finally:
        try:
            node.finish_brake_only_test()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
