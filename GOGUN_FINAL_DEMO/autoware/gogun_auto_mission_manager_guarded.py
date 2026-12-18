#!/usr/bin/env python3
import json, math, queue, threading, time
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from autoware_adapi_v1_msgs.msg import RouteState, MotionState, OperationModeState
from autoware_adapi_v1_msgs.srv import (
    SetRoutePoints, ClearRoute,
    ChangeOperationMode, AcceptStart
)

from tier4_control_msgs.srv import SetPause

APP = Path.home() / "gogun_live_test/GoGunUbuntu/06_GoGun_Live"
TARGETS_FILE = APP / "dynamic_targets.json"

# 확정 복귀지: 8677
HOME = dict(
    id=8677,
    x=47.39410995222366,
    y=-168.1060576217496,
    z=28.458297530386588,
    yaw=-1.6358499964587183,
    frame_id="map"
)

TARGET_SOC = 80.0
CHARGE_RATE = 1.0       # 가상 충전량: 초당 1%
ARRIVAL_RADIUS = 3.0
CHARGE_PAD_RADIUS = 0.15
STOP_SPEED = 0.15
STOP_SECONDS = 2.0


def response_ok(resp):
    s = getattr(resp, "status", None)
    if s:
        return bool(s.success) or int(s.code) == 60001
    return bool(getattr(resp, "success", False))


class Manager(Node):

    def __init__(self):
        super().__init__("gogun_auto_mission_manager")

        self.q = queue.Queue()

        self.phase = "IDLE"
        self.req = None
        self.goal = None
        self.purpose = None

        self.route_state = None
        self.motion_state = None
        self.operation_state = None
        self.guard_status_raw = ""
        self.guard_status_at = 0.0
        self.guard_wait_log_at = 0.0
        self.odom = None
        self.odom_at = 0.0
        self.still_since = None

        self.soc = 0.0
        self.charge_at = 0.0
        self.charge_state = "IDLE"
        self.charge_state_at = 0.0
        self.charge_safety_status = ""
        self.charge_started_confirmed = False
        self.charge_start_attempts = 0
        self.charge_stop_attempts = 0

        self.future = None
        self.action = None

        self.mode_ok = False
        self.enable_ok = False
        self.enable_attempts = 0
        self.pause_ok = False
        self.accept_ok = False
        self.retry_at = 0.0
        self.error = ""

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.create_subscription(
            RouteState,
            "/api/routing/state",
            self.on_route,
            qos
        )

        self.create_subscription(
            MotionState,
            "/api/motion/state",
            self.on_motion,
            qos
        )

        self.create_subscription(
            OperationModeState,
            "/api/operation_mode/state",
            self.on_operation,
            qos
        )

        # Require a fresh, affirmative Guard session before any start sequence.
        self.create_subscription(
            String,
            "/morai/kcity/session/status",
            self.on_guard_status,
            qos
        )

        self.create_subscription(
            Odometry,
            "/localization/kinematic_state",
            self.on_odom,
            10
        )

        self.set_cli = self.create_client(
            SetRoutePoints,
            "/api/routing/set_route_points"
        )

        self.change_cli = self.create_client(
            SetRoutePoints,
            "/api/routing/change_route_points"
        )

        self.clear_cli = self.create_client(
            ClearRoute,
            "/api/routing/clear_route"
        )

        self.mode_cli = self.create_client(
            ChangeOperationMode,
            "/api/operation_mode/change_to_autonomous"
        )

        self.enable_cli = self.create_client(
            ChangeOperationMode,
            "/api/operation_mode/enable_autoware_control"
        )

        self.start_cli = self.create_client(
            AcceptStart,
            "/api/motion/accept_start"
        )
        self.pause_cli = self.create_client(SetPause, "/control/vehicle_cmd_gate/set_pause")
        self.charge_start_cli = self.create_client(
            Trigger, "/erp42/virtual_charging/start"
        )

        self.stop_cli = self.create_client(
            ChangeOperationMode,
            "/api/operation_mode/change_to_stop"
        )

        self.state_pub = self.create_publisher(
            String,
            "/gogun/mission/state",
            10
        )

        # CHARGER_SINGLE_OWNER_V1
        # Virtual charging node is the sole SOC/state publisher.
        self.create_subscription(
            String,
            "/erp42/virtual_charging/state",
            self.on_charging,
            qos
        )

        self.create_timer(0.2, self.tick)

        self.get_logger().info(
            "GOGUN AUTO MISSION READY | HOME=8677"
        )

    def on_route(self, msg):
        self.route_state = int(msg.state)

    def on_motion(self, msg):
        self.motion_state = int(msg.state)

    def on_operation(self, msg):
        self.operation_state = msg

    def on_guard_status(self, msg):
        self.guard_status_raw = str(msg.data)
        self.guard_status_at = time.monotonic()

    def guard_drive_authorized(self):
        """Read-only interlock: never infer permission from a service response."""
        now = time.monotonic()
        if not self.guard_status_raw or now - self.guard_status_at > 0.8:
            return False, "GUARD_STATUS_STALE"

        fields = {}
        for part in self.guard_status_raw.split("|"):
            if "=" in part:
                key, value = part.strip().split("=", 1)
                fields[key.strip()] = value.strip()

        required = {
            "phase": "SIM_ACTIVE",
            "output": "ON",
            "stop_latched": "False",
            "control_owned": "True",
            "lease_held": "True",
            "ctrl_publishers": "1",
        }
        missing = [
            f"{key}={fields.get(key, 'MISSING')} (need {value})"
            for key, value in required.items()
            if fields.get(key) != value
        ]
        if missing:
            return False, "GUARD_NOT_AUTHORIZED: " + ", ".join(missing)
        return True, "GUARD_AUTHORIZED"

    def on_charging(self, msg):
        try:
            payload = json.loads(msg.data)

            if not isinstance(payload, dict):
                return

            if payload.get("simulated") is not True:
                return

            state = str(payload.get("state", "UNKNOWN"))
            soc = float(payload.get("soc_percent", self.soc))

            if not math.isfinite(soc) or not 0 <= soc <= 100:
                return

        except (ValueError, TypeError, AttributeError):
            self.get_logger().warning(
                "INVALID VIRTUAL CHARGING STATE"
            )
            return

        self.charge_state = state
        self.charge_safety_status = str(
            payload.get("safety_status", "")
        )
        self.charge_state_at = time.monotonic()
        self.soc = soc

        if not self.charge_started_confirmed:
            return

        if self.phase not in (
            "STARTING_CHARGING", "CHARGING"
        ):
            return

        if state == "ABORTED":
            self.fail(
                "CHARGING ABORTED: "
                + self.charge_safety_status
            )

        elif state == "COMPLETED":
            if self.soc < TARGET_SOC:
                self.fail(
                    "CHARGING COMPLETED BELOW TARGET SOC"
                )
            else:
                self.begin_return()

    def on_odom(self, msg):
        self.odom = msg
        self.odom_at = time.monotonic()

    # 웹앱에서 충전 요청 접수

    def enqueue(self, data):
        try:
            soc = float(data.get("initial_soc", 30))
            target_soc = float(data.get("target_soc", TARGET_SOC))

            if not math.isfinite(soc) or not 0 <= soc <= TARGET_SOC:
                raise ValueError("Invalid initial SOC")

            if not math.isfinite(target_soc) or abs(target_soc - TARGET_SOC) > 1e-6:
                raise ValueError("Target SOC must be 80")

            request = {
                "initial_soc": soc,
                "target_soc": TARGET_SOC,
                "request_id": str(
                    data.get("request_id", time.time_ns())
                )
            }

            raw_goal = data.get("goal")

            if raw_goal is not None:
                if not isinstance(raw_goal, dict):
                    raise ValueError("goal must be an object")

                frame_id = str(raw_goal.get("frame_id", "map"))

                if frame_id != "map":
                    raise ValueError("Goal frame must be map")

                goal = {
                    "x": float(raw_goal["x"]),
                    "y": float(raw_goal["y"]),
                    "z": float(raw_goal.get("z", 0.0)),
                    "yaw": float(raw_goal["yaw"]),
                    "frame_id": frame_id,
                }

                if not all(
                    math.isfinite(goal[k])
                    for k in ("x", "y", "z", "yaw")
                ):
                    raise ValueError("Non-finite goal coordinates")

                request["goal"] = goal
                request["target_id"] = (
                    int(raw_goal["id"])
                    if raw_goal.get("id") is not None
                    else None
                )

            else:
                tid = int(data["target_id"])

                if tid < 0:
                    raise ValueError("Invalid target ID")

                request["target_id"] = tid

        except Exception as exc:
            return False, f"INVALID REQUEST: {exc}"

        if self.phase not in ("IDLE", "RETURN_COMPLETE"):
            return False, f"BUSY: {self.phase}"

        self.q.put(request)

        return True, "REQUEST ACCEPTED"

    # dynamic_targets.json에서 고객 목적지 불러오기
    def target(self, tid):
        data = json.loads(TARGETS_FILE.read_text())
        p = data["points"][tid]

        return dict(
            id=tid,
            x=float(p["x"]),
            y=float(p["y"]),
            z=float(p.get("z", 0)),
            yaw=float(p.get("yaw", 0)),
            frame_id="map"
        )

    def set_phase(self, phase):
        self.phase = phase
        self.publish()

    def publish(self):
        state = dict(
            phase=self.phase,
            request_id=self.req.get("request_id") if self.req else None,
            customer_target_id=self.req.get("target_id") if self.req else None,
            home_target_id=8677,
            soc=round(self.soc, 2),
            target_soc=TARGET_SOC,
            soc_is_simulated=True,
            charging_state=self.charge_state,
            charging_safety_status=self.charge_safety_status,
            error=self.error
        )

        msg = String()
        msg.data = json.dumps(state)
        self.state_pub.publish(msg)


    def call(self, client, request, action):
        if client.service_is_ready():
            self.future = client.call_async(request)
            self.action = action

    # 목적지 경로 설정
    def send_route(self):
        if self.future or self.goal is None:
            return

        state = self.route_state

        if state in (None, 0, 4):
            return

        if state == 3:
            self.call(
                self.clear_cli,
                ClearRoute.Request(),
                "clear"
            )

        elif state == 2:
            self.route_points(self.change_cli, "change")

        elif state == 1:
            self.route_points(self.set_cli, "set")

    def route_points(self, client, action):
        req = SetRoutePoints.Request()

        req.header.frame_id = "map"
        req.header.stamp = self.get_clock().now().to_msg()

        req.option.allow_goal_modification = False

        req.goal.position.x = self.goal["x"]
        req.goal.position.y = self.goal["y"]
        req.goal.position.z = self.goal["z"]

        req.goal.orientation.z = math.sin(
            self.goal["yaw"] / 2
        )
        req.goal.orientation.w = math.cos(
            self.goal["yaw"] / 2
        )

        self.call(client, req, action)

    def begin_route(self, goal, purpose):
        self.goal = goal
        self.purpose = purpose

        self.mode_ok = False
        self.enable_ok = False
        self.enable_attempts = 0
        self.pause_ok = False
        self.accept_ok = False
        self.still_since = None

        if purpose == "CUSTOMER":
            self.charge_stop_attempts = 0
            self.charge_start_attempts = 0
            self.charge_started_confirmed = False
            self.set_phase("SETTING_CUSTOMER_ROUTE")
        else:
            self.set_phase("SETTING_HOME_ROUTE")

        self.send_route()

    # 비동기 서비스 결과 처리
    def poll_service(self):
        if not self.future or not self.future.done():
            return

        action = self.action
        future = self.future

        self.future = None
        self.action = None

        try:
            resp = future.result()
        except Exception as e:
            resp = None
            self.error = str(e)

        if action == "clear":
            if resp and response_ok(resp):
                self.route_points(self.set_cli, "set")
            else:
                self.fail(f"CLEAR ROUTE FAILED: {resp or self.error}")

        elif action in ("set", "change"):
            if resp and response_ok(resp):
                if self.purpose == "CUSTOMER":
                    self.set_phase("WAITING_START_CUSTOMER")
                else:
                    self.set_phase("WAITING_START_HOME")

                self.retry_at = 0

            else:
                self.fail(f"ROUTE SET FAILED: {resp or self.error}")

        elif action == "enable":
            self.enable_ok = False
            self.retry_at = time.monotonic() + 2.0

            if resp and response_ok(resp):
                self.get_logger().info(
                    "ENABLE REQUEST ACCEPTED | WAITING FOR LIVE STATE"
                )
            else:
                self.get_logger().warning(
                    f"ENABLE REQUEST NOT CONFIRMED: {resp or self.error}"
                )

        elif action == "mode":
            if resp and response_ok(resp):
                self.mode_ok = True
            else:
                self.retry_at = time.monotonic() + 2

        elif action == "pause":
            if resp and response_ok(resp):
                self.pause_ok = True
                self.retry_at = 0
                self.get_logger().info(
                    "VEHICLE GATE PAUSE RELEASED"
                )
            else:
                self.retry_at = time.monotonic() + 2
                self.get_logger().warning(
                    f"VEHICLE GATE RELEASE FAILED: {resp or self.error}"
                )
        elif action == "charge_stop_mode":
            if resp and response_ok(resp):
                self.retry_at = time.monotonic() + 1.0
                self.get_logger().info(
                    "STOP MODE REQUEST ACCEPTED | "
                    "WAITING FOR LIVE STATE"
                )
            else:
                self.retry_at = time.monotonic() + 1.0
                self.get_logger().warning(
                    f"STOP MODE REQUEST FAILED: "
                    f"{resp or self.error}"
                )

        elif action == "start":
            if resp and response_ok(resp):
                self.accept_ok = True

                if self.purpose == "CUSTOMER":
                    self.set_phase("DRIVING_TO_CUSTOMER")
                else:
                    self.set_phase("RETURNING_HOME")

            else:
                self.retry_at = time.monotonic() + 2

        elif action == "charge_start":

            if resp is not None and bool(
                getattr(resp, "success", False)
            ):

                self.charge_started_confirmed = True
                self.retry_at = 0.0
                self.charge_start_attempts = 0

                self.get_logger().info(
                    "VIRTUAL CHARGING START CONFIRMED"
                )

                if self.charge_state == "ABORTED":
                    self.fail(
                        "CHARGING ABORTED: "
                        + self.charge_safety_status
                    )
                    return

                if self.phase == "STARTING_CHARGING":
                    self.set_phase("CHARGING")

                if (
                    self.charge_state == "COMPLETED"
                    and self.soc >= TARGET_SOC
                ):
                    self.begin_return()

            else:

                self.charge_started_confirmed = False
                self.retry_at = time.monotonic() + 1.0

                self.get_logger().warning(
                    "VIRTUAL CHARGING START REJECTED: "
                    + str(
                        getattr(resp, "message", self.error)
                        if resp is not None
                        else self.error
                    )
                )

    # Autoware 자율주행 모드 및 출발 승인
    def start_autonomy(self):
        if self.future or time.monotonic() < self.retry_at:
            return

        if self.route_state != RouteState.SET:
            return

        if self.operation_state is None:
            return

        if self.motion_state is None:
            return

        op = self.operation_state

        guard_ok, guard_reason = self.guard_drive_authorized()
        if not guard_ok:
            now = time.monotonic()
            if now - self.guard_wait_log_at >= 5.0:
                self.get_logger().warning(
                    "WAITING FOR VERIFIED GUARD AUTHORITY | " + guard_reason
                )
                self.guard_wait_log_at = now
            return

        if op.is_in_transition:
            return

        if not op.is_autonomous_mode_available:
            self.fail("AUTONOMOUS MODE NOT AVAILABLE")
            return

        if op.mode != OperationModeState.AUTONOMOUS:
            if not self.mode_ok:
                self.call(
                    self.mode_cli,
                    ChangeOperationMode.Request(),
                    "mode"
                )
            return

        if not op.is_autoware_control_enabled:
            self.enable_ok = False

            if self.enable_attempts >= 5:
                self.fail(
                    "AUTOWARE CONTROL STATE NOT CONFIRMED "
                    "AFTER 5 REQUESTS"
                )
                return

            if not self.enable_cli.service_is_ready():
                self.retry_at = time.monotonic() + 1.0
                return

            self.enable_attempts += 1

            self.get_logger().warning(
                f"REQUESTING AUTOWARE CONTROL "
                f"| attempt={self.enable_attempts}/5"
            )

            self.call(
                self.enable_cli,
                ChangeOperationMode.Request(),
                "enable"
            )
            return

        # 실제 OperationModeState로 활성화 확인
        self.enable_ok = True
        self.enable_attempts = 0

        if self.motion_state == MotionState.STARTING:
            if not self.pause_ok:
                if not self.pause_cli.service_is_ready():
                    self.retry_at = time.monotonic() + 2
                    return

                pause_req = SetPause.Request()
                pause_req.pause = False

                self.call(
                    self.pause_cli,
                    pause_req,
                    "pause"
                )
                return
            if not self.accept_ok:
                self.call(
                    self.start_cli,
                    AcceptStart.Request(),
                    "start"
                )
            return

        if self.motion_state == MotionState.MOVING:
            self.accept_ok = True

            if self.purpose == "CUSTOMER":
                self.set_phase("DRIVING_TO_CUSTOMER")
            else:
                self.set_phase("RETURNING_HOME")

    # 도착 + 정차 확인
    def arrived_stopped(self):
        if (
            self.route_state != 3
            or self.odom is None
            or time.monotonic() - self.odom_at > 3
        ):
            self.still_since = None
            return False

        p = self.odom.pose.pose.position

        distance = math.hypot(
            p.x - self.goal["x"],
            p.y - self.goal["y"]
        )

        v = self.odom.twist.twist.linear
        speed = math.hypot(v.x, v.y)

        now = time.monotonic()

        arrival_radius = (
            CHARGE_PAD_RADIUS
            if self.purpose == "CUSTOMER"
            else ARRIVAL_RADIUS
        )

        if distance > arrival_radius or speed > STOP_SPEED:
            self.still_since = None
            return False

        if self.still_since is None:
            self.still_since = now

        return now - self.still_since >= STOP_SECONDS

    def fail(self, reason):
        self.error = str(reason)
        self.get_logger().error(self.error)
        self.set_phase("FAILED")

    # 80% verified charging completion only
    def begin_return(self):
        if (
            not self.charge_started_confirmed
            or self.charge_state != "COMPLETED"
            or self.soc < TARGET_SOC
        ):
            self.get_logger().warning(
                "RETURN BLOCKED: charging completion unverified"
            )
            return

        self.get_logger().info(
            "SOC >= 80% | AUTOMATIC RETURN TO 8677"
        )

        self.begin_route(HOME, "HOME")

    def request_charging_start(self):

        if self.future or time.monotonic() < self.retry_at:
            return

        # 도착 및 정차 확인
        if self.route_state != 3 or self.motion_state != 1:
            return

        op = self.operation_state

        if op is None or op.is_in_transition:
            return

        # STOP 모드 지원 확인
        if not op.is_stop_mode_available:
            self.fail("STOP MODE NOT AVAILABLE")
            return

        # STOP 모드 전환
        if int(op.mode) != 1:

            if self.charge_stop_attempts >= 15:
                self.fail("STOP MODE NOT CONFIRMED")
                return

            if not self.stop_cli.service_is_ready():
                self.retry_at = time.monotonic() + 1.0
                return

            self.charge_stop_attempts += 1

            self.call(
                self.stop_cli,
                ChangeOperationMode.Request(),
                "charge_stop_mode"
            )
            return

        # STOP 상태가 실제로 확인된 경우에만 충전 시작
        if self.charge_start_attempts >= 15:
            self.fail(
                "CHARGING START TIMEOUT: "
                + self.charge_safety_status
            )
            return

        if not self.charge_start_cli.service_is_ready():
            self.retry_at = time.monotonic() + 1.0
            return

        self.charge_start_attempts += 1

        self.call(
            self.charge_start_cli,
            Trigger.Request(),
            "charge_start"
        )


    def tick(self):
        self.poll_service()

        # ==========================================
        # 1. 새로운 충전 요청 수신
        # ==========================================
        if self.phase in ("IDLE", "RETURN_COMPLETE"):

            try:
                req = self.q.get_nowait()
            except queue.Empty:
                self.publish()
                return

            try:
                goal = (
                    dict(req["goal"])
                    if isinstance(req.get("goal"), dict)
                    else self.target(req["target_id"])
                )
            except Exception as e:
                self.fail(f"TARGET LOOKUP FAILED: {e}")
                return

            self.req = req
            self.error = ""

            # 이전 충전 상태 초기화
            # SOC 자체는 가상 충전 노드에서만 수신
            self.charge_state = "IDLE"
            self.charge_state_at = 0.0
            self.charge_safety_status = ""
            self.charge_started_confirmed = False
            self.charge_start_attempts = 0
            self.retry_at = 0.0

            self.get_logger().info(
                f"CHARGE REQUEST RECEIVED: {req['target_id']}"
            )

            self.begin_route(goal, "CUSTOMER")
            return

        # ==========================================
        # 2. 고객 목적지 경로 설정
        # ==========================================
        if self.phase in (
            "SETTING_CUSTOMER_ROUTE",
            "SETTING_HOME_ROUTE"
        ):
            self.send_route()
            return

        # ==========================================
        # 3. Autoware 자동 출발
        # ==========================================
        if self.phase in (
            "WAITING_START_CUSTOMER",
            "WAITING_START_HOME"
        ):
            self.start_autonomy()
            return

        # ==========================================
        # 4. 고객 목적지 주행 및 도착 확인
        # ==========================================
        if self.phase == "DRIVING_TO_CUSTOMER":

            if self.arrived_stopped():

                self.get_logger().info(
                    "CUSTOMER ARRIVAL CONFIRMED | "
                    "REQUESTING VIRTUAL CHARGING"
                )

                # 충전 노드 응답 대기 시작
                self.charge_state_at = time.monotonic()

                self.set_phase("STARTING_CHARGING")

            return

        # ==========================================
        # 5. 가상 충전 시작 요청
        # ==========================================
        if self.phase == "STARTING_CHARGING":

            self.request_charging_start()
            return

        # ==========================================
        # 6. 가상 충전 상태 및 SOC 수신
        # ==========================================
        if self.phase == "CHARGING":

            # 충전 안전 중단
            if self.charge_state == "ABORTED":

                self.fail(
                    "CHARGING ABORTED: "
                    + self.charge_safety_status
                )
                return

            # 충전 노드 데이터 수신 중단
            if (
                self.charge_state_at > 0
                and time.monotonic() - self.charge_state_at > 3.0
            ):

                self.fail("CHARGING STATE STALE")
                return

            # SOC는 가상 충전 노드의 callback에서만 갱신
            self.publish()

            # SOC와 충전 완료 상태를 모두 확인
            if self.charge_state == "COMPLETED":

                if self.soc >= TARGET_SOC:
                    self.begin_return()

                else:
                    self.fail(
                        "CHARGING COMPLETED BELOW TARGET SOC"
                    )

            return

        # ==========================================
        # 7. 8677 복귀 주행 및 도착 확인
        # ==========================================
        if self.phase == "RETURNING_HOME":

            if self.arrived_stopped():

                self.set_phase("RETURN_COMPLETE")

                self.get_logger().info(
                    "RETURN_COMPLETE | HOME TARGET 8677"
                )

                self.req = None
                self.goal = None
                self.purpose = None

                self.charge_state = ""
                self.charge_state_at = 0.0
                self.charge_safety_status = ""

            return

    def snapshot(self):
        guard_ok, guard_reason = self.guard_drive_authorized()
        return dict(
            phase=self.phase,
            soc=round(self.soc, 2),
            guard_authorized=guard_ok,
            guard_reason=guard_reason,
            guard_status_age_s=(
                round(time.monotonic() - self.guard_status_at, 3)
                if self.guard_status_at else None
            ),
            home_target_id=8677,
            customer_target_id=(
                self.req.get("target_id") if self.req else None
            ),
            error=self.error
        )


# GoGun 웹앱 연동 HTTP
def handler_for(node):

    class Handler(BaseHTTPRequestHandler):

        def reply(self, code, data):
            body = json.dumps(data, ensure_ascii=False).encode()

            self.send_response(code)
            self.send_header(
                "Content-Type",
                "application/json; charset=utf-8"
            )
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/state":
                self.reply(200, node.snapshot())

            elif self.path == "/health":
                self.reply(200, {"ok": True})

            else:
                self.reply(404, {"error": "not found"})

        def do_POST(self):
            if self.path != "/request":
                self.reply(404, {"error": "not found"})
                return

            try:
                length = int(self.headers.get("Content-Length", "0"))
                data = json.loads(self.rfile.read(length).decode())

                accepted, message = node.enqueue(data)

                self.reply(
                    202 if accepted else 409,
                    {"accepted": accepted, "message": message}
                )

            except Exception as e:
                self.reply(
                    400,
                    {"accepted": False, "message": str(e)}
                )

        def log_message(self, *args):
            pass

    return Handler


def main():
    rclpy.init()

    node = Manager()

    server = ThreadingHTTPServer(
        ("127.0.0.1", 8766),
        handler_for(node)
    )

    threading.Thread(
        target=server.serve_forever,
        daemon=True
    ).start()

    node.get_logger().info(
        "GOGUN HTTP API READY: PORT 8766"
    )

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
