#!/usr/bin/env python3
import math
import time
from pathlib import Path
from std_msgs.msg import Bool, String

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from autoware_control_msgs.msg import Control
from autoware_vehicle_msgs.msg import ControlModeReport, GearReport
from autoware_vehicle_msgs.srv import ControlModeCommand
from morai_ros2_msgs.msg import EgoVehicleStatus, CtrlCmd
from tier4_control_msgs.msg import IsPaused

from morai_command_converter import convert_control, build_morai_command
from autoware_adapi_v1_msgs.msg import OperationModeState


class MoraiVehicleInterfaceV5(Node):
    def __init__(self):
        from rclpy.qos import QoSProfile
        from rclpy.qos import ReliabilityPolicy, DurabilityPolicy
        from autoware_adapi_v1_msgs.msg import OperationModeState, MrmState
        from tier4_vehicle_msgs.msg import VehicleEmergencyStamped
        from tier4_system_msgs.msg import EmergencyHoldingState
        super().__init__('morai_vehicle_interface_v5')
        self.declare_parameter("maintenance_hold", True)
        from rcl_interfaces.msg import SetParametersResult
        if self.get_parameter('maintenance_hold').value is not True:
            raise RuntimeError('PARKED_BUILD_REQUIRES_HOLD')
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(successful=all(p.name != 'maintenance_hold' or p.value is True for p in params), reason='Parked build: hold cannot be released'))

        self.cmd = None
        self.ego = None
        self.cmd_time = None
        self.ego_time = None
        self.paused = None
        self.pause_time = None
        self.gear = None
        self.gear_time = None
        self.last_preview_time = 0.0

        self.create_subscription(
            Control, '/control/command/control_cmd',
            self.on_cmd, 10
        )

        self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status',
            self.on_ego, qos_profile_sensor_data
        )

        self.create_subscription(
            IsPaused,
            '/control/vehicle_cmd_gate/is_paused',
            self.on_pause,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
        )

        # V5_GEAR_GUARD: 실제 기어 피드백만 사용
        self.create_subscription(
            GearReport,
            '/vehicle/status/gear_status',
            self.on_gear_status,
            10
        )

        # V5_SAFE_ACTUATOR_V1
        # 명시적 안전 검증 전까지 출력 절대 비활성화
        self.output_enabled = True
        self.autonomous_authorized = False
        self.reported_mode = ControlModeReport.NOT_READY
        self.sent_drive = False
        self.operation_mode = None
        self.operation_time = None

        # V5_PRIVATE_CANDIDATE_V1
        # Safety Guard 검사용 중간 토픽
        # MORAI /ctrl_cmd와는 별개이며 구동하지 않음
        self.candidate_pub = self.create_publisher(
            CtrlCmd,
            '/morai/v5/candidate_ctrl_cmd',
            10
        )

        # V5_SHARED_OUTPUT_LOCK_V1
        # Stop Guard와 동일한 잠금을 발행자 생성 전 획득
        self.output_pub = None
        self.output_lock_fd = None

        if self.output_enabled:
            import os
            import fcntl
            from pathlib import Path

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
                fcntl.flock(
                    fd,
                    fcntl.LOCK_EX | fcntl.LOCK_NB
                )

                if self.count_publishers('/ctrl_cmd') != 0:
                    raise RuntimeError(
                        "CTRL_CMD_ALREADY_OWNED"
                    )

                pub = self.create_publisher(
                    CtrlCmd, '/ctrl_cmd', 10
                )

            except BaseException:
                os.close(fd)
                raise

            self.output_lock_fd = fd
            self.output_pub = pub


        operation_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(
            OperationModeState,
            '/system/operation_mode/state',
            self.on_operation_mode,
            operation_qos
        )

        self.mode_pub = self.create_publisher(
            ControlModeReport,
            '/vehicle/status/control_mode', 10
        )

        self.mode_srv = self.create_service(
            ControlModeCommand,
            '/control/control_mode_request',
            self.on_mode_request
        )

        self.create_timer(0.2, self.publish_mode)
        self.create_timer(0.05, self.actuator_tick)
        self.create_timer(2.0, self.check_status)

        self.get_logger().info(
            'V5 시작 | 출력 소유권 확보 | '
            'AUTONOMOUS 승인 전 actuator 출력 차단'
        )


        self.city30_safety_samples = {}
        self.city30_safety_subs = []

        safety_topics = [
            ("gate", OperationModeState,
             "/control/vehicle_cmd_gate/operation_mode",
             DurabilityPolicy.TRANSIENT_LOCAL),

            ("mrm", MrmState,
             "/system/fail_safe/mrm_state",
             DurabilityPolicy.VOLATILE),

            ("emergency", VehicleEmergencyStamped,
             "/control/command/emergency_cmd",
             DurabilityPolicy.TRANSIENT_LOCAL),

            ("holding", EmergencyHoldingState,
             "/system/emergency_holding",
             DurabilityPolicy.VOLATILE)
        ]

        for key, cls, topic, durability in safety_topics:

            qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=durability
            )

            self.city30_safety_subs.append(
                self.create_subscription(
                    cls,
                    topic,
                    lambda msg,k=key:
                        self.city30_safety_samples.update(
                            {k:(msg,time.monotonic())}
                        ),
                    qos
                )
            )


        self.integration_samples = {}
        self.integration_latch = Path.home()/"morai_ws/state/kcity_independent_stop_latch_v1.json"
        self.integration_subs = []
        for key, cls, topic, durability in [
            ("stop", Bool, "/morai/kcity/independent_stop_request", DurabilityPolicy.TRANSIENT_LOCAL),
            ("supervisor", String, "/morai/kcity/safety_supervisor/status", DurabilityPolicy.VOLATILE),
        ]:
            self.integration_subs.append(self.create_subscription(
                cls, topic, lambda msg,k=key: self.integration_samples.update({k:(msg,time.monotonic())}),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=durability)))

    def independent_veto_clear(self):
        # The current guard/supervisor cannot establish independent braking.
        # Never treat absence, stale messages or a latch as permission.
        if self.integration_latch.exists():
            return False
        expected = {
            "stop": ("/morai/kcity/independent_stop_request", "kcity_independent_stop_guard_v1"),
            "supervisor": ("/morai/kcity/safety_supervisor/status", "kcity_safety_supervisor_v1"),
        }
        now = time.monotonic()
        for key, (topic, name) in expected.items():
            endpoints = self.get_publishers_info_by_topic(topic)
            if len(endpoints) != 1 or endpoints[0].node_name != name or endpoints[0].node_namespace != "/":
                return False
            record = self.integration_samples.get(key)
            if record is None or not 0 <= now-record[1] < 0.6:
                return False
        if self.integration_samples["stop"][0].data is not False:
            return False
        status = self.integration_samples["supervisor"][0].data
        if status.split("|",1)[0].strip() != "READY":
            return False
        pubs = self.get_publishers_info_by_topic("/ctrl_cmd")
        return (len(pubs)==1 and pubs[0].node_name==self.get_name()
                and pubs[0].node_namespace==self.get_namespace()
                and self.output_lock_fd is not None)

    def on_cmd(self, msg):
        self.cmd = msg
        now = time.monotonic()
        self.cmd_time = now

        # Autoware 명령을 MORAI 형식으로 변환한 뒤
        # 구동 토픽이 아닌 중간 토픽에만 발행
        try:
            candidate_result = build_morai_command(
                velocity_ms=float(msg.longitudinal.velocity),
                acceleration_ms2=float(msg.longitudinal.acceleration),
                steering_rad=float(msg.lateral.steering_tire_angle),
                max_steering_rad=math.radians(35.0),
                max_speed_kmh=30.0
            )

            candidate = CtrlCmd()
            candidate.header.stamp = (
                self.get_clock().now().to_msg()
            )

            for field, value in candidate_result.items():
                setattr(candidate, field, value)

            self.candidate_pub.publish(candidate)

        except (ValueError, TypeError, AttributeError) as exc:
            self.get_logger().warn(
                f'내부 제어 명령 변환 거절: {exc}'
            )

        # 2초마다 실제 Gate 명령을 변환해서 미리보기
        if now - self.last_preview_time < 2.0:
            return
        self.last_preview_time = now

        try:
            result = build_morai_command(
                velocity_ms=float(msg.longitudinal.velocity),
                acceleration_ms2=float(msg.longitudinal.acceleration),
                steering_rad=float(msg.lateral.steering_tire_angle),
                max_steering_rad=math.radians(35.0),
                max_speed_kmh=30.0
            )
        except ValueError as exc:
            self.get_logger().warn(
                f"V5 DRY-RUN 변환 차단: {exc}"
            )
            return

        # 변환 결과만 확인. 절대 publish하지 않음.
        preview = CtrlCmd()
        for field, value in result.items():
            setattr(preview, field, value)

        self.get_logger().info(
            f"V5 DRY-RUN | type={preview.longl_cmd_type} "
            f"velocity={preview.velocity:.2f}km/h "
            f"accel={preview.accel:.2f} "
            f"brake={preview.brake:.2f} "
            f"steer={preview.front_steer:.4f} "
            "| NOT PUBLISHED"
        )

    def on_ego(self, msg):
        self.ego = msg
        self.ego_time = time.monotonic()

    def on_pause(self, msg):
        self.paused = bool(msg.data)
        self.pause_time = time.monotonic()

    def on_gear_status(self, msg):
        self.gear = msg.report
        self.gear_time = time.monotonic()

    def on_mode_request(self, request, response):
        # V5_SAFE_PREFLIGHT_V2
        response.success = False
        now = time.monotonic()

        def fresh(stamp, limit):
            return (
                stamp is not None
                and 0.0 <= now - stamp < limit
            )

        if request.mode == ControlModeCommand.Request.MANUAL:

            if self.ego is None or not fresh(self.ego_time, 0.5):
                self.get_logger().warn(
                    "MANUAL 거절: 차량 상태 최신 데이터 없음"
                )
                return response

            try:
                vx = float(self.ego.velocity.x)
                vy = float(self.ego.velocity.y)
                vz = float(self.ego.velocity.z)
                speed_kmh = math.sqrt(
                    vx**2 + vy**2 + vz**2
                ) * 3.6

                if not math.isfinite(speed_kmh):
                    raise ValueError("속도 비정상")

                if speed_kmh > 0.18:
                    raise ValueError("차량 정지 확인 필요")

            except (ValueError, TypeError, AttributeError) as exc:
                self.get_logger().warn(
                    f"MANUAL 전환 거절: {exc}"
                )
                return response

            if self.output_pub is not None:
                self.send_safe_brake()

            self.autonomous_authorized = False
            self.reported_mode = ControlModeReport.MANUAL
            self.sent_drive = False
            response.success = True

            self.get_logger().info(
                "MANUAL 승인 | 정지 확인 | 안전 제동"
            )

        elif request.mode == ControlModeCommand.Request.AUTONOMOUS:

            if self.get_parameter("maintenance_hold").value:
                self.autonomous_authorized = False
                response.success = False
                return response


            # 기존 승인은 해제하고 매 요청마다 재검증
            self.autonomous_authorized = False

            checks = {
                "추가 안전 상태": (
                    self.city30_safety_ok()
                ),
                "출력 소유권": (
                    self.output_enabled
                    and self.output_pub is not None
                ),
                "Control 명령 최신": (
                    self.cmd is not None
                    and fresh(self.cmd_time, 0.5)
                ),
                "차량 상태 최신": (
                    self.ego is not None
                    and fresh(self.ego_time, 0.5)
                ),
                "기어 피드백 최신": (
                    fresh(self.gear_time, 1.0)
                    and self.gear == GearReport.DRIVE
                ),
                "Gate 상태 최신": (
                    self.paused is True
                    and self.pause_time is not None
                ),
                "Operation Mode 최신": (
                    self.operation_mode is not None
                    and self.operation_time is not None
                )
            }

            failed = [
                name for name, ok in checks.items() if not ok
            ]

            if failed:
                self.get_logger().warn(
                    "AUTONOMOUS 거절: " + ", ".join(failed)
                )
                return response

            try:
                vx = float(self.ego.velocity.x)
                vy = float(self.ego.velocity.y)
                vz = float(self.ego.velocity.z)

                speed_kmh = math.sqrt(
                    vx**2 + vy**2 + vz**2
                ) * 3.6

                if not math.isfinite(speed_kmh):
                    raise ValueError("차량 속도 비정상")

                if speed_kmh > 1.5:
                    raise ValueError("속도 제한 초과")

                velocity_ms = float(
                    self.cmd.longitudinal.velocity
                )
                acceleration_ms2 = float(
                    self.cmd.longitudinal.acceleration
                )
                steering_rad = float(
                    self.cmd.lateral.steering_tire_angle
                )

                values = [
                    velocity_ms,
                    acceleration_ms2,
                    steering_rad
                ]

                if not all(math.isfinite(v) for v in values):
                    raise ValueError("제어 명령 비정상")

                if velocity_ms < 0:
                    raise ValueError("후진 명령 미지원")

                if abs(steering_rad) > math.radians(35.0):
                    raise ValueError("최대 조향각 초과")

                # 실제 발행하지 않고 변환 가능 여부만 확인
                build_morai_command(
                    velocity_ms=velocity_ms,
                    acceleration_ms2=acceleration_ms2,
                    steering_rad=steering_rad,
                    max_steering_rad=math.radians(35.0),
                    max_speed_kmh=30.0
                )

            except (ValueError, TypeError, AttributeError) as exc:
                self.get_logger().warn(
                    f"AUTONOMOUS 거절: {exc}"
                )
                return response

            self.autonomous_authorized = True
            self.reported_mode = ControlModeReport.AUTONOMOUS
            response.success = True

            gate_state = (
                "PAUSED" if self.paused else "UNPAUSED"
            )

            self.get_logger().info(
                "AUTONOMOUS 승인 | "
                "안전 사전검사 통과 | "
                "MAX_SPEED=30.0km/h | "
                f"GATE={gate_state}"
            )

        else:
            self.get_logger().warn(
                "지원하지 않는 제어 모드 요청"
            )

        return response

    def publish_mode(self):
        msg = ControlModeReport()
        msg.stamp = self.get_clock().now().to_msg()
        msg.mode = self.reported_mode
        self.mode_pub.publish(msg)

    def on_operation_mode(self, msg):
        self.operation_mode = msg
        self.operation_time = time.monotonic()

    def send_safe_brake(self):
        if self.output_pub is None:
            return

        msg = CtrlCmd()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.longl_cmd_type = 1
        msg.accel = 0.0
        msg.brake = 1.0
        msg.front_steer = 0.0
        msg.rear_steer = 0.0

        self.output_pub.publish(msg)


    def city30_safety_ok(self, require_drive=False):

        if not self.independent_veto_clear():
            return False

        topics = [
            "/control/vehicle_cmd_gate/is_paused",
            "/system/operation_mode/state",
            "/control/vehicle_cmd_gate/operation_mode",
            "/system/fail_safe/mrm_state",
            "/control/command/emergency_cmd",
            "/system/emergency_holding"
        ]

        if any(
            self.count_publishers(t)!=1
            for t in topics
        ):
            return False

        now = time.monotonic()

        values = {}

        for key in [
            "gate","mrm","emergency","holding"
        ]:

            record = self.city30_safety_samples.get(key)

            if record is None:
                return False

            msg, stamp = record

            if not 0 <= now-stamp < 0.5:
                return False

            values[key] = msg

        gate = values["gate"]
        mrm = values["mrm"]

        if (
            mrm.state != mrm.NORMAL
            or mrm.behavior != mrm.NONE
            or values["emergency"].emergency
            or values["holding"].is_holding
        ):
            return False

        if require_drive:

            op = self.operation_mode

            if op is None:
                return False

            if not (
                gate.mode == 2
                and gate.is_autoware_control_enabled
                and not gate.is_in_transition
                and gate.mode == op.mode
                and gate.is_autoware_control_enabled
                    == op.is_autoware_control_enabled
                and gate.is_in_transition
                    == op.is_in_transition
            ):
                return False

        return True

    def actuator_tick(self):

        if self.get_parameter("maintenance_hold").value:
            self.autonomous_authorized = False
            self.send_safe_brake()
            return

        if not self.independent_veto_clear():
            self.autonomous_authorized = False
            self.send_safe_brake()
            return

        # 실제 출력은 명시적 검증 전까지 비활성화
        if not self.output_enabled or self.output_pub is None:
            return

        now = time.monotonic()

        def fresh(stamp, limit):
            return (
                stamp is not None
                and 0 <= now - stamp < limit
            )

        op = self.operation_mode

        ready = (
            self.city30_safety_ok(require_drive=True)
            and fresh(self.cmd_time, 0.5)
            and fresh(self.ego_time, 0.5)
            and fresh(self.gear_time, 1.0)
            and self.pause_time is not None
            and self.operation_time is not None
            and self.paused is False
            and self.gear == GearReport.DRIVE
            and op is not None
            and op.mode == 2
            and op.is_autoware_control_enabled
            and not op.is_in_transition
            and getattr(
                self, "autonomous_authorized", False
            )
        )

        # 조건 불충족이면 구동하지 않고 제동 명령
        if not ready:
            if self.sent_drive:
                self.autonomous_authorized = False

            self.send_safe_brake()
            return

        try:
            velocity = self.ego.velocity
            speed_kmh = math.sqrt(
                velocity.x**2 +
                velocity.y**2 +
                velocity.z**2
            ) * 3.6

            if not math.isfinite(speed_kmh):
                raise ValueError("차량 속도 비정상")

            if speed_kmh > 30.5:
                raise ValueError("속도 제한 초과")

            result = build_morai_command(
                velocity_ms=float(
                    self.cmd.longitudinal.velocity
                ),
                acceleration_ms2=float(
                    self.cmd.longitudinal.acceleration
                ),
                steering_rad=float(
                    self.cmd.lateral.steering_tire_angle
                ),
                max_steering_rad=math.radians(35.0),
                max_speed_kmh=30.0
            )

            msg = CtrlCmd()
            msg.header.stamp = (
                self.get_clock().now().to_msg()
            )

            for field, value in result.items():
                setattr(msg, field, value)

            self.output_pub.publish(msg)
            # 전진 명령 발행 이력을 유지한다.
            # 정지 명령 생성만으로는 이력을 해제하지 않는다.
            if msg.longl_cmd_type == 2 and msg.velocity > 0:
                self.sent_drive = True

        except (ValueError, AttributeError, TypeError) as exc:
            self.get_logger().error(f'제어 오류: {exc}')
            self.autonomous_authorized = False
            self.send_safe_brake()
            # 실제 정지와 제어권 인계 전까지 이력 유지

    def check_status(self):
        now = time.monotonic()

        cmd_ok = (
            self.cmd_time is not None
            and now - self.cmd_time < 0.5
        )

        ego_ok = (
            self.ego_time is not None
            and now - self.ego_time < 0.5
        )

        pause_ok = (
            self.pause_time is not None
            and now - self.pause_time < 2.0
        )

        if not cmd_ok or not ego_ok:
            self.get_logger().warn(
                f'통신 상태 | CMD={cmd_ok} '
                f'EGO={ego_ok} | 제어 차단'
            )
            return

        vx = float(self.ego.velocity.x)
        vy = float(self.ego.velocity.y)

        if not all(math.isfinite(v) for v in [vx, vy]):
            self.get_logger().error(
                '차량 속도 비정상 | 제어 차단'
            )
            return

        speed = math.hypot(vx, vy)

        # V5_GEAR_PREFLIGHT: Pause 중에도 실제 기어 검사
        # 실제 기어를 확인하지 못하면 제어 준비 불가
        if self.gear_time is None:
            self.get_logger().warn(
                '실제 기어 피드백 없음 | 제어 차단'
            )
            return

        if now - self.gear_time > 1.0:
            self.get_logger().warn(
                '기어 피드백 시간 초과 | 제어 차단'
            )
            return

        if self.gear != GearReport.DRIVE:
            self.get_logger().warn(
                '전진 기어 미확인 | 제어 차단'
            )
            return

        if self.paused is None:
            self.get_logger().warn(
                'Gate 상태 수신 없음 | 제어 차단'
            )
            return

        if self.paused:
            self.get_logger().info(
                f'LINK=OK | EGO={speed:.3f}m/s '
                '| GEAR=DRIVE | GATE=PAUSED | 제어 차단'
            )
            return

        if not pause_ok:
            self.get_logger().warn(
                'Gate 해제 상태가 오래됨 | 제어 차단'
            )
            return

        try:
            result = convert_control(
                velocity_ms=float(
                    self.cmd.longitudinal.velocity
                ),
                acceleration_ms2=float(
                    self.cmd.longitudinal.acceleration
                ),
                steering_rad=float(
                    self.cmd.lateral.steering_tire_angle
                ),
                max_steering_rad=math.radians(35.0)
            )

            self.get_logger().info(
                f'변환 결과: {result} | '
                '실제 명령 발행 없음'
            )

        except ValueError as exc:
            self.get_logger().warn(
                f'V5 상태 미리보기 변환 차단: {exc}'
            )


    def destroy_node(self):
        # V5_SHARED_OUTPUT_CLEANUP_V1
        import os
        import fcntl

        pub = getattr(self, "output_pub", None)
        fd = getattr(self, "output_lock_fd", None)

        try:
            if pub is not None:
                self.destroy_publisher(pub)
                self.output_pub = None
        finally:
            if fd is not None:
                try:
                    fcntl.flock(fd, fcntl.LOCK_UN)
                finally:
                    os.close(fd)
                    self.output_lock_fd = None

        return super().destroy_node()

def main():
    rclpy.init()
    node = MoraiVehicleInterfaceV5()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
