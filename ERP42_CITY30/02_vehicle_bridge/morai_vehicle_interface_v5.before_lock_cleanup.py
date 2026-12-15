#!/usr/bin/env python3
import math
import time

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
        super().__init__('morai_vehicle_interface_v5')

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
        self.output_enabled = False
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


        self.create_subscription(
            OperationModeState,
            '/system/operation_mode/state',
            self.on_operation_mode,
            10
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
            'V5 시작 | 통합 감시 전용 | '
            'NOT_READY | /ctrl_cmd 발행 없음'
        )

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
                max_speed_kmh=1.0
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
                max_speed_kmh=1.0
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
        response.success = False

        if request.mode == ControlModeCommand.Request.MANUAL:
            # 실제 제어 출력을 소유하지 않을 때만 수동 전환
            if not self.output_enabled and not self.sent_drive:
                self.autonomous_authorized = False
                self.reported_mode = ControlModeReport.MANUAL
                response.success = True
                self.get_logger().info(
                    'MANUAL 승인 | MORAI 제어 명령 발행 없음'
                )
            else:
                self.get_logger().warn(
                    'MANUAL 전환 보류: 출력 제어 상태 확인 필요'
                )

        elif request.mode == ControlModeCommand.Request.AUTONOMOUS:
            # 제동·제어권 검증 전에는 자동제어 절대 불허
            self.autonomous_authorized = False
            self.get_logger().warn(
                'AUTONOMOUS 거절: 실제 구동 검증 미완료'
            )

        else:
            self.get_logger().warn(
                '지원하지 않는 제어 모드 요청'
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

    def actuator_tick(self):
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
            fresh(self.cmd_time, 0.5)
            and fresh(self.ego_time, 0.5)
            and fresh(self.gear_time, 1.0)
            and fresh(self.pause_time, 2.0)
            and fresh(self.operation_time, 1.0)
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
            # 이전에 실제 주행 명령을 보낸 경우에만 제동.
            # sent_drive는 고장 시 유지하여 제동을 반복.
            if self.sent_drive:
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

            if speed_kmh > 1.5:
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
                max_speed_kmh=1.0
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
            if self.sent_drive:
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
                max_steering_rad=None
            )

            self.get_logger().info(
                f'변환 결과: {result} | '
                '실제 명령 발행 없음'
            )

        except ValueError as exc:
            self.get_logger().warn(
                f'V4 변환 차단: {exc}'
            )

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
