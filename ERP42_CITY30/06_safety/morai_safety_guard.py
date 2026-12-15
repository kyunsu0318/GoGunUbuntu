#!/usr/bin/env python3

import math
import time
import rclpy

from rclpy.node import Node
from std_msgs.msg import UInt64
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from autoware_control_msgs.msg import Control
from autoware_vehicle_msgs.msg import (
    ControlModeReport,
    GearReport
)
from autoware_adapi_v1_msgs.msg import OperationModeState
from morai_ros2_msgs.msg import EgoVehicleStatus, CtrlCmd
from tier4_control_msgs.msg import IsPaused
from autoware_adapi_v1_msgs.msg import MrmState


class MoraiSafetyGuard(Node):

    def __init__(self, node_name='morai_safety_guard'):
        super().__init__(node_name)

        # 초기 버전은 감시 전용
        # /ctrl_cmd 발행자를 절대 생성하지 않음
        self.output_enabled = False
        self.data = {}
        self.times = {}

        gate_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        topics = [
            ('mrm', MrmState,
             '/system/fail_safe/mrm_state', 10),
            ('cmd', Control,
             '/control/command/control_cmd', 10),

            ('ego', EgoVehicleStatus,
             '/ego_vehicle_status',
             qos_profile_sensor_data),

            # GUARD_CANDIDATE_V1
            ('candidate', CtrlCmd,
             '/morai/v5/candidate_ctrl_cmd', 10),

            ('gear', GearReport,
             '/vehicle/status/gear_status', 10),

            ('gate', IsPaused,
             '/control/vehicle_cmd_gate/is_paused',
             gate_qos),

            ('v5', ControlModeReport,
             '/vehicle/status/control_mode', 10),

            ('operation', OperationModeState,
             '/system/operation_mode/state', gate_qos),
        ]

        self.guard_subscriptions = []

        for key, msg_type, topic, qos in topics:
            sub = self.create_subscription(
                msg_type,
                topic,
                lambda msg, name=key: self.receive(name, msg),
                qos
            )
            self.guard_subscriptions.append(sub)

        # 독립 Safety Guard만 생존 신호를 발행 (Relay 상속 인스턴스는 제외).
        # 이 신호는 차량 제어권/제동 검증을 승인하지 않음.
        if type(self) is MoraiSafetyGuard:
            self.independent_heartbeat_pub = self.create_publisher(
                UInt64, '/morai/safety_guard/heartbeat', 10
            )
            self.independent_heartbeat_seq = 0
            self.create_timer(0.1, self.publish_independent_heartbeat)

        self.create_timer(2.0, self.report)

        self.get_logger().info(
            'Safety Guard 시작 | OBSERVE ONLY | '
            '/ctrl_cmd 발행 없음'
        )

    def publish_independent_heartbeat(self):
        msg = UInt64()
        msg.data = self.independent_heartbeat_seq
        self.independent_heartbeat_seq += 1
        self.independent_heartbeat_pub.publish(msg)

    def receive(self, name, msg):
        self.data[name] = msg
        self.times[name] = time.monotonic()

    def fresh(self, name, seconds):
        stamp = self.times.get(name)

        return (
            stamp is not None
            and 0 <= time.monotonic() - stamp < seconds
        )

    def check(self):
        limits = {
            'cmd': 0.5,
            'candidate': 0.5,
            'mrm': 1.0,
            'ego': 0.5,
            'gear': 1.0,
            'v5': 0.7,
            # Operation은 상태 변경형 메시지:
            # 마지막 메시지 수신 시각으로 heartbeat 판단하지 않음
        }

        for name, limit in limits.items():
            if not self.fresh(name, limit):
                return f'{name.upper()} 미수신/시간 초과'


        # MRM_GUARD_CHECK_V1
        # 정상 MRM 상태에서만 주행 후보 허용
        if self.count_publishers(
            '/system/fail_safe/mrm_state'
        ) != 1:
            return 'MRM 발행자 비정상'

        mrm = self.data['mrm']
        if not (
            mrm.state == MrmState.NORMAL
            and mrm.behavior == MrmState.NONE
        ):
            return 'MRM 정상 상태 아님'

        # Operation은 보관된 상태와 발행자 존재 여부를 확인
        # V5 중간 명령의 값 검증
        c = self.data['candidate']

        vals = [
            c.velocity, c.accel, c.brake,
            c.front_steer, c.rear_steer,
            c.acceleration
        ]

        if not all(math.isfinite(float(x)) for x in vals):
            return 'CANDIDATE 비정상 숫자'

        if c.longl_cmd_type not in (1, 2):
            return 'CANDIDATE 제어 방식 오류'

        if not (
            0 <= c.velocity <= 1.0
            and 0 <= c.accel <= 1.0
            and 0 <= c.brake <= 1.0
            and abs(c.front_steer) <= 1.0
            and abs(c.rear_steer) <= 1.0
        ):
            return 'CANDIDATE 제한값 초과'

        if c.longl_cmd_type == 1 and not (
            c.velocity == 0.0
            and c.accel == 0.0
            and c.brake > 0.0
        ):
            return 'CANDIDATE 제동 명령 불일치'

        if c.longl_cmd_type == 2 and not (
            c.velocity > 0.0
            and c.brake == 0.0
        ):
            return 'CANDIDATE 전진 명령 불일치'

        if 'operation' not in self.data:
            return 'OPERATION 상태 미수신'

        if self.count_publishers(
            '/system/operation_mode/state'
        ) < 1:
            return 'OPERATION 발행자 없음'

        # 운영 모드 상태 최신성: 불명확하면 차단
        if not self.fresh('operation', 2.0):
            return 'OPERATION 상태 최신성 미확인'

        if 'gate' not in self.data:
            return 'GATE 미수신'

        if self.data['gate'].data is True:
            return 'GATE PAUSED'

        if not self.fresh('gate', 2.0):
            return 'GATE 해제 상태 최신성 미확인'

        if self.data['gear'].report != GearReport.DRIVE:
            return '전진 기어 미확인'

        if self.data['v5'].mode != ControlModeReport.AUTONOMOUS:
            return 'V5 자율제어권 없음'

        op = self.data['operation']

        if not (
            op.mode == 2
            and op.is_autoware_control_enabled
            and not op.is_in_transition
        ):
            return 'Autoware 자율제어 상태 아님'

        vel = self.data['ego'].velocity

        values = [vel.x, vel.y, vel.z]
        if not all(math.isfinite(v) for v in values):
            return '차량 속도 비정상'

        speed = math.sqrt(sum(v*v for v in values))*3.6

        if speed > 1.5:
            return '시험 속도 상한 초과'

        cmd = self.data['cmd']
        requested = [
            cmd.longitudinal.velocity,
            cmd.longitudinal.acceleration,
            cmd.lateral.steering_tire_angle
        ]

        if not all(math.isfinite(v) for v in requested):
            return '제어 명령 비정상'

        return 'READY'

    def report(self):
        reason = self.check()

        c = self.data.get('candidate')
        if c is not None and self.fresh('candidate', 0.5):
            c_text = (
                f'type={c.longl_cmd_type} '
                f'velocity={c.velocity:.2f}km/h '
                f'brake={c.brake:.2f}'
            )
        else:
            c_text = '미수신/시간 초과'

        self.get_logger().info(
            f'GUARD=OBSERVE_ONLY | '
            f'상태={reason} | '
            f'CANDIDATE={c_text} | '
            f'/ctrl_cmd 발행 없음'
        )


def main():
    rclpy.init()
    node = MoraiSafetyGuard()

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
