#!/usr/bin/env python3
import rclpy
import time
import os
import fcntl
from pathlib import Path
from std_msgs.msg import String
from morai_ros2_msgs.msg import CtrlCmd
from morai_safety_guard import MoraiSafetyGuard
from kcity_actuator_core_v1 import select_command
from kcity_session_policy_v2 import Phase
from std_msgs.msg import UInt64
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, DurabilityPolicy
)


class MoraiGuardRelay(MoraiSafetyGuard):

    def __init__(self):
        super().__init__('morai_guard_relay')

        # 기본값: 실제 차량 제어 금지
        self.output_enabled = False
        self.control_owned = False

        # KCITY_ACTUATOR_CORE_INTEGRATION_V1
        # 실제 안전 검증과 명시적 승인 전까지 차단
        self.authority_approved = False
        self.independent_brake_verified = False
        self.drive_latched = False
        self.ctrl_pub = None
        self.session_phase = Phase.BLOCKED
        # KCITY_SESSION_EVENTS_V4: request services never authorize output.
        self.session_last_reason = 'BLOCKED'
        self.session_last_event = 'INIT'
        self.session_handoff_since = None
        self.session_status_pub = self.create_publisher(
            String, '/morai/kcity/session/status', 10
        )
        self.session_services = []
        for name, event in (
            ('prepare', 'PREPARE'),
            ('request_handoff', 'REQUEST_HANDOFF'),
            ('confirm_handoff', 'CONFIRM_HANDOFF'),
            ('cancel', 'CANCEL'),
            ('abort', 'ABORT'),
            ('manual_reset', 'MANUAL_RESET'),
        ):
            self.session_services.append(self.create_service(
                Trigger, '/morai/kcity/session/' + name,
                self.session_event_service_callback(event)
            ))
        self.session_services.append(self.create_service(
            Trigger, '/morai/kcity/session/get_status',
            self.session_status_service_callback
        ))
        # KCITY_HANDOFF_REQUIREMENTS_V5: read-only, never authorizes release.
        self.session_services.append(self.create_service(
            Trigger, '/morai/kcity/session/handoff_requirements',
            self.session_handoff_requirements_callback
        ))
        self.create_timer(0.5, self.publish_session_status)

        # KCITY_OUTPUT_OWNER_LEASE_V1
        # 실제 출력권은 프로세스 간 배타 잠금으로 보호
        self.output_lock_fd = None
        self.output_lock_path = (
            Path.home()
            / "morai_ws/state/kcity_output_owner.lock"
        )

        # KCITY_STOP_REQUEST_INTERLOCK_V1
        # 수신되지 않은 정지 요청은 안전한 상태로 인정하지 않음
        self.stop_requested = True
        self.stop_at = None
        self.stop_latched = False

        stop_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.stop_sub = self.create_subscription(
            Bool,
            '/morai/kcity/independent_stop_request',
            self.on_stop_request,
            stop_qos
        )

        # Watchdog 상태 수신
        self.wd_status = None
        self.wd_status_at = None

        self.wd_sub = self.create_subscription(
            String,
            '/morai/watchdog/status',
            self.on_watchdog_status,
            10
        )

        self.create_timer(0.05, self.relay_tick)

        # 생존 신호만 발행하며 차량 제어에는 관여하지 않음
        self.heartbeat_pub = self.create_publisher(
            UInt64, '/morai/guard_relay/heartbeat', 10
        )
        self.heartbeat_seq = 0
        self.create_timer(0.1, self.publish_heartbeat)

        # 별도 Safety Guard 프로세스의 증가하는 heartbeat 검증.
        self.independent_guard_seq = None
        self.independent_guard_at = None
        self.independent_guard_sub = self.create_subscription(
            UInt64, '/morai/safety_guard/heartbeat',
            self.on_independent_guard_heartbeat, 10
        )

        # 감시 전용 진단 토픽
        self.wd_diag_pub = self.create_publisher(
            String,
            '/morai/guard_relay/watchdog_diagnostic',
            10
        )
        self.create_timer(
            0.2, self.publish_watchdog_diagnostic
        )

        self.get_logger().info(
            'Guard Relay 시작 | OUTPUT OFF | '
            'CONTROL NOT OWNED'
        )

    def on_independent_guard_heartbeat(self, msg):
        seq = int(msg.data)
        prev = self.independent_guard_seq
        # 최초 메시지는 기준값으로만 기록. 이후 증가를 확인해야 생존 인정.
        if prev is None or seq > prev:
            self.independent_guard_seq = seq
            if prev is not None:
                self.independent_guard_at = time.monotonic()

    def independent_guard_alive(self, now):
        return (
            self.independent_guard_at is not None
            and 0 <= now - self.independent_guard_at < 0.6
            and self.count_publishers('/morai/safety_guard/heartbeat') == 1
        )

    def publish_heartbeat(self):
        msg = UInt64()
        msg.data = self.heartbeat_seq
        self.heartbeat_seq += 1
        self.heartbeat_pub.publish(msg)

    def publish_watchdog_diagnostic(self):
        msg = String()

        wd_state = (
            'WATCHDOG_OK'
            if self.watchdog_ok()
            else 'WATCHDOG_BLOCK'
        )

        output_state = (
            'OUTPUT_OFF'
            if not self.output_enabled
            else 'OUTPUT_ON'
        )

        stop_state = (
            'STOP_CLEAR'
            if self.stop_interlock_ok()
            else 'STOP_BLOCK'
        )

        msg.data = (
            f'{wd_state} | {output_state} | {stop_state}'
        )
        self.wd_diag_pub.publish(msg)

    def on_stop_request(self, msg):
        self.stop_requested = bool(msg.data)
        self.stop_at = time.monotonic()

        if self.stop_requested:
            self.stop_latched = True

    def stop_interlock_ok(self):
        return (
            self.stop_at is not None
            and time.monotonic() - self.stop_at < 0.6
            and self.count_publishers(
                '/morai/kcity/independent_stop_request'
            ) == 1
            and not self.stop_requested
            and not self.stop_latched
        )

    def on_watchdog_status(self, msg):
        self.wd_status = msg.data
        self.wd_status_at = time.monotonic()

    def watchdog_ok(self):
        if self.wd_status != 'ALIVE':
            return False

        if self.wd_status_at is None:
            return False

        if time.monotonic() - self.wd_status_at > 0.6:
            return False

        if self.count_publishers(
            '/morai/watchdog/status'
        ) != 1:
            return False

        return True

    def send_brake(self):
        # KCITY_SINGLE_WRITER_FINAL_GUARD_V1
        # 다른 출력자가 있으면 명령 충돌 방지
        if (
            self.ctrl_pub is None
            or self.output_lock_fd is None
            or not self.output_enabled
            or not self.control_owned
            or self.count_publishers('/ctrl_cmd') != 1
        ):
            return

        msg = CtrlCmd()
        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )
        msg.longl_cmd_type = 1
        msg.accel = 0.0
        msg.brake = 1.0
        msg.velocity = 0.0
        msg.acceleration = 0.0
        msg.front_steer = 0.0
        msg.rear_steer = 0.0

        self.ctrl_pub.publish(msg)

    def ensure_output_lease(self):
        from kcity_output_lease_v1 import OutputLease

        if self.output_lock_fd is not None:
            lease = getattr(self, '_shared_output_lease', None)
            return bool(
                lease is not None
                and lease.owned
                and lease._fd == self.output_lock_fd
            )

        lease = OutputLease(self.output_lock_path)
        if not lease.acquire():
            return False

        self._shared_output_lease = lease
        self.output_lock_fd = lease._fd
        return True


        # KCITY_BRAKE_PRIORITY_V1
        # 출력권 확보 후 안전 조건 위반 시
        # 과거 주행 여부와 무관하게 제동
    # KCITY_V2_DRIVE_INTERLOCK_V3
    def session_policy_evidence(self):
        """V2는 승인 모델이다. 현재 미검증 항목은 False로 고정된다.

        이 함수는 오직 정상 주행 명령의 마지막 관문으로만 사용.
        독립 비상 제동 호출 경로를 이 함수로 막지 않는다.
        """
        from kcity_session_policy_v2 import Inputs, Phase, step
        import math

        now = time.monotonic()
        data = self.data
        ego = data.get('ego')
        gear = data.get('gear')
        gate = data.get('gate')
        operation = data.get('operation')
        candidate = data.get('candidate')

        stationary = False
        if ego is not None and self.fresh('ego', 0.5):
            try:
                vel = ego.velocity
                v = (float(vel.x), float(vel.y), float(vel.z))
                stationary = (all(math.isfinite(z) for z in v)
                              and math.sqrt(sum(z*z for z in v))*3.6 < 0.1)
            except (AttributeError, TypeError, ValueError):
                stationary = False

        # NOT VERIFIED: 이 항목들은 실측 검증·수동 승인·절차 구현 전까진 False.
        evidence = Inputs(
            simulated_environment_verified=False,
            operator_ack=False,
            stationary=stationary,
            gear_drive=(gear is not None and self.fresh('gear', 1.0)
                        and getattr(gear, 'report', None) == 2),
            gate_paused=(gate is not None and bool(getattr(gate, 'data', True))),
            operation_stopped=(operation is not None
                               and getattr(operation, 'mode', None) == 1),
            gate_fresh=self.fresh('gate', 2.0),
            operation_fresh=self.fresh('operation', 2.0),
            stop_requested=self.stop_requested,
            stop_fresh=(self.stop_at is not None
                        and 0 <= now - self.stop_at < 0.6),
            stop_latched=self.stop_latched,
            watchdog_alive_fresh=self.watchdog_ok(),
            guard_alive_fresh=self.independent_guard_alive(now),
            candidate_fresh_valid=(candidate is not None
                                   and self.fresh('candidate', 0.5)),
            exclusive_writer_verified=False,
            brake_fallback_verified=False,
            ctrl_publishers=self.count_publishers('/ctrl_cmd'),
            session_id_verified=False,
        )
        return evidence

    # KCITY_SESSION_EVENTS_V4
    def session_policy_transition(self, event):
        """No actuator, latch release, or authority change. Policy bookkeeping only."""
        from kcity_session_policy_v2 import Phase, step
        if event not in (
            'TICK', 'PREPARE', 'REQUEST_HANDOFF', 'CONFIRM_HANDOFF',
            'CANCEL', 'ABORT', 'MANUAL_RESET'
        ):
            raise ValueError('UNRECOGNIZED_SESSION_EVENT')
        try:
            decision = step(self.session_phase, event, self.session_policy_evidence())
        except Exception as exc:
            self.session_phase = Phase.FAULT_LATCHED
            self.session_last_reason = 'EVIDENCE_EXCEPTION_' + type(exc).__name__
            self.session_last_event = event
            self.get_logger().error('V4 session evidence failure: %s' % exc)
            return None
        self.session_phase = decision.phase
        self.session_last_reason = decision.reason
        self.session_last_event = event
        if decision.phase is Phase.READY_TO_HANDOFF and event == 'REQUEST_HANDOFF':
            self.session_handoff_since = time.monotonic()
        elif decision.phase is not Phase.READY_TO_HANDOFF:
            self.session_handoff_since = None
        return decision

    def session_policy_can_drive(self):
        # Guard Relay's existing drive-only final check.
        # No authority is conferred by a theoretical policy result.
        decision = self.session_policy_transition('TICK')
        return bool(
            decision is not None
            and decision.live_drive_eligible
            and self.output_enabled
            and self.control_owned
            and self.ctrl_pub is not None
            and self.authority_approved
            and self.independent_brake_verified
            and self.stop_interlock_ok()
            and self.watchdog_ok()
        )

    def session_event_service_callback(self, event):
        # The Trigger service is only a REQUEST, not verified operator identity.
        # operator_ack and independent brake proof remain FALSE in evidence.
        from kcity_session_policy_v2 import Phase
        expected = {
            'PREPARE': Phase.PREPARED,
            'REQUEST_HANDOFF': Phase.READY_TO_HANDOFF,
            'CONFIRM_HANDOFF': Phase.SIM_ACTIVE,
            'CANCEL': Phase.BLOCKED,
            'ABORT': Phase.FAULT_LATCHED,
            'MANUAL_RESET': Phase.BLOCKED,
        }
        def callback(request, response):
            decision = self.session_policy_transition(event)
            response.success = bool(
                decision is not None and decision.phase is expected[event]
                and (event != 'REQUEST_HANDOFF'
                     or decision.release_request_eligible)
                and (event != 'CONFIRM_HANDOFF'
                     or decision.live_drive_eligible)
            )
            response.message = (
                'NO_ACTUATION | event=' + event +
                ' | phase=' + self.session_phase.value +
                ' | reason=' + self.session_last_reason +
                ' | output_enabled=' + str(self.output_enabled)
            )
            return response
        return callback

    def session_status_service_callback(self, request, response):
        response.success = True
        response.message = (
            'READ_ONLY | phase=' + self.session_phase.value +
            ' | event=' + self.session_last_event +
            ' | reason=' + self.session_last_reason +
            ' | output_enabled=' + str(self.output_enabled)
        )
        return response

    # KCITY_HANDOFF_REQUIREMENTS_V5
    def session_handoff_requirements_callback(self, request, response):
        """Report missing V2 proofs, never change session/stop/output state."""
        from kcity_session_policy_v2 import prepare_ok, handoff_ok
        try:
            x = self.session_policy_evidence()
            prep_require_true = (
                'simulated_environment_verified', 'operator_ack',
                'stationary', 'gear_drive', 'gate_paused',
                'operation_stopped', 'gate_fresh', 'operation_fresh',
                'stop_requested', 'stop_fresh', 'stop_latched',
                'watchdog_alive_fresh', 'guard_alive_fresh',
                'exclusive_writer_verified', 'brake_fallback_verified',
                'session_id_verified',
            )
            handoff_require_true = (
                'simulated_environment_verified', 'operator_ack',
                'stationary', 'gear_drive', 'gate_fresh', 'operation_fresh',
                'stop_fresh', 'watchdog_alive_fresh', 'guard_alive_fresh',
                'candidate_fresh_valid', 'exclusive_writer_verified',
                'brake_fallback_verified', 'session_id_verified',
            )
            prep_missing = [n for n in prep_require_true if not getattr(x, n)]
            if x.ctrl_publishers != 0:
                prep_missing.append('ctrl_publishers_must_be_0')

            handoff_missing = [n for n in handoff_require_true if not getattr(x, n)]
            for n in ('gate_paused', 'operation_stopped',
                      'stop_requested', 'stop_latched'):
                if getattr(x, n):
                    handoff_missing.append(n + '_must_be_false')
            if x.ctrl_publishers != 1:
                handoff_missing.append('ctrl_publishers_must_be_1')

            # Cross-check against the V2 authoritative predicates.
            prep_ok = prepare_ok(x)
            handoff_ready = handoff_ok(x)
            if prep_ok != (len(prep_missing) == 0):
                raise RuntimeError('PREPARE_POLICY_MISMATCH')
            if handoff_ready != (len(handoff_missing) == 0):
                raise RuntimeError('HANDOFF_POLICY_MISMATCH')

            response.success = False  # Even all proofs never authorize via this service.
            response.message = (
                'READ_ONLY_NOT_AUTHORIZATION'
                + ' | phase=' + self.session_phase.value
                + ' | prepare_ready=' + str(prep_ok)
                + ' | handoff_ready=' + str(handoff_ready)
                + ' | prepare_missing=' + ','.join(prep_missing or ['NONE'])
                + ' | handoff_missing=' + ','.join(handoff_missing or ['NONE'])
                + ' | output_enabled=' + str(self.output_enabled)
            )
            return response
        except Exception as exc:
            response.success = False
            response.message = 'READ_ONLY_ERROR_DENIED | ' + type(exc).__name__
            return response

    def publish_session_status(self):
        from kcity_session_policy_v2 import Phase
        # Keep policy state monitored independently of drive output timing.
        if (
            self.session_phase is Phase.READY_TO_HANDOFF
            and self.session_handoff_since is not None
            and time.monotonic() - self.session_handoff_since > 3.0
        ):
            self.session_policy_transition('ABORT')
            self.session_last_reason = 'HANDOFF_TIMEOUT_ABORT'
        else:
            self.session_policy_transition('TICK')
        msg = String()
        msg.data = (
            'phase=' + self.session_phase.value +
            ' | event=' + self.session_last_event +
            ' | reason=' + self.session_last_reason +
            ' | output=' + ('ON' if self.output_enabled else 'OFF') +
            ' | stop_latched=' + str(self.stop_latched) +
            ' | control_owned=' + str(self.control_owned) +
            ' | lease_held=' + str(
                self.output_lock_fd is not None
                and getattr(
                    getattr(self, '_shared_output_lease', None),
                    'owned', False
                )
            ) +
            ' | ctrl_publishers=' + str(
                self.count_publishers('/ctrl_cmd')
            )
        )
        self.session_status_pub.publish(msg)


    def relay_tick(self):
        # 출력과 제어권이 모두 승인되지 않으면
        # 아무 명령도 발행하지 않는다.
        if not (
            self.output_enabled
            and self.control_owned
            and self.ctrl_pub is not None
        ):
            return

        # 잠금 획득 실패 시 실제 명령 발행 금지
        if not self.ensure_output_lease():
            return

        # 독립 정지 요청을 최우선 차단 조건으로 적용.
        # 기존 실제 출력은 여전히 비활성화 상태.
        if not self.stop_interlock_ok():
            self.send_brake()
            return

        # Watchdog이 없거나 비정상이면 주행 차단
        if not self.watchdog_ok():
            self.send_brake()
            return

        reason = self.check()

        # 통신 장애나 안전 조건 위반 시
        # 이미 주행한 이력이 있을 경우 제동 반복
        if reason != 'READY':
            self.send_brake()
            return

        # 다른 발행자가 있으면 구동 명령 차단
        if self.count_publishers('/ctrl_cmd') != 1:
            self.send_brake()
            return

        candidate = self.data['candidate']

        # 최종 명령 선택기를 통과한 명령만 사용
        # 현재 실제 출력은 계속 OFF
        selected, decision = select_command(
            candidate,
            stop_requested=not self.stop_interlock_ok(),
            watchdog_ok=self.watchdog_ok(),
            guard_ready=(reason == 'READY'),
            authority_approved=(
                self.authority_approved
                and self.independent_brake_verified
            ),
            candidate_fresh=self.fresh('candidate', 0.5),
            exclusive_owner=(
                self.control_owned
                and self.count_publishers('/ctrl_cmd') == 1
            )
        )

        # 검증되지 않은 명령은 절대 전달하지 않음
        if decision != 'VALID_CANDIDATE':
            self.send_brake()
            return

        # 최종 명령 발행 직전 소유권과
        # 독립 정지 조건을 재확인
        if (
            not self.output_enabled
            or not self.control_owned
            or self.ctrl_pub is None
            or self.output_lock_fd is None
            or self.count_publishers('/ctrl_cmd') != 1
            or not self.stop_interlock_ok()
            or not self.watchdog_ok()
        ):
            self.send_brake()
            return

        # Drive output requires explicit V2 live permission.
        if not self.session_policy_can_drive():
            self.send_brake()
            return

        self.ctrl_pub.publish(selected)

        if (
            selected.longl_cmd_type == 2
            and selected.velocity > 0.0
        ):
            self.drive_latched = True


def main():
    rclpy.init()
    node = MoraiGuardRelay()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node.ctrl_pub is not None:
                node.destroy_publisher(node.ctrl_pub)
                node.ctrl_pub = None
        finally:
            try:
                lease = getattr(node, '_shared_output_lease', None)
                if lease is not None:
                    lease.release()
                    node._shared_output_lease = None
                    node.output_lock_fd = None
            finally:
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()


if __name__ == '__main__':
    main()
