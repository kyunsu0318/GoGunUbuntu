#!/usr/bin/env python3
import time
import math
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, DurabilityPolicy,
    qos_profile_sensor_data
)
from std_msgs.msg import String, UInt64
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus
from tier4_control_msgs.msg import IsPaused
from autoware_adapi_v1_msgs.msg import (
    MrmState, OperationModeState
)
from autoware_vehicle_msgs.msg import (
    GearReport, ControlModeReport
)
from kcity_arbiter_dryrun_v1 import State, ArbiterDryRun


class ArbiterV2(Node):
    def __init__(self):
        super().__init__('kcity_arbiter_dryrun_v2')

        self.data = {}
        self.subs = []
        self.last_seq = None
        self.seq_at = None
        self.policy = ArbiterDryRun()

        stored = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        topics = [
            ('mrm', MrmState,
             '/system/fail_safe/mrm_state', 10),
            ('wd', String,
             '/morai/watchdog/status', 10),
            ('relay', UInt64,
             '/morai/guard_relay/heartbeat', 10),
            ('gate', IsPaused,
             '/control/vehicle_cmd_gate/is_paused', stored),
            ('op', OperationModeState,
             '/system/operation_mode/state', stored),
            ('ego', EgoVehicleStatus,
             '/ego_vehicle_status', qos_profile_sensor_data),
            ('gear', GearReport,
             '/vehicle/status/gear_status', 10),
            ('v5', ControlModeReport,
             '/vehicle/status/control_mode', 10),
            ('candidate', CtrlCmd,
             '/morai/v5/candidate_ctrl_cmd', 10),
            ('supervisor', String,
             '/morai/supervisor/diagnostic', 10),
        ]

        for key, typ, topic, qos in topics:
            self.subs.append(self.create_subscription(
                typ, topic,
                lambda msg, k=key: self.receive(k, msg),
                qos
            ))

    def receive(self, key, msg):
        now = time.monotonic()
        self.data[key] = (msg, now)

        if key == 'relay':
            if self.last_seq is not None:
                if msg.data > self.last_seq:
                    self.seq_at = now
                else:
                    self.seq_at = None
            self.last_seq = msg.data

    def get(self, key):
        return self.data[key][0] if key in self.data else None

    def fresh(self, key, limit):
        return (
            key in self.data
            and time.monotonic() - self.data[key][1] < limit
        )

    def stamp_ok(self, msg):
        if msg is None:
            return False
        stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        age = time.time() - stamp
        return math.isfinite(age) and 0 <= age < 2.0

    def finite(self, values):
        try:
            return all(math.isfinite(float(v)) for v in values)
        except (ValueError, TypeError, OverflowError):
            return False

    def candidate_ok(self):
        c = self.get('candidate')
        if c is None or not self.fresh('candidate', 0.5):
            return False

        values = [
            c.velocity, c.accel, c.brake,
            c.front_steer, c.rear_steer, c.acceleration
        ]
        if not self.finite(values):
            return False

        if not (
            0 <= c.velocity <= 1.0
            and 0 <= c.accel <= 1.0
            and 0 <= c.brake <= 1.0
            and abs(c.front_steer) <= 1.0
            and abs(c.rear_steer) <= 1.0
        ):
            return False

        brake_cmd = (
            c.longl_cmd_type == 1
            and c.velocity == 0
            and c.accel == 0
            and c.brake > 0
        )
        drive_cmd = (
            c.longl_cmd_type == 2
            and c.velocity > 0
            and c.brake == 0
        )
        return brake_cmd or drive_cmd

    def vehicle_ok(self):
        e = self.get('ego')
        g = self.get('gear')
        v = self.get('v5')

        if e is None or g is None or v is None:
            return False

        velocity = [e.velocity.x, e.velocity.y, e.velocity.z]
        if not self.finite(velocity):
            return False

        speed = math.sqrt(sum(x*x for x in velocity))*3.6

        return (
            self.fresh('ego', 0.5)
            and self.fresh('gear', 1.0)
            and self.fresh('v5', 0.7)
            and g.report == GearReport.DRIVE
            and v.mode == ControlModeReport.AUTONOMOUS
            and speed <= 1.5
        )

    def evaluate(self):
        m = self.get('mrm')
        w = self.get('wd')
        gate = self.get('gate')
        op = self.get('op')
        sup = self.get('supervisor')

        checks = {
            'mrm_ok': (
                self.fresh('mrm', 1.0)
                and m.state == MrmState.NORMAL
                and m.behavior == MrmState.NONE
                and self.count_publishers(
                    '/system/fail_safe/mrm_state') == 1
            ),
            'watchdog_ok': (
                self.fresh('wd', 0.6)
                and w.data == 'ALIVE'
                and self.count_publishers(
                    '/morai/watchdog/status') == 1
            ),
            'relay_ok': (
                self.fresh('relay', 0.6)
                and self.seq_at is not None
                and time.monotonic() - self.seq_at < 0.5
                and self.count_publishers(
                    '/morai/guard_relay/heartbeat') == 1
            ),
            'gate_ok': (
                gate is not None
                and gate.data is False
                and self.stamp_ok(gate)
            ),
            'operation_ok': (
                op is not None
                and self.stamp_ok(op)
                and op.mode == 2
                and op.is_autoware_control_enabled
                and not op.is_in_transition
            ),
            'vehicle_ok': self.vehicle_ok(),
            'candidate_ok': self.candidate_ok(),
            'owner_ok': self.count_publishers('/ctrl_cmd') == 0,
        }

        supervisor_link = (
            self.fresh('supervisor', 1.5)
            and sup is not None
            and self.count_publishers(
                '/morai/supervisor/diagnostic') == 1
        )

        supervisor_safe_block = (
            supervisor_link
            and 'MONITOR_ONLY' in sup.data
            and 'OUTPUT_OFF' in sup.data
            and 'LATCHED=True' in sup.data
        )

        faults = [k for k, ok in checks.items() if not ok]

        if not supervisor_link:
            faults.append('SUPERVISOR_LINK_FAULT')
        elif not supervisor_safe_block:
            faults.append('SUPERVISOR_SAFE_BLOCK_UNCONFIRMED')
        else:
            faults.append('SUPERVISOR_LATCHED')

        # 재승인 기능 없음. 실제 제어 허가 절대 하지 않음.
        result = self.policy.decide(State(**checks))

        # Supervisor 상태를 포함해 항상 차단
        if faults:
            result = 'BLOCK'

        return result, faults, supervisor_link

    def run(self):
        print('===== K-CITY ARBITER V2 =====', flush=True)
        print('DRYRUN ONLY | ACTUATOR OFF', flush=True)

        end = time.monotonic() + 8.0
        last = None

        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.2)

            result, faults, sup_link = self.evaluate()
            snapshot = (result, tuple(faults), sup_link)

            if snapshot != last:
                print('POLICY:', result, flush=True)
                print('BLOCK_REASON:', ', '.join(faults),
                      flush=True)
                print('SUPERVISOR_LINK:', sup_link, flush=True)
                print('LATCHED:', self.policy.latched,
                      flush=True)
                last = snapshot

        print('===== FINAL RESULT =====')
        print('SUPERVISOR_RECEIVED:',
              'supervisor' in self.data)
        print('CTRL_PUBLISHERS:',
              self.count_publishers('/ctrl_cmd'))
        print('ACTUATOR: DISABLED')
        print('ARBITER_V2: COMPLETE')


def main():
    rclpy.init()
    node = ArbiterV2()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
