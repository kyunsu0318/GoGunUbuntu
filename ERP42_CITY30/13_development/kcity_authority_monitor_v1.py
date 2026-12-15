#!/usr/bin/env python3
"""Read-only authority monitor. Never approves or actuates."""
import rclpy
import time
import math
from rclpy.node import Node
from std_msgs.msg import String
from tier4_control_msgs.msg import IsPaused
from autoware_adapi_v1_msgs.msg import OperationModeState
from autoware_vehicle_msgs.msg import GearReport
from morai_ros2_msgs.msg import EgoVehicleStatus, CtrlCmd
from autoware_adapi_v1_msgs.msg import MrmState
from kcity_drive_authority_policy_v1 import Snapshot, blockers

class AuthorityMonitor(Node):
    def __init__(self):
        super().__init__('kcity_authority_monitor_v1')
        self.gate_paused = True
        self.gate_seen = False
        self.op = None
        self.op_at = None
        self.gear = None
        self.gear_at = None
        self.ego_at = None
        self.ego_valid = False
        self.candidate_at = None
        self.candidate_valid = False
        self.watchdog_state = None
        self.watchdog_at = None
        self.mrm = None
        self.mrm_at = None

        self.create_subscription(
            IsPaused, '/control/vehicle_cmd_gate/is_paused',
            self.on_gate, 10
        )
        self.create_subscription(
            OperationModeState, '/api/operation_mode/state',
            self.on_op, 10
        )
        self.create_subscription(
            GearReport, '/vehicle/status/gear_status',
            self.on_gear, 10
        )
        self.create_subscription(
            String, "/morai/watchdog/status",
            self.on_watchdog, 10
        )
        self.create_subscription(
            MrmState, "/system/fail_safe/mrm_state",
            self.on_mrm, 10
        )
        self.create_subscription(
            EgoVehicleStatus, "/ego_vehicle_status",
            self.on_ego, 10
        )
        self.create_subscription(
            CtrlCmd, "/morai/v5/candidate_ctrl_cmd",
            self.on_candidate, 10
        )
        self.create_timer(2.0, self.report)

    def on_gate(self, msg):
        self.gate_paused = msg.data
        self.gate_seen = True

    def on_op(self, msg):
        self.op = msg
        self.op_at = time.monotonic()

    def on_gear(self, msg):
        self.gear = msg
        self.gear_at = time.monotonic()

    def on_watchdog(self, msg):
        self.watchdog_state = msg.data
        self.watchdog_at = time.monotonic()

    def on_mrm(self, msg):
        self.mrm = msg
        self.mrm_at = time.monotonic()

    def on_ego(self, msg):
        values = (
            msg.position.x, msg.position.y, msg.position.z,
            msg.velocity.x, msg.velocity.y, msg.velocity.z,
            msg.heading,
        )
        self.ego_valid = all(math.isfinite(v) for v in values)
        self.ego_at = time.monotonic()

    def on_candidate(self, msg):
        values = (
            msg.velocity, msg.acceleration,
            msg.accel, msg.brake,
            msg.front_steer, msg.rear_steer,
        )
        self.candidate_valid = (
            all(math.isfinite(v) for v in values)
            and 0.0 <= msg.accel <= 1.0
            and 0.0 <= msg.brake <= 1.0
        )
        self.candidate_at = time.monotonic()

    def report(self):
        now = time.monotonic()
        op = self.op
        op_fresh = (
            self.op_at is not None
            and now - self.op_at < 1.0
        )
        gear_fresh = (
            self.gear_at is not None
            and now - self.gear_at < 1.0
        )
        s = Snapshot(
            gate_paused=self.gate_paused,
            gate_live_confirmed=False,
            operation_mode=op.mode if op else 0,
            autoware_enabled=bool(
                op.is_autoware_control_enabled
            ) if op else False,
            operation_in_transition=bool(
                op.is_in_transition
            ) if op else True,
            operation_live_confirmed=op_fresh,
            watchdog_alive=(
                self.watchdog_state == "ALIVE"
                and self.watchdog_at is not None
                and time.monotonic() - self.watchdog_at < 0.6
            ),
            supervisor_clear=False,
            mrm_normal=(
                self.mrm is not None
                and self.mrm_at is not None
                and time.monotonic() - self.mrm_at < 1.0
                and self.mrm.state == MrmState.NORMAL
                and self.mrm.behavior == MrmState.NONE
            ),
            ego_fresh=(
                self.ego_at is not None
                and now - self.ego_at < 1.0
                and self.ego_valid
            ),
            gear_drive=bool(
                gear_fresh and self.gear
                and self.gear.report == GearReport.DRIVE
            ),
            candidate_fresh=(
                self.candidate_at is not None
                and now - self.candidate_at < 1.0
                and self.candidate_valid
            ),
            exclusive_owner=False,
            independent_brake_verified=False,
            fault_latched=True,
        )
        self.get_logger().info(
            'LIVE_AUTHORITY: DENIED | ' +
            ','.join(blockers(s))
        )

def main():
    rclpy.init()
    node = AuthorityMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
