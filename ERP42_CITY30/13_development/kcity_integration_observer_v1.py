#!/usr/bin/env python3
"""Optional short-lived integrated observer (no /ctrl_cmd publisher).

Requires ROS 2 Humble, sourced workspace, and original modules in ~/morai_ws/tools.
Does not change running Guard, V5, stop guard, MORAI, or Autoware.
"""
import argparse
import time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, String, UInt64
from morai_safety_guard import MoraiSafetyGuard
from kcity_actuator_core_v1 import valid_candidate
from kcity_output_contract_v1 import Snapshot, decide

class IntegrationObserver(MoraiSafetyGuard):
    def __init__(self):
        super().__init__()
        self.stop_request = True
        self.stop_at = None
        self.stop_received = False
        self.stop_latched = True  # No approved reset route exists.
        self.wd_status = None
        self.wd_at = None
        self.guard_sequence = None
        self.guard_seq_change_at = None
        self.guard_heartbeat_at = None
        self._extra_subs = []
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._extra_subs.append(self.create_subscription(
            Bool, '/morai/kcity/independent_stop_request',
            self.on_stop, durable))
        self._extra_subs.append(self.create_subscription(
            String, '/morai/watchdog/status', self.on_watchdog, 10))
        self._extra_subs.append(self.create_subscription(
            UInt64, '/morai/guard_relay/heartbeat', self.on_guard, 10))
        # IMPORTANT: no CtrlCmd publisher is ever created.

    def on_stop(self, m):
        self.stop_received = True
        self.stop_request = bool(m.data)
        self.stop_at = time.monotonic()
        if self.stop_request:
            self.stop_latched = True

    def on_watchdog(self, m):
        self.wd_status = str(m.data)
        self.wd_at = time.monotonic()

    def on_guard(self, m):
        now = time.monotonic()
        self.guard_heartbeat_at = now
        if self.guard_sequence != int(m.data):
            self.guard_sequence = int(m.data)
            self.guard_seq_change_at = now

    def snapshot(self):
        now = time.monotonic()
        fresh = lambda t, limit: t is not None and 0 <= now-t < limit
        candidate = self.data.get('candidate')
        operation = self.data.get('operation')
        gate = self.data.get('gate')
        active = (operation is not None and operation.mode == 2
                  and operation.is_autoware_control_enabled
                  and not operation.is_in_transition)
        return Snapshot(
            # Intentionally no way to flip this to True from this tool.
            live_authorized=False,
            simulator_only=False,
            exclusive_owner=False,
            ctrl_publishers=self.count_publishers('/ctrl_cmd'),
            stop_received=self.stop_received,
            stop_fresh=fresh(self.stop_at, 0.6),
            stop_requested=self.stop_request,
            stop_latched=self.stop_latched,
            watchdog_alive=(self.wd_status == 'ALIVE'
                            and self.count_publishers('/morai/watchdog/status') == 1),
            watchdog_fresh=fresh(self.wd_at, 0.6),
            guard_heartbeat_progressing=fresh(self.guard_seq_change_at, 0.6),
            guard_heartbeat_fresh=fresh(self.guard_heartbeat_at, 0.6),
            guard_check_ready=(self.check() == 'READY'),
            gate_unpaused_fresh=(gate is not None and gate.data is False
                                 and self.fresh('gate', 2.0)),
            operation_active_fresh=(active and self.fresh('operation', 2.0)),
            candidate_fresh=self.fresh('candidate', 0.5),
            candidate_valid=(candidate is not None
                             and valid_candidate(candidate)),
        )


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=5.0)
    args=parser.parse_args()
    if not 0 < args.seconds <= 30:
        parser.error('--seconds must be >0 and <=30')
    rclpy.init()
    node=None
    try:
        node=IntegrationObserver()
        end=time.monotonic()+args.seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        s=node.snapshot()
        d=decide(s)
        print('===== KCITY INTEGRATION V1 READ-ONLY =====',flush=True)
        print('SAFETY_GUARD:', node.check(),flush=True)
        print('CANDIDATE_RECEIVED:', 'candidate' in node.data,flush=True)
        print('CTRL_PUBLISHERS:',s.ctrl_publishers,flush=True)
        print('DECISION:',d.action,flush=True)
        print('BLOCKERS:', ','.join(d.blockers),flush=True)
        print('ROS_CTRL_PUBLISHERS_CREATED_BY_TEST: 0',flush=True)
        print('ACTUATION: DISABLED',flush=True)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':
    main()
