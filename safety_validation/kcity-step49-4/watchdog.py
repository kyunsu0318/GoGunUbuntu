from dataclasses import replace
import sys
import unittest

sys.path.insert(0, "/home/a/kcity-step49-3.GFY6LVSZ")

from motion_limits import check_motion
from safety_gate import Decision
from morai_converter import Control, Mode

TIMEOUT_NS = 750_000_000


class Watchdog:

    def __init__(self):
        self.last_received = None
        self.last_clock = None
        self.last_stamps = None
        self.clock_fault = False

    def reject(self, reason):
        self.last_received = None
        return Decision("REJECTED", reason)

    def check_clock(self, now_ns):
        if self.clock_fault:
            return False

        if (
            type(now_ns) is not int
            or now_ns < 0
            or (
                self.last_clock is not None
                and now_ns < self.last_clock
            )
        ):
            self.clock_fault = True
            return False

        self.last_clock = now_ns
        return True

    def receive(self, control, mode, *,
                now_ns, reference_wall_ns, live=False):

        if not self.check_clock(now_ns):
            return self.reject("CLOCK_FAULT")

        result = check_motion(
            control,
            mode,
            reference_wall_ns=reference_wall_ns,
            live=live
        )

        if result.status != "OFFLINE_VALID":
            return self.reject(result.reason)

        stamps = (
            control.stamp_ns,
            control.lateral_stamp_ns,
            control.longitudinal_stamp_ns
        )

        if self.last_stamps is not None:
            if any(
                current <= previous
                for current, previous
                in zip(stamps, self.last_stamps)
            ):
                return self.reject("REPLAY_OR_OUT_OF_ORDER")

        self.last_stamps = stamps
        self.last_received = now_ns

        return Decision(
            "OFFLINE_VALID", "WATCHDOG_REFRESHED"
        )

    def tick(self, now_ns):

        if not self.check_clock(now_ns):
            return self.reject("CLOCK_FAULT")

        if self.last_received is None:
            return self.reject("NO_VALID_COMMAND")

        if now_ns - self.last_received >= TIMEOUT_NS:
            return self.reject("WATCHDOG_TIMEOUT")

        return Decision(
            "OFFLINE_VALID", "WATCHDOG_HEALTHY"
        )


class WatchdogTests(unittest.TestCase):

    def setUp(self):
        self.w = Watchdog()
        self.t = 1_700_000_000_000_000_000

        self.cmd = Control(
            self.t,
            self.t + 1_000_000,
            self.t + 2_000_000,
            0., 0., 0., 0., 0.,
            True, True, True
        )

    def check(self, result, expected):
        self.assertEqual(result.status, expected)
        self.assertEqual(result.control, "CONTROL_BLOCKED")
        self.assertIs(result.driving_permitted, False)

    def receive(self, cmd=None, now=0, live=False):

        command = self.cmd if cmd is None else cmd

        return self.w.receive(
            command,
            Mode.VELOCITY,
            now_ns=now,
            reference_wall_ns=command.stamp_ns + 3_000_000,
            live=live
        )

    def test_startup_blocked(self):
        self.check(self.w.tick(0), "REJECTED")

    def test_valid_command(self):
        self.check(self.receive(), "OFFLINE_VALID")

    def test_before_timeout(self):
        self.receive()
        self.check(
            self.w.tick(TIMEOUT_NS - 1),
            "OFFLINE_VALID"
        )

    def test_timeout_boundary(self):
        self.receive()
        self.check(
            self.w.tick(TIMEOUT_NS),
            "REJECTED"
        )

    def test_timeout_remains_blocked(self):
        self.receive()
        self.w.tick(TIMEOUT_NS)
        self.check(
            self.w.tick(TIMEOUT_NS + 1),
            "REJECTED"
        )

    def test_duplicate_command(self):
        self.receive()
        self.check(self.receive(now=1), "REJECTED")

    def test_invalid_command(self):
        self.receive()
        cmd = replace(self.cmd, velocity_mps=2.0)
        self.check(self.receive(cmd, now=1), "REJECTED")
        self.check(self.w.tick(2), "REJECTED")

    def test_clock_regression(self):
        self.receive(now=100)
        self.check(self.w.tick(99), "REJECTED")
        self.check(self.w.tick(101), "REJECTED")

    def test_invalid_clock(self):
        self.check(self.w.tick(True), "REJECTED")

    def test_live_request(self):
        self.check(self.receive(live=True), "REJECTED")

    def test_fresh_command_refresh(self):
        self.receive()

        cmd = replace(
            self.cmd,
            stamp_ns=self.t + 100_000_000,
            lateral_stamp_ns=self.t + 101_000_000,
            longitudinal_stamp_ns=self.t + 102_000_000
        )

        self.check(
            self.receive(cmd, now=100_000_000),
            "OFFLINE_VALID"
        )

        self.check(
            self.w.tick(TIMEOUT_NS),
            "OFFLINE_VALID"
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
