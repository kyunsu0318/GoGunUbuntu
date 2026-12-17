from dataclasses import replace
import sys
import unittest

sys.path.insert(0, "/home/a/kcity-step49-6.Ogzg779z")

from emergency_stop import EmergencyStop
from sensor_health import SensorSample, check_sensors, TIMEOUTS
from watchdog import Watchdog, TIMEOUT_NS
from motion_limits import check_motion
from safety_gate import Decision
from morai_converter import Control, Mode


class IntegratedGate:

    def __init__(self):
        self.watchdog = Watchdog()
        self.estop = EmergencyStop()
        self.last_command = None

    def receive(self, control, mode, samples, *,
                now_ns, reference_wall_ns,
                manual_stop=False, live=False):

        if self.estop.latched:
            return self.estop.trigger("ALREADY_LATCHED")

        if live is not False:
            return self.estop.trigger("LIVE_REQUEST")

        if manual_stop is not False:
            return self.estop.trigger("MANUAL_STOP")

        sensors = check_sensors(samples, now_ns)

        if sensors.status != "OFFLINE_VALID":
            return self.estop.trigger(sensors.reason)

        # Check previous timeout before refreshing.
        if self.last_command is not None:
            previous = self.watchdog.tick(now_ns)

            if previous.status != "OFFLINE_VALID":
                return self.estop.trigger(previous.reason)

        command = check_motion(
            control,
            mode,
            reference_wall_ns=reference_wall_ns
        )

        watchdog = self.watchdog.receive(
            control,
            mode,
            now_ns=now_ns,
            reference_wall_ns=reference_wall_ns
        )

        result = self.estop.evaluate(
            command, watchdog, sensors
        )

        if result.status == "OFFLINE_VALID":
            self.last_command = command

        return result

    def tick(self, now_ns, samples, *,
             manual_stop=False, live=False):

        if self.estop.latched:
            return self.estop.trigger("ALREADY_LATCHED")

        if live is not False:
            return self.estop.trigger("LIVE_REQUEST")

        if manual_stop is not False:
            return self.estop.trigger("MANUAL_STOP")

        return self.estop.evaluate(
            self.last_command,
            self.watchdog.tick(now_ns),
            check_sensors(samples, now_ns)
        )


class IntegrationTests(unittest.TestCase):

    def setUp(self):
        self.gate = IntegratedGate()
        self.t = 1_700_000_000_000_000_000

        self.cmd = Control(
            self.t,
            self.t + 1_000_000,
            self.t + 2_000_000,
            0., 0., 0., 0., 0.,
            True, True, True
        )

    def sensors(self, now):
        return {
            name: SensorSample(now, True)
            for name in TIMEOUTS
        }

    def receive(self, now=0, cmd=None, samples=None,
                **kwargs):

        if cmd is None:
            cmd = replace(
                self.cmd,
                stamp_ns=self.t + now,
                lateral_stamp_ns=self.t + now + 1_000_000,
                longitudinal_stamp_ns=self.t + now + 2_000_000
            )

        return self.gate.receive(
            cmd,
            Mode.VELOCITY,
            self.sensors(now) if samples is None else samples,
            now_ns=now,
            reference_wall_ns=self.t + now + 3_000_000,
            **kwargs
        )

    def check(self, result, expected):
        self.assertEqual(result.status, expected)
        self.assertEqual(result.control, "CONTROL_BLOCKED")
        self.assertIs(result.driving_permitted, False)

    def test_valid(self):
        self.check(self.receive(), "OFFLINE_VALID")

    def test_startup_block(self):
        self.check(
            self.gate.tick(0, self.sensors(0)),
            "REJECTED"
        )

    def test_continuous_commands(self):
        for i in range(100):
            self.check(
                self.receive(i * 100_000_000),
                "OFFLINE_VALID"
            )

    def test_speed_fault(self):
        cmd = replace(self.cmd, velocity_mps=2.0)
        self.check(self.receive(cmd=cmd), "REJECTED")

    def test_missing_sensor(self):
        self.check(self.receive(samples={}), "REJECTED")

    def test_stale_sensor(self):
        samples = self.sensors(1_000_000_000)
        samples["lidar"] = SensorSample(0, True)

        self.check(
            self.receive(1_000_000_000, samples=samples),
            "REJECTED"
        )

    def test_watchdog_timeout(self):
        self.receive()
        self.check(
            self.gate.tick(
                TIMEOUT_NS,
                self.sensors(TIMEOUT_NS)
            ),
            "REJECTED"
        )

    def test_late_command_cannot_bypass_timeout(self):
        self.receive()
        self.check(
            self.receive(TIMEOUT_NS),
            "REJECTED"
        )

    def test_duplicate_command(self):
        self.receive()
        self.check(
            self.receive(1_000_000, cmd=self.cmd),
            "REJECTED"
        )

    def test_clock_regression(self):
        self.receive(100)
        self.check(
            self.gate.tick(99, self.sensors(99)),
            "REJECTED"
        )

    def test_manual_stop(self):
        self.check(
            self.receive(manual_stop=True),
            "REJECTED"
        )

    def test_live_block(self):
        self.check(
            self.receive(live=True),
            "REJECTED"
        )

    def test_no_auto_recovery(self):
        self.receive(samples={})

        for i in range(1, 11):
            self.check(
                self.receive(i * 100_000_000),
                "REJECTED"
            )

        self.assertTrue(self.gate.estop.latched)

    def test_sensor_fault_during_tick(self):
        self.receive()

        self.check(
            self.gate.tick(100_000_000, {}),
            "REJECTED"
        )

    def test_healthy_tick(self):
        self.receive()

        self.check(
            self.gate.tick(
                100_000_000,
                self.sensors(100_000_000)
            ),
            "OFFLINE_VALID"
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
