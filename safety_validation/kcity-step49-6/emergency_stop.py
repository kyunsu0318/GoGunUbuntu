import sys
import unittest

sys.path.insert(0, "/home/a/kcity-step49-5.meyTFsZv")

from sensor_health import check_sensors
from safety_gate import Decision


class EmergencyStop:

    def __init__(self):
        self._latched = False
        self._reason = None

    @property
    def latched(self):
        return self._latched

    def trigger(self, reason):

        if not self._latched:
            self._latched = True
            self._reason = reason

        return Decision(
            "REJECTED",
            "ESTOP_LATCHED:" + self._reason
        )

    def evaluate(self, command, watchdog, sensors, *,
                 manual_stop=False, live=False):

        if self._latched:
            return self.trigger(self._reason)

        if live is not False:
            return self.trigger("LIVE_REQUEST")

        if manual_stop is not False:
            return self.trigger("MANUAL_STOP")

        for name, result in (
            ("COMMAND", command),
            ("WATCHDOG", watchdog),
            ("SENSOR", sensors)
        ):
            if type(result) is not Decision:
                return self.trigger("INVALID_" + name)

            if (
                result.control != "CONTROL_BLOCKED"
                or result.driving_permitted is not False
                or result.status != "OFFLINE_VALID"
            ):
                return self.trigger(name + "_FAULT")

        return Decision(
            "OFFLINE_VALID",
            "ESTOP_CLEAR_PREVIEW_ONLY"
        )


class EmergencyStopTests(unittest.TestCase):

    def setUp(self):
        self.stop = EmergencyStop()
        self.good = Decision("OFFLINE_VALID", "OK")
        self.bad = Decision("REJECTED", "FAULT")

    def check(self, result, expected):
        self.assertEqual(result.status, expected)
        self.assertEqual(result.control, "CONTROL_BLOCKED")
        self.assertIs(result.driving_permitted, False)

    def evaluate(self, **kwargs):
        values = dict(
            command=self.good,
            watchdog=self.good,
            sensors=self.good
        )
        values.update(kwargs)
        return self.stop.evaluate(**values)

    def test_healthy(self):
        self.check(self.evaluate(), "OFFLINE_VALID")
        self.assertFalse(self.stop.latched)

    def test_command_fault(self):
        self.check(
            self.evaluate(command=self.bad), "REJECTED"
        )
        self.assertTrue(self.stop.latched)

    def test_watchdog_fault(self):
        self.check(
            self.evaluate(watchdog=self.bad), "REJECTED"
        )

    def test_sensor_fault(self):
        self.check(
            self.evaluate(sensors=self.bad), "REJECTED"
        )

    def test_manual_stop(self):
        self.check(
            self.evaluate(manual_stop=True), "REJECTED"
        )
        self.assertTrue(self.stop.latched)

    def test_live_request(self):
        self.check(
            self.evaluate(live=True), "REJECTED"
        )

    def test_no_auto_recovery(self):
        self.evaluate(sensors=self.bad)

        for _ in range(10):
            self.check(self.evaluate(), "REJECTED")

    def test_first_fault_preserved(self):
        first = self.evaluate(manual_stop=True)
        second = self.evaluate(sensors=self.bad)
        self.assertEqual(first.reason, second.reason)

    def test_invalid_input(self):
        self.check(
            self.evaluate(command=None), "REJECTED"
        )

    def test_invalid_manual_flag(self):
        self.check(
            self.evaluate(manual_stop=0), "REJECTED"
        )

    def test_no_reset_method(self):
        self.assertFalse(hasattr(self.stop, "reset"))

    def test_sensor_missing(self):
        result = check_sensors({}, 1_000_000_000)
        self.check(
            self.evaluate(sensors=result), "REJECTED"
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
