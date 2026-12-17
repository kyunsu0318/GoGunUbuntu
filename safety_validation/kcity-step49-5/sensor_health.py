from dataclasses import dataclass, replace
import sys
import unittest

sys.path.insert(0, "/home/a/kcity-step49-4.r7FPGeSC")

from watchdog import Watchdog
from safety_gate import Decision

# Offline test thresholds in nanoseconds.
TIMEOUTS = {
    "lidar": 500_000_000,
    "tf": 1_000_000_000,
    "ego": 500_000_000
}


@dataclass(frozen=True)
class SensorSample:
    received_ns: int
    valid: bool


def check_sensors(samples, now_ns):

    if type(now_ns) is not int or now_ns < 0:
        return Decision("REJECTED", "INVALID_CLOCK")

    if type(samples) is not dict:
        return Decision("REJECTED", "INVALID_SENSOR_DATA")

    for name, timeout in TIMEOUTS.items():

        sample = samples.get(name)

        if sample is None:
            return Decision(
                "REJECTED", "MISSING:" + name
            )

        if type(sample) is not SensorSample:
            return Decision(
                "REJECTED", "INVALID_SAMPLE:" + name
            )

        if sample.valid is not True:
            return Decision(
                "REJECTED", "INVALID_SENSOR:" + name
            )

        if (
            type(sample.received_ns) is not int
            or sample.received_ns < 0
            or sample.received_ns > now_ns
        ):
            return Decision(
                "REJECTED", "INVALID_TIME:" + name
            )

        if now_ns - sample.received_ns >= timeout:
            return Decision(
                "REJECTED", "SENSOR_TIMEOUT:" + name
            )

    return Decision(
        "OFFLINE_VALID", "SENSORS_HEALTHY"
    )


class SensorTests(unittest.TestCase):

    def setUp(self):
        self.now = 2_000_000_000
        self.samples = {
            name: SensorSample(self.now, True)
            for name in TIMEOUTS
        }

    def check(self, expected, samples=None, now=None):

        result = check_sensors(
            self.samples if samples is None else samples,
            self.now if now is None else now
        )

        self.assertEqual(result.status, expected)
        self.assertEqual(result.control, "CONTROL_BLOCKED")
        self.assertIs(result.driving_permitted, False)

    def test_all_healthy(self):
        self.check("OFFLINE_VALID")

    def test_missing_all(self):
        self.check("REJECTED", {})

    def test_missing_each_sensor(self):
        for name in TIMEOUTS:
            samples = self.samples.copy()
            del samples[name]
            self.check("REJECTED", samples)

    def test_invalid_sensor(self):
        for name in TIMEOUTS:
            samples = self.samples.copy()
            samples[name] = SensorSample(self.now, False)
            self.check("REJECTED", samples)

    def test_timeout_boundary(self):
        for name, timeout in TIMEOUTS.items():
            samples = self.samples.copy()
            samples[name] = SensorSample(
                self.now - timeout, True
            )
            self.check("REJECTED", samples)

    def test_before_timeout(self):
        for name, timeout in TIMEOUTS.items():
            samples = self.samples.copy()
            samples[name] = SensorSample(
                self.now - timeout + 1, True
            )
            self.check("OFFLINE_VALID", samples)

    def test_future_timestamp(self):
        samples = self.samples.copy()
        samples["tf"] = SensorSample(self.now + 1, True)
        self.check("REJECTED", samples)

    def test_invalid_timestamp(self):
        for value in (-1, True, None, 1.5):
            samples = self.samples.copy()
            samples["lidar"] = SensorSample(value, True)
            self.check("REJECTED", samples)

    def test_invalid_flag(self):
        samples = self.samples.copy()
        samples["ego"] = SensorSample(self.now, 1)
        self.check("REJECTED", samples)

    def test_invalid_clock(self):
        for value in (-1, True, 1.5):
            self.check("REJECTED", now=value)

    def test_invalid_sample(self):
        samples = self.samples.copy()
        samples["tf"] = {}
        self.check("REJECTED", samples)

    def test_invalid_container(self):
        self.check("REJECTED", [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
