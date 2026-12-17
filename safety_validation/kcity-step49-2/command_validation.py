from dataclasses import replace
import math
import sys
import unittest

sys.path.insert(0, "/home/a/kcity-step49-1.ripNAhPd")

from safety_gate import Decision, evaluate
from morai_converter import Control, Limits, Mode

STAMP_FIELDS = (
    "stamp_ns",
    "lateral_stamp_ns",
    "longitudinal_stamp_ns"
)

NUMERIC_FIELDS = (
    "steering_rad",
    "steering_rate_rad_s",
    "velocity_mps",
    "acceleration_mps2",
    "jerk_mps3"
)

FLAG_FIELDS = (
    "steering_rate_defined",
    "acceleration_defined",
    "jerk_defined"
)


def validate(control, limits, mode, *,
             reference_wall_ns, live=False):

    if live is not False:
        return Decision("REJECTED", "LIVE_REQUEST_BLOCKED")

    if type(control) is not Control:
        return Decision("REJECTED", "INVALID_CONTROL_TYPE")

    if type(limits) is not Limits:
        return Decision("REJECTED", "INVALID_LIMITS_TYPE")

    if type(mode) is not Mode:
        return Decision("REJECTED", "INVALID_MODE")

    if type(reference_wall_ns) is not int or reference_wall_ns <= 0:
        return Decision("REJECTED", "INVALID_REFERENCE_TIME")

    for name in STAMP_FIELDS:
        value = getattr(control, name)

        if type(value) is not int or value <= 0:
            return Decision("REJECTED", "INVALID_STAMP:" + name)

    for name in NUMERIC_FIELDS:
        value = getattr(control, name)

        if type(value) not in (int, float):
            return Decision("REJECTED", "INVALID_NUMERIC:" + name)

        try:
            finite = math.isfinite(value)
        except OverflowError:
            finite = False

        if not finite:
            return Decision("REJECTED", "NONFINITE:" + name)

    for name in FLAG_FIELDS:
        if type(getattr(control, name)) is not bool:
            return Decision("REJECTED", "INVALID_FLAG:" + name)

    return evaluate(
        control,
        limits,
        mode,
        reference_wall_ns=reference_wall_ns,
        live=False
    )


class ValidationTests(unittest.TestCase):

    def setUp(self):
        self.t = 1_700_000_000_000_000_000

        self.cmd = Control(
            self.t,
            self.t + 1_000_000,
            self.t + 2_000_000,
            0., 0., 0., 0., 0.,
            False, False, False
        )

        self.limits = Limits(
            36.25, 1, 4.17, (-4., 2.)
        )

    def check(self, cmd, expected="REJECTED", **kwargs):

        options = dict(
            reference_wall_ns=self.t + 3_000_000
        )
        options.update(kwargs)

        mode = options.pop("mode", Mode.VELOCITY)
        limits = options.pop("limits", self.limits)

        result = validate(cmd, limits, mode, **options)

        self.assertEqual(result.status, expected)
        self.assertEqual(result.control, "CONTROL_BLOCKED")
        self.assertIs(result.driving_permitted, False)

    def test_valid_control(self):
        self.check(self.cmd, "OFFLINE_VALID")

    def test_invalid_object(self):
        for value in (None, {}, [], 1):
            self.check(value)

    def test_invalid_stamps(self):
        for name in STAMP_FIELDS:
            for value in (0, -1, True, 1.5, None, "123"):
                with self.subTest(name=name, value=value):
                    self.check(replace(self.cmd, **{name: value}))

    def test_invalid_numeric_types(self):
        for name in NUMERIC_FIELDS:
            for value in (True, False, None, "0.0", []):
                with self.subTest(name=name, value=value):
                    self.check(replace(self.cmd, **{name: value}))

    def test_nonfinite_values(self):
        for name in NUMERIC_FIELDS:
            for value in (math.nan, math.inf, -math.inf, 10**400):
                with self.subTest(name=name):
                    self.check(replace(self.cmd, **{name: value}))

    def test_invalid_flags(self):
        for name in FLAG_FIELDS:
            for value in (0, 1, None, "false"):
                self.check(replace(self.cmd, **{name: value}))

    def test_invalid_reference(self):
        for value in (0, -1, True, None, 1.5):
            self.check(self.cmd, reference_wall_ns=value)

    def test_invalid_mode(self):
        for value in (None, 1, 2, 3, "VELOCITY"):
            self.check(self.cmd, mode=value)

    def test_invalid_limits(self):
        self.check(self.cmd, limits=None)

    def test_live_block(self):
        for value in (True, 1, None, "false"):
            self.check(self.cmd, live=value)

    def test_valid_acceleration_mode(self):
        cmd = replace(
            self.cmd,
            acceleration_defined=True,
            acceleration_mps2=-1.0
        )
        self.check(
            cmd,
            "OFFLINE_VALID",
            mode=Mode.ACCELERATION
        )

    def test_stale_command(self):
        self.check(
            self.cmd,
            reference_wall_ns=self.t + 750_000_001
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
