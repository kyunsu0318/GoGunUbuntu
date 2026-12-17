from dataclasses import replace
import math
import sys
import unittest

sys.path.insert(0, "/home/a/kcity-step49-2.cbpH5XW4")

from command_validation import validate
from safety_gate import Decision
from morai_converter import Control, Limits, Mode

# Synthetic offline test profile only.
MAX_SPEED = 1.0
MAX_STEER = math.radians(10.0)
MIN_ACCEL = -1.0
MAX_ACCEL = 0.5
MAX_STEER_RATE = 0.5
MAX_JERK = 1.0

REFERENCE_LIMITS = Limits(
    36.25, 1, 4.17, (-4.0, 2.0)
)


def check_motion(control, mode, *,
                 reference_wall_ns, live=False):

    result = validate(
        control,
        REFERENCE_LIMITS,
        mode,
        reference_wall_ns=reference_wall_ns,
        live=live
    )

    if result.status != "OFFLINE_VALID":
        return result

    if not 0 <= control.velocity_mps <= MAX_SPEED:
        return Decision(
            "REJECTED", "LOW_SPEED_LIMIT"
        )

    if abs(control.steering_rad) > MAX_STEER:
        return Decision(
            "REJECTED", "STEERING_LIMIT"
        )

    if control.acceleration_defined:
        if not MIN_ACCEL <= control.acceleration_mps2 <= MAX_ACCEL:
            return Decision(
                "REJECTED", "ACCELERATION_LIMIT"
            )

    if control.steering_rate_defined:
        if abs(control.steering_rate_rad_s) > MAX_STEER_RATE:
            return Decision(
                "REJECTED", "STEERING_RATE_LIMIT"
            )

    if control.jerk_defined:
        if abs(control.jerk_mps3) > MAX_JERK:
            return Decision(
                "REJECTED", "JERK_LIMIT"
            )

    return Decision(
        "OFFLINE_VALID", "TEST_PROFILE_PREVIEW_ONLY"
    )


class MotionLimitTests(unittest.TestCase):

    def setUp(self):
        self.t = 1_700_000_000_000_000_000

        self.cmd = Control(
            self.t,
            self.t + 1_000_000,
            self.t + 2_000_000,
            0., 0., 0., 0., 0.,
            True, True, True
        )

    def check(self, expected, cmd=None, **kwargs):

        options = dict(
            reference_wall_ns=self.t + 3_000_000
        )
        options.update(kwargs)

        mode = options.pop("mode", Mode.VELOCITY)

        result = check_motion(
            self.cmd if cmd is None else cmd,
            mode,
            **options
        )

        self.assertEqual(result.status, expected)
        self.assertEqual(result.control, "CONTROL_BLOCKED")
        self.assertIs(result.driving_permitted, False)

    def test_zero_command(self):
        self.check("OFFLINE_VALID")

    def test_speed_boundary(self):
        self.check(
            "OFFLINE_VALID",
            replace(self.cmd, velocity_mps=1.0)
        )
        self.check(
            "REJECTED",
            replace(self.cmd, velocity_mps=1.001)
        )

    def test_reverse_block(self):
        self.check(
            "REJECTED",
            replace(self.cmd, velocity_mps=-0.01)
        )

    def test_steering_boundary(self):
        for angle in (-10.0, 10.0):
            self.check(
                "OFFLINE_VALID",
                replace(
                    self.cmd,
                    steering_rad=math.radians(angle)
                )
            )

        for angle in (-10.01, 10.01):
            self.check(
                "REJECTED",
                replace(
                    self.cmd,
                    steering_rad=math.radians(angle)
                )
            )

    def test_acceleration_boundary(self):
        for value in (-1.0, 0.5):
            self.check(
                "OFFLINE_VALID",
                replace(
                    self.cmd,
                    acceleration_mps2=value
                )
            )

        for value in (-1.01, 0.51):
            self.check(
                "REJECTED",
                replace(
                    self.cmd,
                    acceleration_mps2=value
                )
            )

    def test_steering_rate(self):
        for value in (-0.5, 0.5):
            self.check(
                "OFFLINE_VALID",
                replace(
                    self.cmd,
                    steering_rate_rad_s=value
                )
            )

        for value in (-0.51, 0.51):
            self.check(
                "REJECTED",
                replace(
                    self.cmd,
                    steering_rate_rad_s=value
                )
            )

    def test_jerk(self):
        for value in (-1.0, 1.0):
            self.check(
                "OFFLINE_VALID",
                replace(self.cmd, jerk_mps3=value)
            )

        for value in (-1.01, 1.01):
            self.check(
                "REJECTED",
                replace(self.cmd, jerk_mps3=value)
            )

    def test_acceleration_mode(self):
        self.check(
            "OFFLINE_VALID",
            replace(self.cmd, acceleration_mps2=-0.5),
            mode=Mode.ACCELERATION
        )

    def test_undefined_acceleration(self):
        self.check(
            "REJECTED",
            replace(self.cmd, acceleration_defined=False),
            mode=Mode.ACCELERATION
        )

    def test_nonfinite(self):
        self.check(
            "REJECTED",
            replace(self.cmd, velocity_mps=math.nan)
        )

    def test_stale(self):
        self.check(
            "REJECTED",
            reference_wall_ns=self.t + 750_000_001
        )

    def test_live_block(self):
        self.check("REJECTED", live=True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
