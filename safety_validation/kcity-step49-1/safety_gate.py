from dataclasses import dataclass, field, replace
import math
import sys
import unittest

sys.path.insert(0, "/tmp/kcity-step48-2.40EXJGRZ")

from morai_converter import Control, Limits, Mode, convert_at


@dataclass(frozen=True)
class Decision:
    status: str
    reason: str
    control: str = field(
        default="CONTROL_BLOCKED", init=False
    )
    driving_permitted: bool = field(
        default=False, init=False
    )


def evaluate(control, limits, mode, *,
             reference_wall_ns, live=False):

    if live is not False:
        return Decision(
            "REJECTED", "LIVE_REQUEST_BLOCKED"
        )

    if type(control) is not Control or type(limits) is not Limits:
        return Decision(
            "REJECTED", "INVALID_INPUT_TYPE"
        )

    try:
        convert_at(
            control,
            limits,
            mode,
            reference_wall_ns=reference_wall_ns,
            live=False
        )

    except (ValueError, TypeError, OverflowError,
            PermissionError) as exc:
        return Decision("REJECTED", str(exc))

    return Decision("OFFLINE_VALID", "PREVIEW_ONLY")


class GateTests(unittest.TestCase):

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

    def check(self, expected, cmd=None, **kwargs):

        options = dict(
            reference_wall_ns=self.t + 3_000_000
        )
        options.update(kwargs)

        mode = options.pop("mode", Mode.VELOCITY)

        d = evaluate(
            self.cmd if cmd is None else cmd,
            self.limits,
            mode,
            **options
        )

        self.assertEqual(d.status, expected)
        self.assertEqual(d.control, "CONTROL_BLOCKED")
        self.assertIs(d.driving_permitted, False)

    def test_valid_offline(self):
        self.check("OFFLINE_VALID")

    def test_live_block(self):
        self.check("REJECTED", live=True)

    def test_age_boundary(self):
        self.check(
            "OFFLINE_VALID",
            reference_wall_ns=self.t + 750_000_000
        )
        self.check(
            "REJECTED",
            reference_wall_ns=self.t + 750_000_001
        )

    def test_future(self):
        self.check(
            "REJECTED",
            reference_wall_ns=self.t + 1_000_000
        )

    def test_nonfinite(self):
        self.check(
            "REJECTED",
            replace(self.cmd, steering_rad=math.nan)
        )

    def test_speed_and_steering(self):
        for cmd in (
            replace(self.cmd, velocity_mps=-0.1),
            replace(self.cmd, velocity_mps=4.18),
            replace(
                self.cmd,
                steering_rad=math.radians(36.26)
            )
        ):
            self.check("REJECTED", cmd)

    def test_invalid_mode(self):
        self.check("REJECTED", mode=1)

    def test_undefined_acceleration(self):
        self.check("REJECTED", mode=Mode.ACCELERATION)


if __name__ == "__main__":
    unittest.main(verbosity=2)
