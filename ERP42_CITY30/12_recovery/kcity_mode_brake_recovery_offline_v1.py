#!/usr/bin/env python3
"""Isolated mode/brake/recovery test. No live transport."""
from dataclasses import dataclass

KEYBOARD = 1
AUTO = 3


@dataclass
class Result:
    brake_accepted: bool = False
    restored: bool = False
    blocked: bool = True
    error: str = ""


class FakeMorai:
    def __init__(self, reject_auto=False,
                 reject_brake=False, reject_restore=False):
        self.mode = KEYBOARD
        self.reject_auto = reject_auto
        self.reject_brake = reject_brake
        self.reject_restore = reject_restore
        self.events = []
        self.throttle_commands = 0

    def set_mode(self, target):
        self.events.append(f"SET_MODE_{target}")
        if target == AUTO and self.reject_auto:
            return False
        if target == KEYBOARD and self.reject_restore:
            return False
        self.mode = target
        return True

    def brake(self, value, throttle):
        self.events.append("BRAKE_REQUEST")
        assert self.mode == AUTO
        assert value == 1.0
        assert throttle == 0.0
        return not self.reject_brake


def run_trial(vehicle):
    result = Result()

    try:
        if vehicle.mode != KEYBOARD:
            result.error = "INVALID_INITIAL_MODE"
            return result

        if not vehicle.set_mode(AUTO):
            result.error = "AUTO_TRANSITION_REJECTED"
            return result

        if vehicle.mode != AUTO:
            result.error = "AUTO_NOT_CONFIRMED"
            return result

        if not vehicle.brake(value=1.0, throttle=0.0):
            result.error = "BRAKE_REJECTED"
            return result

        result.brake_accepted = True

    finally:
        # 성공과 실패 모두 Keyboard 복귀 시도
        if vehicle.mode != KEYBOARD:
            vehicle.set_mode(KEYBOARD)

        result.restored = vehicle.mode == KEYBOARD

        if not result.restored:
            result.error = "KEYBOARD_RECOVERY_FAILED"

        # 주행 재승인 기능은 없음
        result.blocked = True

    return result


def test_case(name, vehicle, expected_error):
    r = run_trial(vehicle)

    assert r.error == expected_error, (name, r)
    assert r.blocked
    assert vehicle.throttle_commands == 0

    if expected_error != "KEYBOARD_RECOVERY_FAILED":
        assert r.restored
        assert vehicle.mode == KEYBOARD
    else:
        assert not r.restored
        assert vehicle.mode == AUTO

    print(f"{name}: PASS")
    print("  EVENTS:", ",".join(vehicle.events))
    print("  BLOCKED:", r.blocked)
    print("  ERROR:", r.error or "NONE")


def main():
    test_case(
        "NORMAL_BRAKE_AND_RECOVERY",
        FakeMorai(),
        "",
    )
    test_case(
        "AUTO_TRANSITION_REJECTED",
        FakeMorai(reject_auto=True),
        "AUTO_TRANSITION_REJECTED",
    )
    test_case(
        "BRAKE_REJECTED_RECOVERY",
        FakeMorai(reject_brake=True),
        "BRAKE_REJECTED",
    )
    test_case(
        "RESTORE_FAILED_BLOCKED",
        FakeMorai(reject_restore=True),
        "KEYBOARD_RECOVERY_FAILED",
    )

    print("MODE_BRAKE_RECOVERY_OFFLINE: PASS")
    print("SIMULATED_TRANSPORT_ONLY: YES")
    print("ACTUAL_BRAKE_VERIFIED: NO")
    print("LIVE_MORAI_CONNECTED: NO")
    print("VEHICLE_COMMAND_SENT: NO")


if __name__ == "__main__":
    main()
