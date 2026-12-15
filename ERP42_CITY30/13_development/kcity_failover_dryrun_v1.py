#!/usr/bin/env python3
from kcity_safe_brake_contract_v1 import make_safe_brake

FAULTS = [
    "MRM_FAULT",
    "WATCHDOG_FAULT",
    "RELAY_FAULT",
    "GATE_FAULT",
    "OPERATION_FAULT",
    "VEHICLE_FAULT",
    "CANDIDATE_FAULT",
    "OWNER_FAULT",
]


class FailoverDryRun:
    def __init__(self):
        self.latched = True
        self.drive_history = False

    def inject_test_drive_history(self):
        # 오직 가상 시험용. 실제 주행 명령 없음.
        self.drive_history = True
        self.latched = False

    def evaluate(self, faults, approve=False,
                 stopped_confirmed=False):
        if faults:
            self.latched = True

        elif approve and stopped_confirmed:
            self.latched = False
            self.drive_history = False

        if self.latched:
            if self.drive_history:
                return "BRAKE_REQUEST_DRYRUN"
            return "BLOCK_NO_OUTPUT"

        return "READY_DRYRUN"


def main():
    count = 0

    def verify(name, condition):
        nonlocal count
        assert condition, name
        count += 1
        print(f"PASS {count:02d}: {name}")

    initial = FailoverDryRun()
    verify(
        "초기 잠금",
        initial.evaluate([]) == "BLOCK_NO_OUTPUT"
    )

    for fault in FAULTS:
        arb = FailoverDryRun()
        arb.inject_test_drive_history()

        verify(
            fault + " 제동 요청",
            arb.evaluate([fault])
            == "BRAKE_REQUEST_DRYRUN"
        )

        verify(
            fault + " 복구 후 잠금",
            arb.evaluate([])
            == "BRAKE_REQUEST_DRYRUN"
        )

    arb = FailoverDryRun()
    arb.inject_test_drive_history()
    arb.evaluate(["WATCHDOG_FAULT"])

    verify(
        "정지 미확인 시 재승인 차단",
        arb.evaluate([], approve=True)
        == "BRAKE_REQUEST_DRYRUN"
    )

    verify(
        "가상 정지 확인과 명시적 재승인",
        arb.evaluate(
            [], approve=True, stopped_confirmed=True
        ) == "READY_DRYRUN"
    )

    brake = make_safe_brake()

    verify(
        "제동 명령 값 검증",
        brake.longl_cmd_type == 1
        and brake.brake == 1.0
        and brake.accel == 0.0
        and brake.velocity == 0.0
    )

    print(f"FAILOVER_DRYRUN: {count}/{count} PASS")
    print("BRAKE REQUEST: SIMULATION ONLY")
    print("ROS PUBLISHER: NOT CREATED")
    print("ACTUATOR: OUTPUT OFF")


if __name__ == "__main__":
    main()
