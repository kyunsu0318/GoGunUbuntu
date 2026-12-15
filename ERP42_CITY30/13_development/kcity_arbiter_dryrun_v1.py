from dataclasses import dataclass, replace


@dataclass(frozen=True)
class State:
    mrm_ok: bool = True
    watchdog_ok: bool = True
    relay_ok: bool = True
    gate_ok: bool = True
    operation_ok: bool = True
    vehicle_ok: bool = True
    candidate_ok: bool = True
    owner_ok: bool = True


class ArbiterDryRun:
    def __init__(self):
        self.latched = True

    def decide(self, state, reauthorize=False):
        for name, ok in vars(state).items():
            if not ok:
                self.latched = True
                return "BLOCK"

        if self.latched:
            if not reauthorize:
                return "BLOCK"
            self.latched = False

        return "ALLOW_DRYRUN"


def run_tests():
    arb = ArbiterDryRun()
    good = State()
    passed = 0

    def test(name, state, expected, approve=False):
        nonlocal passed
        result = arb.decide(state, approve)
        assert result == expected, (
            f"{name}: {result} != {expected}"
        )
        passed += 1
        print(f"PASS {passed:02d}: {name}")

    allow = "ALLOW_DRYRUN"
    block = "BLOCK"

    test("초기 잠금", good, block)
    test("명시적 승인", good, allow, True)
    test("Watchdog 장애", replace(good, watchdog_ok=False), block)
    test("장애 복구 후 자동 재출발 차단", good, block)
    test("재승인 후 허가", good, allow, True)
    test("Relay 장애", replace(good, relay_ok=False), block)
    test("Gate PAUSED", replace(good, gate_ok=False), block)
    test("MRM 비정상", replace(good, mrm_ok=False), block)
    test("Operation 비정상", replace(good, operation_ok=False), block)
    test("차량 상태 비정상", replace(good, vehicle_ok=False), block)
    test("후보 명령 비정상", replace(good, candidate_ok=False), block)
    test("제어권 독점 실패", replace(good, owner_ok=False), block)

    print(f"DRYRUN: {passed}/12 PASS")
    print("ROS 발행자 생성 없음 /ctrl_cmd 출력 없음")


if __name__ == "__main__":
    run_tests()
