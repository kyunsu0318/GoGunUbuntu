from dataclasses import dataclass

@dataclass(frozen=True)
class Evidence:
    stop_requested: bool
    session_approved: bool
    independent_brake_verified: bool
    exclusive_writer_verified: bool
    gate_ready: bool
    operation_ready: bool

def evaluate(e: Evidence):
    blockers = []
    if e.stop_requested:
        blockers.append('STOP_REQUEST_ACTIVE')
    if not e.session_approved:
        blockers.append('SESSION_NOT_APPROVED')
    if not e.independent_brake_verified:
        blockers.append('INDEPENDENT_BRAKE_NOT_VERIFIED')
    if not e.exclusive_writer_verified:
        blockers.append('EXCLUSIVE_WRITER_NOT_VERIFIED')
    if not e.gate_ready:
        blockers.append('GATE_NOT_READY')
    if not e.operation_ready:
        blockers.append('OPERATION_NOT_READY')
    return blockers

def run():
    base = Evidence(True, False, False, False, False, False)
    assert len(evaluate(base)) == 6
    print('PASS: UNAUTHORIZED_SESSION_BLOCKED')

    ready = Evidence(False, True, True, True, True, True)
    assert evaluate(ready) == []
    print('PASS: COMPLETE_EVIDENCE_POLICY')

    for field in Evidence.__dataclass_fields__:
        values = ready.__dict__.copy()
        values[field] = (
            True if field == 'stop_requested' else False
        )
        assert evaluate(Evidence(**values)), field
        print('PASS: BLOCK_ON_' + field.upper())

    print('HANDOVER_POLICY_V2_OFFLINE: PASS')
    print('LIVE_AUTHORITY: NOT GRANTED')
    print('MORAI_OUTPUT: OFF')

if __name__ == '__main__':
    run()
