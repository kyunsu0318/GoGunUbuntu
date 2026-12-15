from pathlib import Path

STATE = Path.home() / 'morai_ws/state'
SESSION = STATE / 'kcity_live_drive_session.json'
LATCH = STATE / 'kcity_independent_stop_latch_v1.json'

def evaluate(stop_requested, ctrl_publishers, gate_paused,
             operation_stop, session_approved,
             independent_brake_verified):
    blockers = []

    if stop_requested:
        blockers.append('STOP_REQUEST_ACTIVE')
    if ctrl_publishers != 0:
        blockers.append('CTRL_WRITER_PRESENT')
    if not gate_paused:
        blockers.append('GATE_NOT_PAUSED')
    if not operation_stop:
        blockers.append('OPERATION_NOT_STOP')
    if not session_approved:
        blockers.append('SESSION_NOT_APPROVED')
    if not independent_brake_verified:
        blockers.append('INDEPENDENT_BRAKE_NOT_VERIFIED')
    if SESSION.exists():
        blockers.append('SESSION_STATE_PRESENT_REVIEW_REQUIRED')
    if LATCH.exists():
        blockers.append('FAULT_LATCH_PRESENT')

    return blockers

if __name__ == '__main__':
    blockers = evaluate(
        stop_requested=True,
        ctrl_publishers=0,
        gate_paused=True,
        operation_stop=True,
        session_approved=False,
        independent_brake_verified=False,
    )

    print(
        'HANDOVER_READINESS:',
        'BLOCKED' if blockers else 'READY'
    )
    for b in blockers:
        print('-', b)
    print('ACTUATOR_OUTPUT: OFF')
