#!/usr/bin/env python3
from autoware_vehicle_msgs.msg import GearReport

GEAR_NAMES = {
    GearReport.PARK: 'PARK',
    GearReport.REVERSE: 'REVERSE',
    GearReport.NEUTRAL: 'NEUTRAL',
    GearReport.DRIVE: 'DRIVE',
}

def main():
    print('===== K-CITY GEAR COMMAND DRY-RUN =====')
    print('REAL_GEAR_OUTPUT: OFF')

    for code, name in GEAR_NAMES.items():
        print(f'{name}: Autoware code={code}')

    assert len(GEAR_NAMES) == 4
    assert GearReport.PARK != GearReport.DRIVE

    print('GEAR_MAPPING_PASS')

if __name__ == '__main__':
    main()
