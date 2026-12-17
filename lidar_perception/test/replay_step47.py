#!/usr/bin/python3
# SPDX-License-Identifier: Apache-2.0
"""Replay the archived STEP 47-152 fixtures without starting ROS."""
import argparse
from collections import Counter
from pathlib import Path
import struct
import subprocess
from tempfile import TemporaryDirectory

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path, help='STEP 47-152 archive with with_box and without_box')
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    with TemporaryDirectory(prefix='kcity-step47-replay-') as directory:
        binary = Path(directory) / 'replay'
        subprocess.run([
            'g++', '-O2', '-std=c++17', '-I', str(here.parent / 'src'),
            str(here / 'replay_step47.cpp'), str(here.parent / 'src/perception.cpp'),
            '-o', str(binary),
        ], check=True)
        for case, count, expected in (('with_box', 62, (12, 1)), ('without_box', 54, (0, 0))):
            frames = sorted((args.archive / case).glob('*.npz'))
            if len(frames) != count:
                raise SystemExit(f'{case}: expected {count} frames, got {len(frames)}')
            payload = bytearray()
            for frame in frames:
                with np.load(frame, allow_pickle=False) as data:
                    records = data['records']
                if records.dtype != np.uint8 or records.ndim != 2 or records.shape[1] != 16:
                    raise SystemExit(f'{frame.name}: invalid XYZIRC records')
                payload.extend(struct.pack('<I', len(records)))
                payload.extend(records.tobytes())
            result = subprocess.run([str(binary)], input=payload, capture_output=True, check=True)
            rows = [tuple(map(int, line.split())) for line in result.stdout.splitlines()]
            print(f'{case}: {dict(Counter(rows))} (ROI returns, ROI-nearest clusters, all clusters)')
            if len(rows) != count or any(row[:2] != expected for row in rows):
                raise SystemExit(f'{case}: historical fixture regression')


if __name__ == '__main__':
    main()
