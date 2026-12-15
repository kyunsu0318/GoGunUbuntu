#!/usr/bin/env python3
"""K-City cooperative output lease. No ROS publishers or actuation."""

import fcntl
import os
from pathlib import Path

DEFAULT_LOCK = (
    Path.home() / 'morai_ws/state/kcity_output_owner.lock'
)


class OutputLease:
    def __init__(self, path=DEFAULT_LOCK):
        self.path = Path(path)
        self._fd = None
        self._pid = None

    @property
    def owned(self):
        return self._fd is not None and self._pid == os.getpid()

    def acquire(self):
        if self._fd is not None:
            return self.owned

        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(
            str(self.path),
            os.O_RDWR | os.O_CREAT,
            0o600,
        )

        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (BlockingIOError, OSError):
            os.close(fd)
            return False

        self._fd = fd
        self._pid = os.getpid()
        return True

    def release(self):
        if self._fd is None:
            return

        fd = self._fd
        owner_pid = self._pid
        self._fd = None
        self._pid = None

        if owner_pid == os.getpid():
            fcntl.flock(fd, fcntl.LOCK_UN)
        os.close(fd)

    def __enter__(self):
        if not self.acquire():
            raise RuntimeError('OUTPUT_LEASE_DENIED')
        return self

    def __exit__(self, exc_type, exc, tb):
        self.release()
