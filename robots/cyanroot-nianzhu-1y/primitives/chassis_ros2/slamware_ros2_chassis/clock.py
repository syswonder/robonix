"""Injectable clock so timers and watchdogs are testable without real time."""
from __future__ import annotations

import time


class MonotonicClock:
    """Real time. ``sleep`` blocks the calling thread."""

    def now(self) -> float:
        return time.monotonic()

    def sleep(self, seconds: float) -> None:
        if seconds > 0:
            time.sleep(seconds)
