# SPDX-License-Identifier: Apache-2.0
"""Beat loop, ring buffer, and the snapshot handed to callers.

One beat = read the direction, then the energy. A failed direction read voids
the whole beat (read_failures += 1). A failed energy read keeps the beat with
energy None and voice False.
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass

from .angles import circular_median, circular_std, to_bearing, wrap360
from .config import RECHECK_S, RING_S, Config
from .read_gate import READ_PARAMS

# Response field order; fields are append-only (see README).
FIELDS = (
    "bearing_deg", "azimuth_raw_deg", "calibrated", "voice", "energy",
    "spread_deg", "median_deg", "t_ms", "age_ms", "beats_ok",
    "read_failures", "unavailable",
)


@dataclass(frozen=True)
class Beat:
    t: float                    # monotonic seconds
    t_ms: int                   # wall clock, ms since epoch
    raw_deg: float | None       # chip azimuth in [0, 360); None when NaN
    bearing_deg: float | None   # left positive, (-180, 180]
    energy: float | None        # max of the beam energies
    voice: bool


def _r(x: float | None, nd: int = 2) -> float | None:
    return None if x is None else round(x, nd)


def empty_snapshot(unavailable: str | None, calibrated: bool = False) -> dict:
    snap = dict.fromkeys(FIELDS)
    snap.update(calibrated=calibrated, beats_ok=0, read_failures=0,
                unavailable=unavailable)
    return snap


class DoaReader:
    def __init__(self, source, cfg: Config, *, clock=time.monotonic, wall=time.time):
        self._source = source
        self._cfg = cfg
        self._clock = clock
        self._wall = wall
        self._lock = threading.Lock()
        self._ring: deque[Beat] = deque()
        self._beats_ok = 0
        self._read_failures = 0
        self._unavailable: str | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # -- one beat ---------------------------------------------------------

    def run_once(self) -> float:
        """Do one beat; return how long to wait before the next one."""
        started = self._clock()
        reason = self._source.missing_reason()
        if reason:
            with self._lock:
                self._unavailable = reason
            return RECHECK_S
        try:
            azimuths = self._source.read(READ_PARAMS["azimuth"])
            if not azimuths:
                raise ValueError("empty azimuth reading")
        except Exception as exc:  # noqa: BLE001 - any failure voids the beat
            with self._lock:
                self._read_failures += 1
                self._unavailable = f"direction read failed: {exc}"
            return self._cfg.beat_s
        energy = None
        try:
            finite = [e for e in self._source.read(READ_PARAMS["energy"]) if math.isfinite(e)]
            energy = max(finite) if finite else None
        except Exception:  # noqa: BLE001 - energy is optional for a beat
            energy = None
        beat = self._make_beat(azimuths[0], energy)
        with self._lock:
            self._ring.append(beat)
            while self._ring and beat.t - self._ring[0].t > RING_S:
                self._ring.popleft()
            self._beats_ok += 1
            self._unavailable = None
        return max(0.0, self._cfg.beat_s - (self._clock() - started))

    def _make_beat(self, raw_rad: float, energy: float | None) -> Beat:
        raw_deg = bearing = None
        if math.isfinite(raw_rad):
            raw_deg = wrap360(math.degrees(raw_rad))
            bearing = to_bearing(raw_deg, self._cfg.zero_offset_deg or 0.0,
                                 self._cfg.azimuth_sign)
        voice = raw_deg is not None and energy is not None and energy > 0.0
        return Beat(self._clock(), int(self._wall() * 1000), raw_deg, bearing,
                    energy, voice)

    # -- answer -----------------------------------------------------------

    def snapshot(self) -> dict:
        now = self._clock()
        with self._lock:
            beats = list(self._ring)
            snap = empty_snapshot(self._unavailable, self._cfg.calibrated)
            snap.update(beats_ok=self._beats_ok, read_failures=self._read_failures)
        if not beats:
            return snap

        def voiced(window_s: float) -> list[float]:
            return [b.bearing_deg for b in beats if b.voice and now - b.t <= window_s]

        last = beats[-1]
        snap.update(
            bearing_deg=_r(last.bearing_deg),
            azimuth_raw_deg=_r(last.raw_deg),
            voice=last.voice,
            energy=last.energy,
            spread_deg=_r(circular_std(voiced(self._cfg.spread_window_s))),
            median_deg=_r(circular_median(voiced(self._cfg.median_window_s))),
            t_ms=last.t_ms,
            age_ms=int(round((now - last.t) * 1000)),
        )
        return snap

    # -- thread -----------------------------------------------------------

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="xvf3800-doa-reader",
                                        daemon=True)
        self._thread.start()

    def stop(self, timeout_s: float = 3.0) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout_s)
            self._thread = None

    def _loop(self) -> None:
        delay = 0.0
        while not self._stop.wait(delay):
            delay = self.run_once()
