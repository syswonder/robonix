"""When the camera device is open - the on-demand policy.

The device is open only while someone needs frames: the rgb topic has at
least one subscriber, or a snapshot is being taken. After ``idle_close_s``
with neither, it is closed again, so the camera LED goes off and nothing is
captured while no one is looking. A missing or busy device never raises out
of the streaming path; it is retried every ``reopen_interval_s`` and the
reason is logged once per change.

Time comes from an injected monotonic ``clock`` so tests can step it.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable

from .backends import CameraUnavailable
from .config import CameraConfig
from .frames import Frame

log = logging.getLogger(__name__)


class CameraManager:
    def __init__(
        self,
        backend,
        cfg: CameraConfig,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._backend = backend
        self._cfg = cfg
        self._clock = clock
        self._lock = threading.Lock()
        self._open = False
        self._last_demand = float("-inf")
        self._next_attempt = float("-inf")
        self.last_error = ""

    @property
    def is_open(self) -> bool:
        return self._open

    def stream_step(self, subscribers: int) -> Frame | None:
        """One streaming tick: a frame if someone is subscribed, else None.

        With no subscriber this only closes the device once it has been idle
        long enough; it never opens it.
        """
        with self._lock:
            now = self._clock()
            if subscribers <= 0:
                self._close_if_idle(now)
                return None
            self._last_demand = now
            if not self._ensure_open(now, honour_backoff=True):
                return None
            return self._read_or_drop(now)

    def snapshot(self) -> Frame:
        """One frame on request; raises CameraUnavailable with the reason.

        A snapshot always tries to open the device once, ignoring the
        streaming back-off, so the first request after a replug succeeds.
        """
        with self._lock:
            now = self._clock()
            self._last_demand = now
            if not self._ensure_open(now, honour_backoff=False):
                raise CameraUnavailable(self.last_error)
            frame = self._read_or_drop(now)
            if frame is None:
                raise CameraUnavailable(self.last_error)
            self._last_demand = self._clock()
            return frame

    def close(self) -> None:
        """Close unconditionally (deactivate / shutdown)."""
        with self._lock:
            if self._open:
                self._backend.close()
                self._open = False
                log.info("camera closed")

    # -- internals (lock held) ------------------------------------------

    def _ensure_open(self, now: float, *, honour_backoff: bool) -> bool:
        if self._open:
            return True
        if honour_backoff and now < self._next_attempt:
            return False
        try:
            self._backend.open()
        except CameraUnavailable as exc:
            self._mark_down(now, str(exc))
            return False
        self._open = True
        if self.last_error:
            log.info("camera available again after: %s", self.last_error)
        self.last_error = ""
        log.info(
            "camera opened: %s %s",
            self._cfg.device,
            getattr(self._backend, "pixel_format", "") or self._cfg.backend,
        )
        return True

    def _read_or_drop(self, now: float) -> Frame | None:
        try:
            return self._backend.read()
        except CameraUnavailable as exc:
            self._backend.close()
            self._open = False
            self._mark_down(now, str(exc))
            return None

    def _mark_down(self, now: float, reason: str) -> None:
        self._next_attempt = now + self._cfg.reopen_interval_s
        if reason != self.last_error:
            log.warning("camera unavailable: %s", reason)
        self.last_error = reason

    def _close_if_idle(self, now: float) -> None:
        if self._open and now - self._last_demand >= self._cfg.idle_close_s:
            self._backend.close()
            self._open = False
            log.info("camera closed: idle for %.1f s", now - self._last_demand)
