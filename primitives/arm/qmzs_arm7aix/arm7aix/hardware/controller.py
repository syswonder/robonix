# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import ctypes
import os
import sys
import threading
import time
from collections import deque


_WINDOWS_TIMER_LOCK = threading.Lock()
_WINDOWS_TIMER_USERS = 0
_WINDOWS_TIMER_DLL = None


def acquire_windows_timer_resolution() -> bool:
    """Request 1 ms Windows timer resolution while control workers are active."""
    global _WINDOWS_TIMER_USERS, _WINDOWS_TIMER_DLL
    if sys.platform != "win32":
        return False
    with _WINDOWS_TIMER_LOCK:
        if _WINDOWS_TIMER_USERS == 0:
            try:
                timer_dll = ctypes.WinDLL("winmm")
                timer_dll.timeBeginPeriod.argtypes = [ctypes.c_uint]
                timer_dll.timeBeginPeriod.restype = ctypes.c_uint
                if timer_dll.timeBeginPeriod(1) != 0:
                    return False
                _WINDOWS_TIMER_DLL = timer_dll
            except (AttributeError, OSError):
                return False
        _WINDOWS_TIMER_USERS += 1
        return True


def release_windows_timer_resolution(acquired: bool) -> None:
    """Balance a prior successful Windows timer-resolution request."""
    global _WINDOWS_TIMER_USERS, _WINDOWS_TIMER_DLL
    if not acquired or sys.platform != "win32":
        return
    with _WINDOWS_TIMER_LOCK:
        if _WINDOWS_TIMER_USERS <= 0:
            return
        _WINDOWS_TIMER_USERS -= 1
        if _WINDOWS_TIMER_USERS == 0 and _WINDOWS_TIMER_DLL is not None:
            try:
                _WINDOWS_TIMER_DLL.timeEndPeriod.argtypes = [ctypes.c_uint]
                _WINDOWS_TIMER_DLL.timeEndPeriod.restype = ctypes.c_uint
                _WINDOWS_TIMER_DLL.timeEndPeriod(1)
            except (AttributeError, OSError):
                pass
            _WINDOWS_TIMER_DLL = None


def raise_windows_control_priority(name: str) -> None:
    """Best-effort scheduling priority for the feedback and command loops."""
    priority_threads = {
        "arm7aix-feedback-loop",
        "arm7aix-mit-tx-loop",
        "arm7aix-u2can-rx",
        "arm7aix-u2can-status-tx",
    }
    if name not in priority_threads:
        return
    if sys.platform == "win32":
        try:
            kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
            kernel32.GetCurrentThread.restype = ctypes.c_void_p
            kernel32.SetThreadPriority.argtypes = [ctypes.c_void_p, ctypes.c_int]
            kernel32.SetThreadPriority.restype = ctypes.c_int
            kernel32.SetThreadPriority(kernel32.GetCurrentThread(), 1)
        except (AttributeError, OSError):
            pass
    elif sys.platform.startswith("linux") and name in {
        "arm7aix-feedback-loop",
        "arm7aix-mit-tx-loop",
    }:
        try:
            os.sched_setscheduler(
                threading.get_native_id(),
                os.SCHED_FIFO,
                os.sched_param(80),
            )
        except (AttributeError, OSError):
            # SCHED_FIFO requires CAP_SYS_NICE or an appropriate rtprio limit.
            pass

class PeriodicWorker:
    """Small periodic worker with timing/error counters.

    Workers are deliberately independent: feedback polling, dynamics
    feedforward, command refresh (MIT or streamed POS_VEL), and watchdog
    callbacks use separate threads.
    """

    def __init__(self, name, period_provider, tick, on_error):
        self.name = str(name)
        self._period_provider = period_provider
        self._tick = tick
        self._on_error = on_error
        self._state_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._tick_count = 0
        self._error_count = 0
        self._overrun_count = 0
        self._max_jitter_s = 0.0
        self._last_tick_monotonic = None
        self._last_tick_duration_s = 0.0
        self._last_tick_start = None
        self._timing_window = deque()

    @property
    def running(self):
        thread = self._thread
        return thread is not None and thread.is_alive()

    @property
    def last_tick_monotonic(self):
        with self._state_lock:
            return self._last_tick_monotonic

    def start(self):
        if self.running:
            return self
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=self.name, daemon=True)
        self._thread.start()
        return self

    def _run(self):
        raise_windows_control_priority(self.name)
        deadline = time.perf_counter()
        while not self._stop.is_set():
            started = time.perf_counter()
            jitter = max(0.0, started - deadline)
            interval = None
            if self._last_tick_start is not None:
                interval = started - self._last_tick_start
            self._last_tick_start = started
            try:
                period = max(1e-5, float(self._period_provider()))
                self._tick()
            except Exception as exc:
                with self._state_lock:
                    self._error_count += 1
                try:
                    self._on_error(exc)
                except Exception:
                    # Error reporting must not silently terminate the safety monitor thread.
                    pass
                try:
                    period = max(1e-5, float(self._period_provider()))
                except Exception:
                    period = 0.01
            ended = time.perf_counter()
            with self._state_lock:
                self._tick_count += 1
                self._max_jitter_s = max(self._max_jitter_s, jitter)
                self._last_tick_monotonic = time.monotonic()
                self._last_tick_duration_s = ended - started
                self._timing_window.append((started, jitter, interval))
                window_start = started - 1.0
                while self._timing_window and self._timing_window[0][0] < window_start:
                    self._timing_window.popleft()
            deadline += period
            delay = deadline - ended
            if delay > 0.0:
                self._stop.wait(delay)
            else:
                with self._state_lock:
                    self._overrun_count += 1
                # When a cycle is missed, skip it rather than sending a burst of stale setpoints.
                deadline = ended

    def stop(self, timeout: float):
        self._stop.set()
        thread = self._thread
        if thread is None:
            return True
        thread.join(timeout=max(0.0, float(timeout)))
        return not thread.is_alive()

    def stats(self):
        with self._state_lock:
            window_start = time.perf_counter() - 1.0
            recent = [item for item in self._timing_window if item[0] >= window_start]
            intervals = [item[2] for item in recent if item[2] is not None]
            return {
                "running": self._thread is not None and self._thread.is_alive(),
                "tick_count": self._tick_count,
                "error_count": self._error_count,
                "overrun_count": self._overrun_count,
                "max_jitter_s": self._max_jitter_s,
                "recent_max_jitter_s": max((item[1] for item in recent), default=0.0),
                "recent_max_interval_s": max(intervals, default=0.0),
                "last_interval_s": (
                    self._timing_window[-1][2]
                    if self._timing_window and self._timing_window[-1][2] is not None
                    else None
                ),
                "last_tick_monotonic": self._last_tick_monotonic,
                "last_tick_duration_s": self._last_tick_duration_s,
            }


class MITControlLoop(PeriodicWorker):
    """Periodic feedback/status and safety-monitor worker."""

    def __init__(self, period_provider, tick, on_error):
        super().__init__("arm7aix-feedback-loop", period_provider, tick, on_error)


class MITTransmitLoop(PeriodicWorker):
    """Dedicated periodic MIT or streamed POS_VEL command refresh worker."""

    def __init__(self, period_provider, tick, on_error):
        super().__init__("arm7aix-mit-tx-loop", period_provider, tick, on_error)


class MITFeedforwardLoop(PeriodicWorker):
    """Lower-rate dynamics/feedforward calculation, isolated from command refresh."""

    def __init__(self, period_provider, tick, on_error):
        super().__init__("arm7aix-feedforward-loop", period_provider, tick, on_error)


class MITWatchdogLoop(PeriodicWorker):
    """Independent monitor for stalled/dead motion command transmission."""

    def __init__(self, period_provider, tick, on_error):
        super().__init__("arm7aix-mit-tx-watchdog", period_provider, tick, on_error)
