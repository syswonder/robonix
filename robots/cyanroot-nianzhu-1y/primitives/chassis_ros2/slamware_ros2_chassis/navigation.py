"""Navigation and navigation speed on top of the device planner (spec 8, 9).

At most one run is navigating. Speed is a percentage of the ceiling: the
session percentage, or a goal override that ends with its run.
"""
from __future__ import annotations

import itertools
from typing import Callable, Optional

from .backend import BackendError, ChassisBackend, NavState, Pose2D, finite
from .config import Config

NAVIGATING, SUCCESS, FAILED, CANCELLED = "navigating", "success", "failed", "cancelled"
_FROM_DEVICE = {NavState.SUCCEEDED: SUCCESS, NavState.FAILED: FAILED,
                NavState.CANCELLED: CANCELLED}
_STEPS = {
    "faster": lambda pct, cfg: min(100.0, pct + cfg.nav_step_percentage),
    "slower": lambda pct, cfg: max(cfg.nav_min_percentage, pct - cfg.nav_step_percentage),
    "normal": lambda pct, cfg: cfg.nav_default_percentage,
}


class _Run:
    def __init__(self, run_id: str) -> None:
        self.run_id = run_id
        self.state = NAVIGATING
        self.detail = ""
        self.override: Optional[float] = None


class Navigation:
    def __init__(self, cfg: Config, backend: ChassisBackend) -> None:
        self._cfg = cfg
        self._backend = backend
        self._ids = itertools.count(1)
        self._runs: dict[str, _Run] = {}
        self._latest: Optional[_Run] = None
        self._session = cfg.nav_default_percentage

    # -- goals ----------------------------------------------------------------
    def navigate(self, x: float, y: float, yaw: float, frame_id: str,
                 take_over: Callable[[], None]) -> dict:
        """N1, N2. The caller has checked lifecycle and e-stop."""
        if not finite(x, y, yaw):
            return _refused("goal x, y and yaw must be finite")
        if frame_id not in ("", self._cfg.map_frame):
            return _refused(f"goal frame must be '{self._cfg.map_frame}' or empty")
        ceiling = self.ceiling()
        if ceiling is None:
            return _refused("navigation speed ceiling unknown")
        run = _Run(f"run-{next(self._ids)}")
        try:
            self._backend.move_to(Pose2D(x, y, yaw), ceiling * self._session / 100.0)
        except BackendError as exc:
            return _refused(f"backend error: {exc}")
        take_over()
        previous = self.active()
        if previous is not None:
            self._finish(previous, CANCELLED, "superseded by a newer goal")
        self._runs[run.run_id] = run
        self._latest = run
        return {"accepted": True, "run_id": run.run_id, "detail": ""}

    def status(self, run_id: str) -> dict:
        run = self._find(run_id)
        if run is None:
            return {"known": False, "state": "", "detail": "unknown run_id"}
        return {"known": True, "state": run.state, "detail": run.detail}

    def cancel(self, run_id: str) -> dict:
        """N5."""
        run = self._find(run_id)
        if run is None:
            return {"accepted": False, "detail": "unknown run_id"}
        if run.state != NAVIGATING:
            return {"accepted": False, "detail": f"run already {run.state}"}
        self._finish(run, CANCELLED, "cancelled by request")
        try:
            self._backend.cancel_action()
        except BackendError as exc:
            return {"accepted": True, "detail": f"backend error while cancelling: {exc}"}
        return {"accepted": True, "detail": ""}

    def end_active(self, state: str, detail: str) -> None:
        """N6, N7: end the active run (cancelled or failed) and cancel on the device."""
        run = self.active()
        if run is None:
            return
        self._finish(run, state, detail)
        try:
            self._backend.cancel_action()
        except BackendError:
            pass

    def poll(self) -> None:
        """N3, N6: pick up the device result of the active run."""
        run = self.active()
        if run is None:
            return
        try:
            state = self._backend.nav_state()
        except BackendError as exc:
            self.end_active(FAILED, f"backend error: {exc}")
            return
        if state in _FROM_DEVICE:
            self._finish(run, _FROM_DEVICE[state], "" if state != NavState.FAILED
                         else "the device reported the goal as failed")

    def active(self) -> Optional[_Run]:
        run = self._latest
        return run if run is not None and run.state == NAVIGATING else None

    # -- speed ----------------------------------------------------------------
    def ceiling(self) -> Optional[float]:
        """V1."""
        if self._cfg.nav_max_linear_mps is not None:
            return self._cfg.nav_max_linear_mps
        try:
            return self._backend.nav_max_mps()
        except BackendError:
            return None

    def set_speed_limit(self, percentage: float, run_id: str, persist: bool) -> dict:
        """V3."""
        if not finite(percentage) or \
                not self._cfg.nav_min_percentage <= percentage <= 100.0:
            return self._speed_reply(False, False, run_id, "goal",
                                     f"percentage must be in "
                                     f"[{self._cfg.nav_min_percentage:g}, 100]")
        return self._change(lambda current: percentage, run_id, persist)

    def adjust_speed(self, direction: str, run_id: str, persist: bool) -> dict:
        """V4."""
        if direction not in _STEPS:
            return self._speed_reply(False, False, run_id, "goal",
                                     "direction must be faster, slower or normal")
        step = _STEPS[direction]
        return self._change(lambda current: step(current, self._cfg), run_id, persist)

    def get_speed_limit(self) -> dict:
        """V7."""
        run = self.active()
        scope = "goal" if run is not None and run.override is not None else "session"
        out = self._speed_reply(True, False, run.run_id if run else "", scope, "")
        ceiling = self.ceiling()
        del out["accepted"], out["changed"]
        out.update({"available": ceiling is not None,
                    "max_linear_speed_mps": ceiling or 0.0,
                    "default_percentage": self._cfg.nav_default_percentage,
                    "min_percentage": self._cfg.nav_min_percentage,
                    "step_percentage": self._cfg.nav_step_percentage})
        if ceiling is None:
            out["detail"] = "navigation speed ceiling unknown"
        return out

    def _change(self, compute: Callable[[float], float], run_id: str, persist: bool) -> dict:
        if self.ceiling() is None:
            return self._speed_reply(False, False, run_id, "goal",
                                     "navigation speed ceiling unknown")
        before = self._effective()
        if persist:
            self._session = compute(self._session)
            active = self.active()
            target_id, scope = (active.run_id if active else ""), "session"
        else:
            target = self._find(run_id)
            if target is None or target.state != NAVIGATING:
                return self._speed_reply(False, False, run_id, "goal",
                                         "no navigating run to apply the limit to")
            base = target.override if target.override is not None else self._session
            target.override = compute(base)
            target_id, scope = target.run_id, "goal"
        changed = self._effective() != before
        if changed and self.active() is not None:
            try:
                self._backend.set_nav_speed(self._speed_mps(self._effective()))
            except BackendError:
                pass
        return self._speed_reply(True, changed, target_id, scope, "")

    def _effective(self) -> float:
        """V2."""
        run = self.active()
        return run.override if run is not None and run.override is not None else self._session

    def _speed_mps(self, percentage: float) -> float:
        return (self.ceiling() or 0.0) * percentage / 100.0

    def _speed_reply(self, accepted: bool, changed: bool, run_id: str, scope: str,
                     detail: str) -> dict:
        pct = self._effective()
        return {"accepted": accepted, "changed": changed, "effective_percentage": pct,
                "effective_linear_speed_mps": self._speed_mps(pct), "scope": scope,
                "run_id": run_id, "detail": detail}

    # -- helpers --------------------------------------------------------------
    def _find(self, run_id: str) -> Optional[_Run]:
        return self._latest if not run_id else self._runs.get(run_id)

    @staticmethod
    def _finish(run: _Run, state: str, detail: str) -> None:
        run.state, run.detail, run.override = state, detail, None


def _refused(detail: str) -> dict:
    return {"accepted": False, "run_id": "", "detail": detail}
