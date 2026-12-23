"""Native navigation and navigation speed (spec sections 8 and 9)."""

import itertools
import math
from collections import OrderedDict

from .backend import NAV_FAILED, NAV_SUCCESS

NAVIGATING = "navigating"
KEEP_RUNS = 100
DIRECTIONS = ("faster", "slower", "normal")


class Run:
    __slots__ = ("run_id", "state", "detail", "override")

    def __init__(self, run_id):
        self.run_id = run_id
        self.state = NAVIGATING
        self.detail = "navigating"
        self.override = None  # goal-scoped percentage (V3)


class Navigation:
    def __init__(self, core):
        self.core = core
        self._runs = OrderedDict()
        self._latest = None
        self._active = None
        self._ids = itertools.count(1)
        self.session_pct = None

    def configure(self, cfg):
        self._runs.clear()
        self._latest = self._active = None
        self.session_pct = cfg["nav_default_percentage"]

    def active(self):
        return self._active is not None

    # -- runs (N1-N7) ------------------------------------------------------

    def navigate(self, x, y, yaw, frame_id=""):
        core = self.core
        with core.lock:
            if not core.active:
                return self._refused("provider is not active")
            if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (x, y, yaw)):
                return self._refused("goal x, y, yaw must be finite numbers")
            if frame_id not in ("", core.cfg["map_frame"]):
                return self._refused(f"goal frame must be '{core.cfg['map_frame']}', got '{frame_id}'")
            try:
                if core.backend.estop_engaged():
                    return self._refused("emergency stop engaged")
                ceiling = self.ceiling()
                if ceiling is None:
                    return self._refused("navigation speed ceiling unknown")
                core.take_over("preempted", "navigation took over")
                if self._active is not None:
                    core.backend.nav_cancel()
                    self._finish(self._active, "cancelled", "superseded by a newer goal")
                run = Run(f"nav-{next(self._ids)}")
                core.backend.nav_start(float(x), float(y), float(yaw),
                                       ceiling * self.session_pct / 100.0)
            except Exception as exc:  # noqa: BLE001
                return self._refused(f"backend error: {exc}")
            self._remember(run)
            self._active = run
            return {"accepted": True, "run_id": run.run_id, "detail": "navigating"}

    def status(self, run_id=""):
        with self.core.lock:
            run = self._lookup(run_id)
            if run is None:
                return {"known": False, "state": "", "detail": "unknown run"}
            return {"known": True, "state": run.state, "detail": run.detail}

    def cancel(self, run_id=""):
        core = self.core
        with core.lock:
            run = self._lookup(run_id)
            if run is None:
                return {"accepted": False, "detail": "unknown run"}
            if run.state != NAVIGATING:
                return {"accepted": False, "detail": f"run is not active ({run.state})"}
            try:
                core.backend.nav_cancel()
            except Exception as exc:  # noqa: BLE001
                return {"accepted": False, "detail": f"backend error: {exc}"}
            self._finish(run, "cancelled", "cancelled by request")
            return {"accepted": True, "detail": "cancelled"}

    def cancel_active(self, detail):
        """N7: used by stop requests and lifecycle transitions."""
        if self._active is None:
            return
        try:
            self.core.backend.nav_cancel()
        except Exception:  # noqa: BLE001
            pass
        self._finish(self._active, "cancelled", detail)

    def poll(self):
        """N3, N6, H3: called by the periodic task."""
        run = self._active
        if run is None:
            return
        backend = self.core.backend
        try:
            if backend.estop_engaged():
                backend.nav_cancel()
                self._finish(run, "failed", "emergency stop engaged")
                return
            result = backend.nav_poll()
        except Exception as exc:  # noqa: BLE001
            self._finish(run, "failed", f"backend error: {exc}")
            return
        if result == NAV_SUCCESS:
            self._finish(run, "success", "goal reached")
        elif result == NAV_FAILED:
            self._finish(run, "failed", "the chassis reported a navigation failure")

    def _finish(self, run, state, detail):
        run.state, run.detail = state, detail
        if self._active is run:
            self._active = None

    def _remember(self, run):
        self._runs[run.run_id] = run
        self._latest = run
        while len(self._runs) > KEEP_RUNS:
            self._runs.popitem(last=False)

    def _lookup(self, run_id):
        return self._latest if not run_id else self._runs.get(run_id)

    @staticmethod
    def _refused(detail):
        return {"accepted": False, "run_id": "", "detail": detail}

    # -- speed (V1-V7) -----------------------------------------------------

    def ceiling(self):
        core = self.core
        if core.cfg is None:
            return None
        if core.cfg["nav_max_linear_mps"] is not None:
            return core.cfg["nav_max_linear_mps"]
        try:
            value = core.backend.nav_max_speed()
        except Exception:  # noqa: BLE001
            return None
        return float(value) if value is not None and value > 0 else None

    def _effective(self):
        run = self._active
        if run is not None and run.override is not None:
            return run.override, "goal", run.run_id
        return self.session_pct, "session", run.run_id if run else ""

    def _speed_reply(self, accepted, changed, detail, scope=None, run_id=None):
        pct, eff_scope, eff_run = self._effective()
        ceiling = self.ceiling() or 0.0
        return {
            "accepted": accepted, "changed": changed,
            "effective_percentage": pct,
            "effective_linear_speed_mps": ceiling * pct / 100.0,
            "scope": scope or eff_scope,
            "run_id": eff_run if run_id is None else run_id,
            "detail": detail,
        }

    def get_speed_limit(self):
        with self.core.lock:
            cfg = self.core.cfg
            ceiling = self.ceiling() if self.core.configured else None
            if ceiling is None:
                return {"available": False, "max_linear_speed_mps": 0.0,
                        "default_percentage": 0.0, "min_percentage": 0.0,
                        "step_percentage": 0.0, "effective_percentage": 0.0,
                        "effective_linear_speed_mps": 0.0, "scope": "session",
                        "run_id": "", "detail": "navigation speed ceiling unknown"}
            pct, scope, run_id = self._effective()
            return {"available": True, "max_linear_speed_mps": ceiling,
                    "default_percentage": cfg["nav_default_percentage"],
                    "min_percentage": cfg["nav_min_percentage"],
                    "step_percentage": cfg["nav_step_percentage"],
                    "effective_percentage": pct,
                    "effective_linear_speed_mps": ceiling * pct / 100.0,
                    "scope": scope, "run_id": run_id, "detail": ""}

    def set_speed_limit(self, percentage, run_id="", persist=False):
        with self.core.lock:
            target, error = self._target(run_id, persist)
            if error:
                return self._speed_reply(False, False, error)
            cfg = self.core.cfg
            if not (isinstance(percentage, (int, float)) and math.isfinite(percentage)
                    and cfg["nav_min_percentage"] <= percentage <= 100.0):
                return self._speed_reply(False, False, f"percentage must be within "
                                         f"[{cfg['nav_min_percentage']}, 100], got {percentage!r}")
            return self._apply(float(percentage), target)

    def adjust_speed(self, direction, run_id="", persist=False):
        with self.core.lock:
            target, error = self._target(run_id, persist)
            if error:
                return self._speed_reply(False, False, error)
            if direction not in DIRECTIONS:
                return self._speed_reply(False, False, f"direction must be one of {DIRECTIONS}")
            cfg = self.core.cfg
            base = self.session_pct if target is None or target.override is None else target.override
            step, low = cfg["nav_step_percentage"], cfg["nav_min_percentage"]
            new = {"faster": min(base + step, 100.0), "slower": max(base - step, low),
                   "normal": cfg["nav_default_percentage"]}[direction]
            return self._apply(new, target)

    def _target(self, run_id, persist):
        """(run or None for the session, error detail)."""
        if not self.core.active:
            return None, "provider is not active"
        if self.ceiling() is None:
            return None, "navigation speed ceiling unknown"
        if persist:
            return None, ""
        run = self._lookup(run_id)
        if run is None or run.state != NAVIGATING:
            return None, "no navigating run to apply a goal speed to"
        return run, ""

    def _apply(self, pct, target):
        before = self._effective()[0]
        if target is None:
            self.session_pct = pct
        else:
            target.override = pct
        after = self._effective()[0]
        changed = after != before
        detail = ""
        if changed and self._active is not None:
            try:
                self.core.backend.nav_set_speed(self.ceiling() * after / 100.0)
            except Exception as exc:  # noqa: BLE001
                detail = f"backend error: {exc}"
        if target is None:
            return self._speed_reply(True, changed, detail, scope="session", run_id="")
        return self._speed_reply(True, changed, detail, scope="goal", run_id=target.run_id)
