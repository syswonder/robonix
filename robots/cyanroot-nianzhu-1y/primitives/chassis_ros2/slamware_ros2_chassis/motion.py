"""Direct motion: the ``move`` RPC and the ``twist_in`` stream (spec 5, 6).

At most one direct-motion owner drives the base. A newer accepted move,
twist message or navigation goal takes over (the older move ends
``preempted`` and sends no stop); a stop request, lifecycle change or
e-stop ends it (``stopped``, a stop command is sent).
"""
from __future__ import annotations

import math
from typing import Callable, Optional

from .backend import BackendError, ChassisBackend, finite
from .config import Config

# IDL field order of MoveCommand; also the order of the "ignored" list.
FIELDS = ("linear_x", "linear_y", "linear_z", "angular_x", "angular_y", "angular_z",
          "duration_sec", "forward_m", "rotate_deg")
_USED = {"forward": {"forward_m"}, "rotate": {"rotate_deg"},
         "velocity": {"linear_x", "angular_z", "duration_sec"}, "stop": set()}
_VELOCITY_ONLY_PLANAR = ("linear_y", "linear_z", "angular_x", "angular_y")


class _Run:
    """One accepted move call; ``end`` is set when something ends it early."""

    def __init__(self) -> None:
        self.end: Optional[tuple[str, str]] = None


def reply(status: str, mode: str, detail: str = "", ignored=(), applied=None,
          clamped: bool = False, elapsed: float = 0.0) -> dict:
    """The status JSON of spec section 5."""
    return {"ok": status == "completed" or mode == "stop", "status": status, "mode": mode,
            "detail": detail,
            "applied": applied or {"linear_x": 0.0, "angular_z": 0.0, "duration_sec": 0.0},
            "clamped": clamped, "elapsed_sec": round(elapsed, 6), "ignored": list(ignored)}


def plan(fields: dict, cfg: Config) -> dict:
    """M1, M2, M4: pick the mode, validate, and compute what to command."""
    cmd = {name: fields.get(name, 0.0) for name in FIELDS}
    mode = _mode(cmd)
    if not finite(*cmd.values()) and mode != "stop":
        return {"mode": mode, "ignored": [], "error": "all fields must be finite numbers"}
    ignored = [n for n in FIELDS if cmd[n] != 0.0 and n not in _USED[mode]]
    out = {"mode": mode, "ignored": ignored}
    if mode == "stop":
        return out
    if cmd["duration_sec"] < 0.0:
        return {**out, "error": "duration_sec must not be negative"}
    if mode == "forward":
        distance = cmd["forward_m"]
        if abs(distance) > cfg.max_forward_m:
            return {**out, "error": f"abs(forward_m) exceeds max_forward_m {cfg.max_forward_m}"}
        return {**out, "vx": math.copysign(cfg.max_linear_mps, distance), "wz": 0.0,
                "duration": abs(distance) / cfg.max_linear_mps, "clamped": False}
    if mode == "rotate":
        degrees = cmd["rotate_deg"]
        if abs(degrees) > cfg.max_rotate_deg:
            return {**out, "error": f"abs(rotate_deg) exceeds max_rotate_deg {cfg.max_rotate_deg}"}
        return {**out, "vx": 0.0, "wz": math.copysign(cfg.max_angular_rps, degrees),
                "duration": math.radians(abs(degrees)) / cfg.max_angular_rps, "clamped": False}
    extra = [n for n in _VELOCITY_ONLY_PLANAR if cmd[n] != 0.0]
    if extra:
        return {**out, "error": f"velocity mode uses only linear_x and angular_z; "
                                f"non-zero: {', '.join(extra)}"}
    if cmd["duration_sec"] > cfg.max_move_duration_sec:
        return {**out, "error": f"duration_sec exceeds max_move_duration_sec "
                                f"{cfg.max_move_duration_sec}"}
    vx, cx = _clamp(cmd["linear_x"], cfg.max_linear_mps)
    wz, cz = _clamp(cmd["angular_z"], cfg.max_angular_rps)
    return {**out, "vx": vx, "wz": wz, "clamped": cx or cz,
            "duration": cmd["duration_sec"] or cfg.default_move_duration_sec}


def _mode(cmd: dict) -> str:
    if cmd["forward_m"] != 0.0:
        return "forward"
    if cmd["rotate_deg"] != 0.0:
        return "rotate"
    if any(cmd[n] != 0.0 for n in FIELDS[:6]):
        return "velocity"
    return "stop"


def _clamp(value: float, limit: float) -> tuple[float, bool]:
    if abs(value) <= limit:
        return value, False
    return math.copysign(limit, value), True


class Motion:
    def __init__(self, cfg: Config, backend: ChassisBackend, clock,
                 gate: Callable[[], Optional[str]],
                 sleep: Callable[[float], None]) -> None:
        self._cfg = cfg
        self._backend = backend
        self._clock = clock
        self._gate = gate              # reason direct motion may not start, or None
        self._sleep = sleep            # waits without blocking other callers
        self._run: Optional[_Run] = None
        self._twist_active = False
        self._twist_last = 0.0

    @property
    def moving(self) -> bool:
        """A move is running or twist control is active (spec P5)."""
        return self._run is not None or self._twist_active

    # -- move -----------------------------------------------------------------
    def execute(self, p: dict) -> dict:
        """M5, M6: run an accepted, validated plan to its end."""
        applied = {"linear_x": p["vx"], "angular_z": p["wz"], "duration_sec": p["duration"]}
        run = _Run()
        self.take_over("preempted", "a newer move took over")
        self._run = run
        start = self._clock.now()
        end_time = start + p["duration"]
        try:
            while run.end is None:
                now = self._clock.now()
                if now >= end_time - 1e-9:
                    break
                self._backend.send_velocity(p["vx"], 0.0, p["wz"])
                self._sleep(min(self._cfg.control_period_sec, end_time - now))
            if run.end is None:
                self._backend.stop()
                run.end = ("completed", "")
        except BackendError as exc:
            run.end = ("failed", f"backend error: {exc}")
            self._try_stop()
        finally:
            if self._run is run:
                self._run = None
        status, detail = run.end
        return reply(status, p["mode"], detail, p["ignored"], applied, p["clamped"],
                     self._clock.now() - start)

    def take_over(self, status: str, detail: str) -> None:
        """End the running move and twist control without sending anything."""
        if self._run is not None and self._run.end is None:
            self._run.end = (status, detail)
        self._run = None
        self._twist_active = False

    def stop_all(self, detail: str) -> None:
        """Stop request, lifecycle change or e-stop: end everything, send a stop."""
        self.take_over("stopped", detail)
        self._try_stop()

    # -- twist_in -------------------------------------------------------------
    def twist(self, linear_x: float, angular_z: float) -> None:
        """T1-T5. Other components are ignored by the caller."""
        vx = linear_x if finite(linear_x) else 0.0
        wz = angular_z if finite(angular_z) else 0.0
        if self._gate() is not None:
            return
        vx, _ = _clamp(vx, self._cfg.max_linear_mps)
        wz, _ = _clamp(wz, self._cfg.max_angular_rps)
        self.take_over("preempted", "a twist_in message took over")
        if vx == 0.0 and wz == 0.0:
            self._try_stop()
            return
        try:
            self._backend.send_velocity(vx, 0.0, wz)
        except BackendError:
            return
        self._twist_active = True
        self._twist_last = self._clock.now()

    def tick(self) -> None:
        """T6: one stop when the latest non-zero message is too old."""
        if self._twist_active and \
                self._clock.now() - self._twist_last >= self._cfg.twist_timeout_sec - 1e-9:
            self._twist_active = False
            self._try_stop()

    def _try_stop(self) -> None:
        try:
            self._backend.stop()
        except BackendError:
            pass
