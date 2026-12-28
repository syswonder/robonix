"""move and twist_in (spec sections 5 and 6)."""

import math

FIELDS = ("linear_x", "linear_y", "linear_z", "angular_x", "angular_y",
          "angular_z", "duration_sec", "forward_m", "rotate_deg")
LATERAL = ("linear_y", "linear_z", "angular_x", "angular_y")
USES = {
    "forward": ("forward_m",),
    "rotate": ("rotate_deg",),
    "velocity": ("linear_x", "angular_z", "duration_sec") + LATERAL,
    "stop": (),
}
TIME_EPS = 1e-9


class MoveRun:
    """One running move; `end` is set to (status, detail) by whoever ends it."""
    __slots__ = ("end",)

    def __init__(self):
        self.end = None


def _float(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


def _finite_or_zero(value):
    value = _float(value)
    return value if math.isfinite(value) else 0.0


def _clamp(value, limit):
    return max(-limit, min(limit, value))


def select_mode(cmd):
    """M1."""
    if cmd["forward_m"] != 0:
        return "forward"
    if cmd["rotate_deg"] != 0:
        return "rotate"
    if any(cmd[f] != 0 for f in FIELDS if f.startswith(("linear", "angular"))):
        return "velocity"
    return "stop"


def invalid_reason(cmd, mode, cfg):
    """M2: empty string when the command is acceptable."""
    if not all(math.isfinite(v) for v in cmd.values()):
        return "all fields must be finite numbers"
    if cmd["duration_sec"] < 0:
        return "duration_sec must be >= 0"
    if mode == "forward" and abs(cmd["forward_m"]) > cfg["max_forward_m"]:
        return (f"abs(forward_m) exceeds max_forward_m = {cfg['max_forward_m']} m; "
                "split the motion into shorter steps")
    if mode == "rotate" and abs(cmd["rotate_deg"]) > cfg["max_rotate_deg"]:
        return f"abs(rotate_deg) exceeds max_rotate_deg = {cfg['max_rotate_deg']} deg"
    if mode == "velocity":
        lateral = [f for f in LATERAL if cmd[f] != 0]
        if lateral:
            return f"unsupported axes for a differential base: {', '.join(lateral)}"
        if cmd["duration_sec"] > cfg["max_move_duration_sec"]:
            return (f"duration_sec exceeds max_move_duration_sec = "
                    f"{cfg['max_move_duration_sec']} s")
    return ""


def plan(cmd, mode, cfg):
    """M4: (linear_x, angular_z, duration_sec, clamped)."""
    vmax, wmax = cfg["max_linear_mps"], cfg["max_angular_rps"]
    if mode == "forward":
        return math.copysign(vmax, cmd["forward_m"]), 0.0, abs(cmd["forward_m"]) / vmax, False
    if mode == "rotate":
        angle = math.radians(cmd["rotate_deg"])
        return 0.0, math.copysign(wmax, angle), abs(angle) / wmax, False
    linear, angular = _clamp(cmd["linear_x"], vmax), _clamp(cmd["angular_z"], wmax)
    clamped = linear != cmd["linear_x"] or angular != cmd["angular_z"]
    duration = cmd["duration_sec"] or cfg["default_move_duration_sec"]
    return linear, angular, duration, clamped


def reply(mode, ignored, status, detail="", applied=(0.0, 0.0, 0.0),
          clamped=False, elapsed=0.0, ok=False):
    """The move status JSON object (section 5)."""
    return {
        "ok": ok,
        "status": status,
        "mode": mode,
        "detail": detail,
        "applied": {"linear_x": applied[0], "angular_z": applied[1],
                    "duration_sec": applied[2]},
        "clamped": clamped,
        "elapsed_sec": elapsed,
        "ignored": ignored,
    }


class Motion:
    def __init__(self, core):
        self.core = core
        self.twist_active = False
        self.twist_last = 0.0

    # -- move --------------------------------------------------------------

    def move(self, **fields):
        cmd = {f: _float(fields.get(f, 0.0)) for f in FIELDS}
        mode = select_mode(cmd)
        ignored = [f for f in FIELDS if cmd[f] != 0 and f not in USES[mode]]
        if mode == "stop":
            return self._stop_request(ignored)
        core = self.core
        with core.lock:
            if not core.active:
                return reply(mode, ignored, "rejected", "provider is not active")
            reason = invalid_reason(cmd, mode, core.cfg)
            if reason:
                return reply(mode, ignored, "rejected", reason)
            try:
                if core.backend.estop_engaged():
                    return reply(mode, ignored, "rejected", "emergency stop engaged")
            except Exception as exc:  # noqa: BLE001
                return reply(mode, ignored, "failed", f"backend error: {exc}")
            if core.navigation.active():
                return reply(mode, ignored, "rejected",
                             "navigation is active; cancel it or send a stop "
                             "(a move with all fields zero) first")
            core.take_over("preempted", "a newer move took over")
            run = MoveRun()
            core.current_move = run
        return self._execute(run, mode, ignored, *plan(cmd, mode, core.cfg))

    def _execute(self, run, mode, ignored, linear, angular, duration, clamped):
        """M5, M6: drive until the duration has elapsed or something ends it."""
        core, clock = self.core, self.core.clock
        period = core.cfg["control_period_sec"]
        start = clock.now()
        status, detail = "completed", ""
        try:
            while True:
                with core.lock:
                    if run.end is not None:
                        status, detail = run.end
                        break
                    if core.backend.estop_engaged():
                        core.release(run)
                        core.backend.stop()
                        status, detail = "stopped", "emergency stop engaged"
                        break
                    remaining = duration - (clock.now() - start)
                    if remaining <= TIME_EPS:
                        core.release(run)
                        core.backend.stop()
                        break
                    core.backend.set_velocity(linear, angular)
                clock.sleep(min(period, remaining))
        except Exception as exc:  # noqa: BLE001
            with core.lock:
                core.release(run)
                status, detail = "failed", f"backend error: {exc}"
                try:
                    core.backend.stop()
                except Exception:  # noqa: BLE001
                    pass
        return reply(mode, ignored, status, detail, (linear, angular, duration),
                     clamped, clock.now() - start, ok=status == "completed")

    def _stop_request(self, ignored):
        """M7: never rejected."""
        core = self.core
        with core.lock:
            if core.backend is None or not core.configured:
                core.take_over("stopped", "stop requested")
                return reply("stop", ignored, "stopped", "provider is not active", ok=True)
            detail = core.halt("stop requested")
        return reply("stop", ignored, "stopped", detail, ok=True)

    # -- twist_in ----------------------------------------------------------

    def twist(self, linear_x=0.0, angular_z=0.0, **_ignored_axes):
        """T1-T5: only linear.x and angular.z count."""
        core = self.core
        with core.lock:
            if not core.active or core.navigation.active():
                return
            linear = _clamp(_finite_or_zero(linear_x), core.cfg["max_linear_mps"])
            angular = _clamp(_finite_or_zero(angular_z), core.cfg["max_angular_rps"])
            try:
                if core.backend.estop_engaged():
                    return
                core.take_over("preempted", "twist_in took over")
                if linear == 0.0 and angular == 0.0:
                    core.backend.stop()
                    return
                core.backend.set_velocity(linear, angular)
                self.twist_active = True
                self.twist_last = core.clock.now()
            except Exception:  # noqa: BLE001 - topic input has no reply
                self.twist_active = False

    def watchdog(self):
        """T6: called by the periodic task."""
        core = self.core
        if self.twist_active and core.clock.now() - self.twist_last > core.cfg["twist_timeout_sec"]:
            self.twist_active = False
            try:
                core.backend.stop()
            except Exception:  # noqa: BLE001
                pass
