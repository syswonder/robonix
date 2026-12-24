"""The contract layer as one object (spec sections 3 to 10).

``ChassisCore`` holds no transport code. The Robonix provider (provider.py)
and the conformance harness drive it through the same methods, so every rule
lives here or in the modules it composes.
"""
from __future__ import annotations

import threading
from typing import Callable, Optional

from . import motion as motion_rules
from . import sensors
from .backend import BackendError, ChassisBackend
from .config import Config, ConfigError
from .mapping import Mapping
from .motion import Motion
from .navigation import CANCELLED, FAILED, Navigation

REGISTERED, INACTIVE, ACTIVE, TERMINATED = "registered", "inactive", "active", "terminated"
NOT_ACTIVE = "provider is not active"
ESTOP = "e-stop engaged"


class ChassisCore:
    def __init__(self, backend_factory: Callable[[Config], ChassisBackend], clock) -> None:
        self._factory = backend_factory
        self.clock = clock
        self.state = REGISTERED
        self.cfg: Optional[Config] = None
        self.backend: Optional[ChassisBackend] = None
        self._motion: Optional[Motion] = None
        self._nav: Optional[Navigation] = None
        self._maps: Optional[Mapping] = None
        # One lock for every entry point; re-entrant because a move waits
        # through the clock, which may run periodic work on the same thread.
        self.lock = threading.RLock()

    # -- lifecycle (L1, L4) -------------------------------------------------------
    def init(self, config: Optional[dict] = None) -> dict:
        with self.lock:
            if self.state not in (REGISTERED, INACTIVE):
                return self._lifecycle(False, f"init is not allowed when {self.state}")
            try:
                cfg = Config(config or {})
                backend = self._factory(cfg)
            except ConfigError as exc:
                return self._lifecycle(False, str(exc))
            except BackendError as exc:
                return self._lifecycle(False, f"backend error: {exc}")
            if not self._wait_connected(backend, cfg.connect_timeout_sec):
                return self._lifecycle(False, "backend unreachable")
            self.cfg, self.backend = cfg, backend
            self._motion = Motion(cfg, backend, self.clock, self._direct_motion_blocked,
                                  self._sleep_unlocked)
            self._nav = Navigation(cfg, backend)
            self._maps = Mapping(cfg, backend, self._moving)
            self.state = INACTIVE
            return self._lifecycle(True)

    def _wait_connected(self, backend: ChassisBackend, timeout: float) -> bool:
        """L1: a device side may need a moment for its first message."""
        deadline = self.clock.now() + timeout
        while not backend.connected():
            remaining = deadline - self.clock.now()
            if remaining <= 1e-9:
                return False
            self.clock.sleep(min(0.1, remaining))
        return True

    def activate(self) -> dict:
        with self.lock:
            if self.state != INACTIVE:
                return self._lifecycle(False, f"activate is not allowed when {self.state}")
            self.state = ACTIVE
            return self._lifecycle(True)

    def deactivate(self) -> dict:
        with self.lock:
            if self.state != ACTIVE:
                return self._lifecycle(False, f"deactivate is not allowed when {self.state}")
            self.state = INACTIVE
            self._halt("provider deactivated")
            return self._lifecycle(True)

    def shutdown(self) -> dict:
        with self.lock:
            if self._motion is not None:
                self._halt("provider shut down")
            self.state = TERMINATED
            return self._lifecycle(True)

    def tick(self) -> None:
        """Periodic task: e-stop watch (H3), twist watchdog (T6), navigation (N3)."""
        with self.lock:
            if self.state != ACTIVE:
                return
            if self._estop() and (self._motion.moving or self._nav.active()):
                self._motion.stop_all(ESTOP)
                self._nav.end_active(FAILED, ESTOP)
            self._motion.tick()
            self._nav.poll()

    # -- motion (sections 5, 6) -----------------------------------------------------
    def move(self, fields: dict) -> dict:
        with self.lock:
            cfg = self.cfg or Config()
            plan = motion_rules.plan(fields, cfg)
            if plan["mode"] == "stop":
                return self._stop_request(plan["ignored"])
            if "error" in plan:
                return motion_rules.reply("rejected", plan["mode"], plan["error"],
                                          plan["ignored"])
            blocked = self._direct_motion_blocked()
            if blocked:
                return motion_rules.reply("rejected", plan["mode"], blocked, plan["ignored"])
            return self._motion.execute(plan)

    def twist(self, linear_x: float, angular_z: float) -> None:
        with self.lock:
            if self._motion is not None:
                self._motion.twist(linear_x, angular_z)

    def _stop_request(self, ignored) -> dict:
        """M7: never rejected, in any state."""
        if self._motion is not None:
            self._motion.stop_all("stop requested")
            self._nav.end_active(CANCELLED, "stop requested")
        return motion_rules.reply("stopped", "stop", "", ignored)

    # -- topics (L3: nothing unless active) -----------------------------------------
    def odom(self) -> Optional[dict]:
        return self._topic(lambda b: b.odom(), sensors.odom_message)

    def scan(self) -> Optional[dict]:
        return self._topic(lambda b: b.scan_points(), sensors.scan_message)

    def imu(self) -> Optional[dict]:
        return self._topic(lambda b: b.imu(), sensors.imu_message)

    def map_pose(self) -> Optional[dict]:
        return self._topic(lambda b: b.map_pose(), sensors.pose_message)

    def grid(self) -> Optional[dict]:
        return self._topic(lambda b: b.grid(), sensors.grid_message)

    def _topic(self, read, convert) -> Optional[dict]:
        with self.lock:
            if self.state != ACTIVE:
                return None
            try:
                sample = read(self.backend)
            except BackendError:
                return None
            return None if sample is None else convert(sample, self.cfg)

    # -- health (H1, L5) ------------------------------------------------------------
    def health(self) -> dict:
        with self.lock:
            if self.backend is None:
                return sensors.health_state(None)
            try:
                return sensors.health_state(self.backend.health())
            except BackendError:
                return sensors.health_state(None, ["backend_unavailable"])

    # -- navigation (sections 8, 9) -------------------------------------------------
    def navigate(self, x, y, yaw, frame_id="map") -> dict:
        with self.lock:
            blocked = self._inactive_or_estop()
            if blocked:
                return {"accepted": False, "run_id": "", "detail": blocked}
            return self._nav.navigate(x, y, yaw, frame_id, self._take_over_for_navigation)

    def nav_status(self, run_id="") -> dict:
        with self.lock:
            if self._nav is None:
                return {"known": False, "state": "", "detail": "not initialized"}
            return self._nav.status(run_id)

    def nav_cancel(self, run_id="") -> dict:
        return self._nav_call(lambda n: n.cancel(run_id), {"accepted": False})

    def set_speed_limit(self, percentage, run_id="", persist=False) -> dict:
        return self._nav_call(lambda n: n.set_speed_limit(percentage, run_id, persist),
                              {"accepted": False, "changed": False})

    def adjust_speed(self, direction, run_id="", persist=False) -> dict:
        return self._nav_call(lambda n: n.adjust_speed(direction, run_id, persist),
                              {"accepted": False, "changed": False})

    def get_speed_limit(self) -> dict:
        with self.lock:
            if self._nav is None:
                return {"available": False, "detail": "not initialized"}
            return self._nav.get_speed_limit()

    def _nav_call(self, call, refused: dict) -> dict:
        with self.lock:
            if self.state != ACTIVE:
                return {**refused, "detail": NOT_ACTIVE}
            return call(self._nav)

    def _take_over_for_navigation(self) -> None:
        self._motion.take_over("preempted", "a navigation goal took over")

    # -- map (section 10; P12: active only) ---------------------------------------
    def map_call(self, name: str, *args) -> dict:
        with self.lock:
            if self.state != ACTIVE:
                return {"ok": False, "detail": NOT_ACTIVE}
            return getattr(self._maps, name)(*args)

    # -- gates ----------------------------------------------------------------------
    def _inactive_or_estop(self) -> Optional[str]:
        if self.state != ACTIVE:
            return NOT_ACTIVE
        if self._estop():
            return ESTOP
        return None

    def _direct_motion_blocked(self) -> Optional[str]:
        """M3, T4."""
        blocked = self._inactive_or_estop()
        if blocked is None and self._nav.active() is not None:
            blocked = "a navigation run is active; cancel it or send a stop request"
        return blocked

    def _moving(self) -> bool:
        return self._motion.moving or self._nav.active() is not None

    def _estop(self) -> bool:
        try:
            return bool(self.backend.health().estop)
        except BackendError:
            return False

    def _halt(self, reason: str) -> None:
        """L4, N7: end all motion, cancel the active run, send a stop."""
        self._motion.stop_all(reason)
        self._nav.end_active(CANCELLED, reason)

    def _sleep_unlocked(self, seconds: float) -> None:
        """Wait inside a move with the lock released, so a stop request, the
        watchdog or a newer command from another thread can end the move."""
        depth = 0
        while True:
            try:
                self.lock.release()
            except RuntimeError:
                break
            depth += 1
        try:
            self.clock.sleep(seconds)
        finally:
            for _ in range(depth):
                self.lock.acquire()

    def _lifecycle(self, ok: bool, error: str = "") -> dict:
        return {"ok": ok, "state": self.state if ok else "error", "error": error}
