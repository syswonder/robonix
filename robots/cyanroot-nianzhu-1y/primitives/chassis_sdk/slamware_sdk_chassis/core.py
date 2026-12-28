"""Contract layer core: lifecycle, shared state, and arbitration between the
motion sources (move, twist_in, navigation).

Rule ids (L1, M6, ...) refer to spec/BEHAVIOR.md. The Robonix adapter and the
conformance facade both drive this object; neither re-implements a rule.
Contract calls live on the components: `motion`, `navigation`, `maps`, and
the functions in `sensors`.
"""

import threading

from . import config as config_mod
from .mapping import MapService, MapStore
from .motion import Motion
from .navigation import Navigation


def driver_reply(ok, state, error=""):
    return {"ok": ok, "state": state, "error": error}


class ChassisCore:
    def __init__(self, backend_factory, clock, store_factory=None):
        """backend_factory(cfg) -> Backend; clock has now() and sleep(seconds);
        store_factory(cfg) -> MapStore (defaults to cfg["maps_dir"])."""
        self.clock = clock
        self._backend_factory = backend_factory
        self._store_factory = store_factory or (lambda cfg: MapStore(cfg["maps_dir"]))
        self.lock = threading.RLock()
        self.state = "registered"
        self.cfg = None
        self.backend = None
        self.current_move = None
        self.motion = Motion(self)
        self.navigation = Navigation(self)
        self.maps = MapService(self)

    @property
    def active(self):
        return self.state == "active"

    @property
    def configured(self):
        return self.state in ("inactive", "active")

    # -- lifecycle (L1-L4) -------------------------------------------------

    def init(self, config=None):
        with self.lock:
            if self.state != "registered":
                return driver_reply(False, "error", f"init is not allowed in state {self.state}")
            try:
                cfg = config_mod.validate(config)
            except config_mod.ConfigError as exc:
                return driver_reply(False, "error", str(exc))
            try:
                backend = self._backend_factory(cfg)
                backend.connect(cfg)
            except Exception as exc:  # noqa: BLE001 - L5: report, never raise
                return driver_reply(False, "error", f"backend unavailable: {exc}")
            self.cfg, self.backend = cfg, backend
            self.navigation.configure(cfg)
            self.maps.configure(self._store_factory(cfg))
            self.state = "inactive"
            return driver_reply(True, "inactive")

    def activate(self):
        with self.lock:
            if self.state != "inactive":
                return driver_reply(False, "error", f"activate is not allowed in state {self.state}")
            self.state = "active"
            return driver_reply(True, "active")

    def deactivate(self):
        with self.lock:
            if self.state != "active":
                return driver_reply(False, "error", f"deactivate is not allowed in state {self.state}")
            self.halt("provider deactivated")
            self.state = "inactive"
            return driver_reply(True, "inactive")

    def shutdown(self):
        with self.lock:
            if self.backend is not None and self.configured:
                self.halt("provider shut down")
                try:
                    self.backend.disconnect()
                except Exception:  # noqa: BLE001
                    pass
            self.state = "terminated"
            return driver_reply(True, "terminated")

    # -- arbitration -------------------------------------------------------

    def take_over(self, outcome, detail):
        """End direct motion: the running move ends with `outcome`, twist
        control ends. Sends nothing to the chassis (M6)."""
        run = self.current_move
        if run is not None and run.end is None:
            run.end = (outcome, detail)
        self.current_move = None
        self.motion.twist_active = False

    def release(self, run):
        if self.current_move is run:
            self.current_move = None

    def halt(self, detail):
        """End all motion and send one stop command (L4, M7). Returns an
        error detail, or an empty string."""
        self.take_over("stopped", detail)
        self.navigation.cancel_active(detail)
        try:
            self.backend.stop()
            return ""
        except Exception as exc:  # noqa: BLE001
            return f"backend error: {exc}"

    def robot_moving(self):
        return (self.current_move is not None or self.motion.twist_active
                or self.navigation.active())

    def tick(self):
        """Periodic task: twist watchdog (T6), navigation polling and e-stop
        watch (N3, H3). Run every control_period_sec."""
        with self.lock:
            if not self.active:
                return
            self.motion.watchdog()
            self.navigation.poll()
