"""Conformance harness for this package: virtual clock + facade.

The facade interface is defined in spec/BEHAVIOR.md section 2. It only
forwards to ChassisCore (the same object the Robonix provider drives) and to
the fake chassis controls; it holds no rules of its own.
"""
from __future__ import annotations

import heapq
import itertools
from typing import Callable, Optional

from slamware_ros2_chassis.core import ChassisCore
from slamware_ros2_chassis.fake_backend import FakeBackend


class VirtualClock:
    """Time moves only through ``advance`` / ``sleep``, in control-period steps."""

    def __init__(self, period_sec: float = 0.05) -> None:
        self._now = 0.0
        self.period_sec = period_sec
        self._due: list = []
        self._seq = itertools.count()
        self._periodic: list = []

    def now(self) -> float:
        return self._now

    def sleep(self, seconds: float) -> None:
        self.advance(seconds)

    def schedule(self, delay_sec: float, fn: Callable[[], None]) -> None:
        heapq.heappush(self._due, (self._now + delay_sec, next(self._seq), fn))

    def on_step(self, fn: Callable[[], None]) -> None:
        self._periodic.append(fn)

    def advance(self, seconds: float) -> None:
        end = self._now + max(0.0, seconds)
        while self._now < end - 1e-12:
            step_end = min(end, self._now + self.period_sec)
            while self._due and self._due[0][0] <= step_end + 1e-12:
                when, _, fn = heapq.heappop(self._due)
                self._now = max(self._now, when)
                fn()
            if self._now >= end - 1e-12:
                break
            self._now = max(self._now, step_end)
            for fn in list(self._periodic):
                fn()


class Facade:
    def __init__(self, tmp_path) -> None:
        self.clock = VirtualClock()
        self.fake = FakeBackend(self.clock)
        self._map_dir = str(tmp_path / "maps")
        self.core = ChassisCore(self._factory, self.clock)
        self.clock.on_step(self.core.tick)

    def _factory(self, cfg):
        self.clock.period_sec = cfg.control_period_sec
        return self.fake

    # -- 2.1 lifecycle --------------------------------------------------------------
    def init(self, config: Optional[dict] = None) -> dict:
        return self.core.init({"map_dir": self._map_dir, **(config or {})})

    def activate(self):
        return self.core.activate()

    def deactivate(self):
        return self.core.deactivate()

    def shutdown(self):
        return self.core.shutdown()

    def state(self):
        return self.core.state

    def config(self) -> dict:
        return self.core.cfg.as_dict()

    # -- 2.2 time -------------------------------------------------------------------
    def now(self):
        return self.clock.now()

    def advance(self, seconds):
        self.clock.advance(seconds)

    def schedule(self, delay_sec, fn):
        self.clock.schedule(delay_sec, fn)

    # -- 2.3 contract calls ---------------------------------------------------------
    def move(self, **fields):
        return self.core.move(fields)

    def twist(self, linear_x=0.0, linear_y=0.0, linear_z=0.0,
              angular_x=0.0, angular_y=0.0, angular_z=0.0):
        self.core.twist(linear_x, angular_z)

    def odom(self):
        return self.core.odom()

    def scan(self):
        return self.core.scan()

    def imu(self):
        return self.core.imu()

    def health_state(self):
        return self.core.health()

    def navigate(self, x, y, yaw, frame_id="map"):
        return self.core.navigate(x, y, yaw, frame_id)

    def nav_status(self, run_id=""):
        return self.core.nav_status(run_id)

    def nav_cancel(self, run_id=""):
        return self.core.nav_cancel(run_id)

    def set_speed_limit(self, percentage, run_id="", persist=False):
        return self.core.set_speed_limit(percentage, run_id, persist)

    def get_speed_limit(self):
        return self.core.get_speed_limit()

    def adjust_speed(self, direction, run_id="", persist=False):
        return self.core.adjust_speed(direction, run_id, persist)

    def map_pose(self):
        return self.core.map_pose()

    def occupancy_grid(self):
        return self.core.grid()

    def save_map(self, map_id, note=""):
        return self.core.map_call("save_map", map_id, note)

    def load_map(self, map_id, mode="localization", pose=None):
        return self.core.map_call("load_map", map_id, mode, pose)

    def list_maps(self):
        return self.core.map_call("list_maps")

    def delete_map(self, map_id):
        return self.core.map_call("delete_map", map_id)

    def switch_mode(self, mode):
        return self.core.map_call("switch_mode", mode)

    def get_mode(self):
        return self.core.map_call("get_mode")

    def get_pose(self):
        return self.core.map_call("get_pose")

    def pose_estimate(self, x, y, theta, cov_xy=0.0, cov_theta=0.0):
        return self.core.map_call("pose_estimate", x, y, theta, cov_xy, cov_theta)

    def reset_map(self):
        return self.core.map_call("reset_map")

    # -- 2.4 fake chassis controls --------------------------------------------------
    def last_velocity(self):
        return self.fake.last_velocity()

    def velocity_log(self):
        return list(self.fake.velocity_log)

    def fake_set(self, **fields):
        self.fake.set(**fields)

    def fake_finish_navigation(self, success=True):
        self.fake.finish_navigation(success)

    def fake_state(self):
        return self.fake.inspect()
