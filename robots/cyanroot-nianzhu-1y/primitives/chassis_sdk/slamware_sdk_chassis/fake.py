"""Fake chassis backend and a virtual clock, for tests and hardware-free runs.

The fake integrates commanded velocities over the clock's time, so odometry
and the map pose follow the motion. It never touches a network or a device.
Its starting state is described in spec/BEHAVIOR.md section 2.4.
"""

import heapq
import itertools
import json
import math

from .backend import (NAV_FAILED, NAV_RUNNING, NAV_SUCCESS, Backend, BackendError,
                      Grid, HealthSample, ImuSample, Odometry)

GRID_SIZE = 20
GRID_RESOLUTION = 0.25
ROOM_HALF_WIDTH_M = 2.5
SETTABLE = {"estop", "battery_percent", "voltage", "charging", "faults",
            "connected", "scan_points", "nav_max_mps"}


class VirtualClock:
    """Deterministic clock: sleep() advances time and fires due callbacks,
    including ones scheduled while an outer sleep is in progress."""

    def __init__(self):
        self._now = 0.0
        self._queue = []
        self._order = itertools.count()

    def now(self):
        return self._now

    def call_at(self, when, fn):
        heapq.heappush(self._queue, (when, next(self._order), fn))

    def schedule(self, delay_sec, fn):
        self.call_at(self._now + delay_sec, fn)

    def every(self, period, fn):
        def tick():
            fn()
            self.call_at(self._now + period, tick)
        self.call_at(self._now + period, tick)

    def sleep(self, seconds):
        target = self._now + max(0.0, seconds)
        while self._queue and self._queue[0][0] <= target + 1e-12:
            when, _, fn = heapq.heappop(self._queue)
            self._now = max(self._now, when)
            fn()
        self._now = max(self._now, target)


def _room_scan():
    points = []
    for degree in range(360):
        angle = math.radians(degree) - math.pi
        distance = ROOM_HALF_WIDTH_M / max(abs(math.cos(angle)), abs(math.sin(angle)))
        points.append((angle, distance, True))
    return points


def _room_grid():
    data = []
    for row in range(GRID_SIZE):
        for col in range(GRID_SIZE):
            border = row in (0, GRID_SIZE - 1) or col in (0, GRID_SIZE - 1)
            data.append(100 if border else 0)
    origin = -GRID_SIZE * GRID_RESOLUTION / 2
    return Grid(GRID_RESOLUTION, GRID_SIZE, GRID_SIZE, origin, origin, data)


def _compose(a, b):
    """Pose a applied to pose b (x, y, theta)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def _inverse(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return (-c * p[0] - s * p[1], s * p[0] - c * p[1], -p[2])


class FakeChassis(Backend):
    def __init__(self, clock):
        self.clock = clock
        self.connected = True
        self.estop = False
        self.battery_percent = 80.0
        self.voltage = None
        self.charging = False
        self.faults = []
        self.scan_points_value = _room_scan()
        self.nav_max_mps = 0.5
        self.velocity = (0.0, 0.0)
        self.velocity_log = []
        self.stop_calls = 0
        self.pose = (0.0, 0.0, 0.0)            # odom frame
        self.map_offset = (0.0, 0.0, 0.0)      # map <- odom
        self.grid = _room_grid()
        self.mode = "localization"
        self.nav_goal = None
        self.nav_speed = 0.0
        self.nav_result = None
        self._stamp = clock.now()

    # -- fake controls -----------------------------------------------------

    def set(self, **fields):
        unknown = set(fields) - SETTABLE
        if unknown:
            raise TypeError(f"unknown fake chassis fields: {sorted(unknown)}")
        for key, value in fields.items():
            setattr(self, "scan_points_value" if key == "scan_points" else key, value)

    def finish_navigation(self, success=True):
        self.nav_result = NAV_SUCCESS if success else NAV_FAILED

    def state(self):
        return {"nav_goal": self.nav_goal, "nav_speed_mps": self.nav_speed,
                "map_mode": self.mode, "map_pose": self._map_pose(),
                "stop_calls": self.stop_calls}

    # -- internals ---------------------------------------------------------

    def _check(self):
        if not self.connected:
            raise BackendError("fake chassis is disconnected")

    def _integrate(self):
        now = self.clock.now()
        dt, self._stamp = now - self._stamp, now
        v, w = self.velocity
        x, y, yaw = self.pose
        if dt <= 0 or (v == 0.0 and w == 0.0):
            return
        if abs(w) < 1e-12:
            x, y = x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw)
        else:
            x += v / w * (math.sin(yaw + w * dt) - math.sin(yaw))
            y -= v / w * (math.cos(yaw + w * dt) - math.cos(yaw))
        self.pose = (x, y, yaw + w * dt)

    def _command(self, v, w):
        self._integrate()
        self.velocity = (v, w)
        self.velocity_log.append((self.clock.now(), v, 0.0, w))

    def _map_pose(self):
        self._integrate()
        return _compose(self.map_offset, self.pose)

    # -- Backend -----------------------------------------------------------

    def connect(self, config):
        self._check()

    def disconnect(self):
        pass

    def set_velocity(self, linear_x, angular_z):
        self._check()
        self._command(float(linear_x), float(angular_z))

    def stop(self):
        self._check()
        self.stop_calls += 1
        self._command(0.0, 0.0)

    def estop_engaged(self):
        self._check()
        return self.estop

    def odometry(self):
        self._check()
        self._integrate()
        v, w = self.velocity
        return Odometry(*self.pose, vx=v, vy=0.0, wz=w)

    def scan_points(self):
        self._check()
        return list(self.scan_points_value)

    def imu(self):
        self._check()
        return ImuSample((0.0, 0.0, self.velocity[1]), (0.0, 0.0, 9.81))

    def health(self):
        self._check()
        return HealthSample(self.battery_percent, self.voltage, self.charging,
                            None, self.estop, list(self.faults))

    def nav_max_speed(self):
        self._check()
        return self.nav_max_mps

    def nav_start(self, x, y, yaw, speed_mps):
        self._check()
        self.nav_goal, self.nav_speed, self.nav_result = (x, y, yaw), speed_mps, None

    def nav_set_speed(self, speed_mps):
        self._check()
        self.nav_speed = speed_mps

    def nav_poll(self):
        self._check()
        if self.nav_goal is None:
            return NAV_FAILED
        if self.nav_result is None:
            return NAV_RUNNING
        result, self.nav_goal = self.nav_result, None
        return result

    def nav_cancel(self):
        self._check()
        self.nav_goal, self.nav_result = None, None

    def map_pose(self):
        self._check()
        return self._map_pose()

    def map_grid(self):
        self._check()
        return self.grid

    def map_export(self):
        self._check()
        return json.dumps(self.grid.__dict__).encode()

    def map_import(self, artifact):
        self._check()
        self.grid = Grid(**json.loads(artifact.decode()))

    def map_mode(self):
        self._check()
        return self.mode

    def map_set_mode(self, mode):
        self._check()
        self.mode = mode

    def map_set_pose(self, x, y, theta, cov_xy, cov_theta):
        self._check()
        self._integrate()
        self.map_offset = _compose((x, y, theta), _inverse(self.pose))

    def map_reset(self):
        self._check()
        self._integrate()
        self.map_offset = _inverse(self.pose)
        self.grid = Grid(self.grid.resolution, self.grid.width, self.grid.height,
                         self.grid.origin_x, self.grid.origin_y,
                         [-1] * (self.grid.width * self.grid.height))
