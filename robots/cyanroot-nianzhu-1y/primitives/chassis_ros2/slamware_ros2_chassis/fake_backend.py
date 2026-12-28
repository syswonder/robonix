"""In-process stand-in for the vendor ROS 2 node (spec section 2.4).

Connects to nothing. Commanded velocities are integrated over the injected
clock; the map frame starts aligned with the odom frame. Tests inject faults
through ``set``; navigation goals stay running until ``finish_navigation``.
"""
from __future__ import annotations

import json
import math
from typing import List, Optional

from .backend import (BackendError, ChassisBackend, GridSample, HealthSample, ImuSample,
                      NavState, OdomSample, Pose2D, ScanPoint)

_BLOB_MAGIC = b"FAKEMAP1"
_GRID_SIDE = 20
_GRID_RESOLUTION = 0.1
_KEEP = object()


def _compose(a: Pose2D, b: Pose2D) -> Pose2D:
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return Pose2D(a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.yaw + b.yaw)


def _inverse(p: Pose2D) -> Pose2D:
    c, s = math.cos(p.yaw), math.sin(p.yaw)
    return Pose2D(-(c * p.x + s * p.y), s * p.x - c * p.y, -p.yaw)


def _initial_cells() -> List[int]:
    cells = [-1] * (_GRID_SIDE * _GRID_SIDE)
    for i in range(_GRID_SIDE):          # one known free row and one wall row
        cells[i] = 0
        cells[_GRID_SIDE + i] = 100
    return cells


class FakeBackend(ChassisBackend):
    def __init__(self, clock) -> None:
        self._clock = clock
        self._last = clock.now()
        self._odom = Pose2D()
        self._offset = Pose2D()            # map pose = offset composed with odom pose
        self._cmd = (0.0, 0.0, 0.0)
        self.velocity_log: List[tuple] = []
        self.stop_calls = 0
        self._connected = True
        self._health = HealthSample(battery_percent=80.0, estop=False)
        self._nav_max: Optional[float] = 0.5
        self._points: List[ScanPoint] = [(math.radians(a), 2.0, True)
                                         for a in range(-180, 180, 5)]
        self._goal: Optional[Pose2D] = None
        self._nav_speed = 0.0
        self._nav_state = NavState.IDLE
        self._mapping = False
        self._cells = _initial_cells()

    # -- test controls --------------------------------------------------------------
    def set(self, estop=_KEEP, battery_percent=_KEEP, voltage=_KEEP, charging=_KEEP,
            faults=_KEEP, connected=_KEEP, scan_points=_KEEP, nav_max_mps=_KEEP) -> None:
        self._advance()
        h = self._health
        pick = lambda new, old: old if new is _KEEP else new  # noqa: E731
        self._health = HealthSample(
            battery_percent=pick(battery_percent, h.battery_percent),
            voltage=pick(voltage, h.voltage), charging=pick(charging, h.charging),
            remaining_s=h.remaining_s, estop=pick(estop, h.estop),
            faults=tuple(pick(faults, h.faults)))
        self._connected = pick(connected, self._connected)
        self._points = [tuple(p) for p in pick(scan_points, self._points)]
        self._nav_max = pick(nav_max_mps, self._nav_max)

    def finish_navigation(self, success: bool = True) -> None:
        if self._nav_state != NavState.RUNNING:
            return
        self._advance()
        if success:
            self._offset = _compose(self._goal, _inverse(self._odom))
        self._nav_state = NavState.SUCCEEDED if success else NavState.FAILED

    def inspect(self) -> dict:
        self._advance()
        pose = self._map_pose()
        running = self._nav_state == NavState.RUNNING
        return {"nav_goal": (self._goal.x, self._goal.y, self._goal.yaw) if running else None,
                "nav_speed_mps": self._nav_speed,
                "map_mode": "mapping" if self._mapping else "localization",
                "map_pose": (pose.x, pose.y, pose.yaw), "stop_calls": self.stop_calls}

    def last_velocity(self) -> tuple:
        return self.velocity_log[-1][1:] if self.velocity_log else (0.0, 0.0, 0.0)

    # -- ChassisBackend -------------------------------------------------------------
    def connected(self) -> bool:
        return self._connected

    def send_velocity(self, vx: float, vy: float, wz: float) -> None:
        self._require()
        self._command((vx, vy, wz))

    def stop(self) -> None:
        self._require()
        self.stop_calls += 1
        self._command((0.0, 0.0, 0.0))

    def odom(self) -> Optional[OdomSample]:
        self._require()
        self._advance()
        vx, vy, wz = self._effective_cmd()
        return OdomSample(self._odom, vx, vy, wz)

    def health(self) -> HealthSample:
        self._require()
        return self._health

    def scan_points(self) -> Optional[List[ScanPoint]]:
        self._require()
        return list(self._points)

    def imu(self) -> Optional[ImuSample]:
        self._require()
        return ImuSample(None, (0.0, 0.0, self._effective_cmd()[2]), (0.0, 0.0, 9.81))

    def nav_max_mps(self) -> Optional[float]:
        self._require()
        return self._nav_max

    def move_to(self, goal: Pose2D, speed_mps: float) -> None:
        self._require()
        self._goal, self._nav_speed, self._nav_state = goal, speed_mps, NavState.RUNNING

    def set_nav_speed(self, speed_mps: float) -> None:
        self._require()
        self._nav_speed = speed_mps

    def cancel_action(self) -> None:
        self._require()
        if self._nav_state == NavState.RUNNING:
            self._nav_state = NavState.CANCELLED

    def nav_state(self) -> str:
        self._require()
        return self._nav_state

    def map_pose(self) -> Optional[Pose2D]:
        self._require()
        return self._map_pose()

    def grid(self) -> Optional[GridSample]:
        self._require()
        half = _GRID_SIDE * _GRID_RESOLUTION / 2
        return GridSample(_GRID_RESOLUTION, _GRID_SIDE, _GRID_SIDE, -half, -half,
                          tuple(self._cells))

    def get_map_bytes(self) -> bytes:
        self._require()
        return _BLOB_MAGIC + json.dumps(self._cells).encode()

    def set_map_bytes(self, blob: bytes, pose: Optional[Pose2D]) -> None:
        self._require()
        if not blob.startswith(_BLOB_MAGIC):
            raise BackendError("not a map from this device")
        self._cells = json.loads(blob[len(_BLOB_MAGIC):])
        if pose is not None:
            self.set_pose(pose)

    def set_pose(self, pose: Pose2D) -> None:
        self._require()
        self._advance()
        self._offset = _compose(pose, _inverse(self._odom))

    def clear_map(self) -> None:
        self._require()
        self._cells = [-1] * len(self._cells)

    def set_mapping(self, enabled: bool) -> None:
        self._require()
        self._mapping = enabled

    def mapping_enabled(self) -> bool:
        self._require()
        return self._mapping

    # -- internals ------------------------------------------------------------------
    def _require(self) -> None:
        if not self._connected:
            raise BackendError("fake chassis disconnected")

    def _command(self, cmd: tuple) -> None:
        self._advance()
        self._cmd = cmd
        self.velocity_log.append((self._clock.now(),) + cmd)

    def _effective_cmd(self) -> tuple:
        return (0.0, 0.0, 0.0) if self._health.estop or not self._connected else self._cmd

    def _advance(self) -> None:
        now = self._clock.now()
        dt, self._last = now - self._last, now
        vx, vy, wz = self._effective_cmd()
        if dt <= 0 or vx == vy == wz == 0.0:
            return
        p = self._odom
        mid = p.yaw + wz * dt / 2.0
        self._odom = Pose2D(p.x + (vx * math.cos(mid) - vy * math.sin(mid)) * dt,
                            p.y + (vx * math.sin(mid) + vy * math.cos(mid)) * dt,
                            p.yaw + wz * dt)

    def _map_pose(self) -> Pose2D:
        self._advance()
        return _compose(self._offset, self._odom)
