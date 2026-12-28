"""Backend interface between the contract layer and the device side.

The contract layer (motion, navigation, map, sensors) only talks to a
``ChassisBackend``. Two implementations exist:

* ``fake_backend.FakeBackend`` -- an in-process stand-in for the vendor
  ROS 2 node, used by the tests and by ``backend: fake`` deployments.
* the ROS 2 topic backend -- talks to the vendor ROS 2 SDK node over its
  topics and services (added by the ROS 2 topic layer).

Every method may raise ``BackendError``; the contract layer turns that into a
reply (spec rule L5). Methods are synchronous and return quickly.
"""
from __future__ import annotations

import abc
import dataclasses
import math
from typing import List, Optional, Tuple


class BackendError(RuntimeError):
    """The device side cannot serve a request (disconnected, refused, ...)."""


@dataclasses.dataclass(frozen=True)
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


@dataclasses.dataclass(frozen=True)
class OdomSample:
    """Planar pose in the odom frame plus body-frame velocity."""
    pose: Pose2D
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


@dataclasses.dataclass(frozen=True)
class HealthSample:
    """Unknown numbers are -1. ``estop`` is None when it cannot be observed."""
    battery_percent: float = -1.0
    voltage: float = -1.0
    charging: bool = False
    remaining_s: int = -1
    estop: Optional[bool] = None
    faults: Tuple[str, ...] = ()


@dataclasses.dataclass(frozen=True)
class ImuSample:
    """``orientation`` (x, y, z, w) is None when the device does not report it."""
    orientation: Optional[Tuple[float, float, float, float]]
    angular_velocity: Tuple[float, float, float]
    linear_acceleration: Tuple[float, float, float]


@dataclasses.dataclass(frozen=True)
class GridSample:
    """Occupancy grid in the map frame; cells row-major, -1 unknown, 0..100."""
    resolution: float
    width: int
    height: int
    origin_x: float
    origin_y: float
    data: Tuple[int, ...]


# One raw laser return: (angle in rad, range in m, valid flag).
ScanPoint = Tuple[float, float, bool]


class NavState:
    """Device-side state of the current navigation action."""
    IDLE = "idle"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"


class ChassisBackend(abc.ABC):
    @abc.abstractmethod
    def connected(self) -> bool:
        """True while the device side is reachable. Never raises."""

    # -- motion -----------------------------------------------------------
    @abc.abstractmethod
    def send_velocity(self, vx: float, vy: float, wz: float) -> None:
        """Command a body velocity (m/s, m/s, rad/s). Already bounded."""

    @abc.abstractmethod
    def stop(self) -> None:
        """Zero velocity plus whatever brake the device offers."""

    # -- sensing ----------------------------------------------------------
    @abc.abstractmethod
    def odom(self) -> Optional[OdomSample]:
        """Latest odometry, or None if none received yet."""

    @abc.abstractmethod
    def health(self) -> HealthSample:
        """Current health; unknown fields at their defaults."""

    @abc.abstractmethod
    def scan_points(self) -> Optional[List[ScanPoint]]:
        """Latest raw laser returns, or None."""

    @abc.abstractmethod
    def imu(self) -> Optional[ImuSample]:
        """Latest inertial sample, or None."""

    # -- navigation (device planner) ----------------------------------------
    @abc.abstractmethod
    def nav_max_mps(self) -> Optional[float]:
        """Navigation speed ceiling reported by the device, or None."""

    @abc.abstractmethod
    def move_to(self, goal: Pose2D, speed_mps: float) -> None:
        """Start a device-planned move to ``goal`` (map frame)."""

    @abc.abstractmethod
    def set_nav_speed(self, speed_mps: float) -> None:
        """Change the speed of the running navigation action."""

    @abc.abstractmethod
    def cancel_action(self) -> None:
        """Cancel the current navigation action (idempotent)."""

    @abc.abstractmethod
    def nav_state(self) -> str:
        """One of the ``NavState`` values for the latest action."""

    # -- map ----------------------------------------------------------------
    @abc.abstractmethod
    def map_pose(self) -> Optional[Pose2D]:
        """Robot pose in the map frame, or None."""

    @abc.abstractmethod
    def grid(self) -> Optional[GridSample]:
        """Live occupancy grid, or None."""

    @abc.abstractmethod
    def get_map_bytes(self) -> bytes:
        """Export the live map as an opaque blob."""

    @abc.abstractmethod
    def set_map_bytes(self, blob: bytes, pose: Optional[Pose2D]) -> None:
        """Replace the live map; seed ``pose`` when given."""

    @abc.abstractmethod
    def set_pose(self, pose: Pose2D) -> None:
        """Seed localization with a map-frame pose."""

    @abc.abstractmethod
    def clear_map(self) -> None:
        """Clear the live map."""

    @abc.abstractmethod
    def set_mapping(self, enabled: bool) -> None:
        """Mapping (True) or localization (False)."""

    @abc.abstractmethod
    def mapping_enabled(self) -> bool:
        """Whether the device is in mapping mode."""


def finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and not isinstance(v, bool)
               and math.isfinite(v) for v in values)


def wrap_angle(angle: float) -> float:
    """Angle in (-pi, pi]."""
    wrapped = math.atan2(math.sin(angle), math.cos(angle))
    return math.pi if wrapped <= -math.pi else wrapped
