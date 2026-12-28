"""Backend interface: what the contract layer needs from a chassis.

A backend talks to one chassis (vendor SDK, or the fake chassis used by the
tests). It holds no contract rules; limits, arbitration, and reply formats
live in the contract layer. Every method may raise BackendError (or any
exception); the contract layer turns that into a reply, never a crash.
"""

import abc
from dataclasses import dataclass, field
from typing import List, Optional, Tuple


class BackendError(RuntimeError):
    """The chassis could not be reached or refused the request."""


NAV_RUNNING = "running"
NAV_SUCCESS = "success"
NAV_FAILED = "failed"


@dataclass
class Odometry:
    """Pose in the odom frame and body-frame velocity."""
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float


@dataclass
class ImuSample:
    angular_velocity: Tuple[float, float, float]
    linear_acceleration: Tuple[float, float, float]
    orientation: Optional[Tuple[float, float, float, float]] = None


@dataclass
class HealthSample:
    battery_percent: Optional[float] = None
    voltage: Optional[float] = None
    charging: bool = False
    remaining_s: Optional[int] = None
    estop: bool = False
    faults: List[str] = field(default_factory=list)


@dataclass
class Grid:
    """Occupancy grid; cells are -1 (unknown) or 0..100, row-major."""
    resolution: float
    width: int
    height: int
    origin_x: float
    origin_y: float
    data: List[int]


class Backend(abc.ABC):
    # -- connection --------------------------------------------------------
    @abc.abstractmethod
    def connect(self, config: dict) -> None:
        """Open the connection; raise when the chassis is unreachable."""

    @abc.abstractmethod
    def disconnect(self) -> None:
        """Close the connection; never raises."""

    # -- motion ------------------------------------------------------------
    @abc.abstractmethod
    def set_velocity(self, linear_x: float, angular_z: float) -> None:
        """Command a body velocity (m/s, rad/s) once."""

    @abc.abstractmethod
    def stop(self) -> None:
        """Command zero velocity and engage whatever brake the chassis has."""

    @abc.abstractmethod
    def estop_engaged(self) -> bool:
        """True while the emergency stop is engaged; False if not reported."""

    # -- sensors -----------------------------------------------------------
    @abc.abstractmethod
    def odometry(self) -> Odometry: ...

    @abc.abstractmethod
    def scan_points(self) -> List[Tuple[float, float, bool]]:
        """Raw laser points as (angle_rad, range_m, valid)."""

    @abc.abstractmethod
    def imu(self) -> ImuSample: ...

    @abc.abstractmethod
    def health(self) -> HealthSample: ...

    # -- navigation --------------------------------------------------------
    @abc.abstractmethod
    def nav_max_speed(self) -> Optional[float]:
        """Navigation speed ceiling the chassis reports (m/s), or None."""

    @abc.abstractmethod
    def nav_start(self, x: float, y: float, yaw: float, speed_mps: float) -> None:
        """Start native navigation to a map-frame pose, replacing any goal."""

    @abc.abstractmethod
    def nav_set_speed(self, speed_mps: float) -> None: ...

    @abc.abstractmethod
    def nav_poll(self) -> str:
        """NAV_RUNNING, NAV_SUCCESS, or NAV_FAILED for the current goal."""

    @abc.abstractmethod
    def nav_cancel(self) -> None: ...

    # -- map ---------------------------------------------------------------
    @abc.abstractmethod
    def map_pose(self) -> Tuple[float, float, float]:
        """Robot pose in the map frame: (x, y, theta)."""

    @abc.abstractmethod
    def map_grid(self) -> Grid: ...

    @abc.abstractmethod
    def map_export(self) -> bytes:
        """The live map as an opaque artifact."""

    @abc.abstractmethod
    def map_import(self, artifact: bytes) -> None:
        """Replace the live map with a saved artifact."""

    @abc.abstractmethod
    def map_mode(self) -> str:
        """'mapping' or 'localization'."""

    @abc.abstractmethod
    def map_set_mode(self, mode: str) -> None: ...

    @abc.abstractmethod
    def map_set_pose(self, x: float, y: float, theta: float,
                     cov_xy: float, cov_theta: float) -> None:
        """Seed the map-frame pose; zero covariances mean the default."""

    @abc.abstractmethod
    def map_reset(self) -> None:
        """Clear the live map; saved artifacts are not touched."""
