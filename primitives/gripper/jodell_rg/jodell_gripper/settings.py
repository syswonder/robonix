# SPDX-License-Identifier: MulanPSL-2.0
"""Deployment configuration for the gripper primitive (see ``config.spec``)."""

from __future__ import annotations

from dataclasses import dataclass, fields
import math

# Single-finger grip force range in N, manual A.1 table 2.1.
FORCE_RANGE_N = {
    "RG52-050": (3.0, 50.0),
    "RG75-300": (40.0, 300.0),
}
BAUDS = (9600, 19200, 38400, 57600, 115200)


def number(value, label):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{label} must be a finite number")
    return float(value)


def byte(value, label):
    if type(value) is not int or not 0 <= value <= 255:
        raise ValueError(f"{label} must be an integer in 0..255")
    return value


def setting(relative, default, label):
    """A contract relative setting as a device byte: 0 is the configured default."""
    if not isinstance(relative, float) or not 0.0 <= relative <= 1.0:
        raise ValueError(f"{label} must be in [0, 1], got {relative}")
    return default if relative == 0.0 else round(relative * 255)


@dataclass(frozen=True)
class Settings:
    """Validated primitive configuration. Unknown keys are errors, not ignored."""

    model: str
    width_calibration: tuple
    port: str = "/dev/ttyUSB0"
    baud: int = 115200
    slave: int = 9
    reply_timeout_s: float = 0.3
    rate_hz: float = 10.0
    force: int = 48
    speed: int = 64
    activate_on_start: bool = False
    topic_prefix: str = "/jodell_gripper"

    @classmethod
    def parse(cls, cfg):
        cfg = dict(cfg or {})
        unknown = set(cfg) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f"unknown config keys: {sorted(unknown)}")
        for key in ("model", "width_calibration"):
            if key not in cfg:
                raise ValueError(f"{key} is required")
        cfg["width_calibration"] = calibration(cfg["width_calibration"])
        s = cls(**cfg)
        if s.model not in FORCE_RANGE_N:
            raise ValueError(f"model must be one of {sorted(FORCE_RANGE_N)}")
        if not isinstance(s.port, str) or not s.port:
            raise ValueError("port must be a device path")
        if s.baud not in BAUDS:
            raise ValueError(f"baud must be one of {BAUDS}")
        if type(s.slave) is not int or not 1 <= s.slave <= 247:
            raise ValueError("slave must be a Modbus address in 1..247")
        if not 0 < number(s.reply_timeout_s, "reply_timeout_s") <= 2:
            raise ValueError("reply_timeout_s must be in (0, 2]")
        # The gripper raises a comms fault after 1 s without a request.
        if not 1 < number(s.rate_hz, "rate_hz") <= 50:
            raise ValueError("rate_hz must be in (1, 50]")
        byte(s.force, "force")
        byte(s.speed, "speed")
        if type(s.activate_on_start) is not bool:
            raise ValueError("activate_on_start must be true or false")
        if not isinstance(s.topic_prefix, str) or not s.topic_prefix.startswith("/") \
                or s.topic_prefix.endswith("/"):
            raise ValueError("topic_prefix must be an absolute ROS name without a trailing /")
        return s

    @property
    def force_range_n(self):
        return FORCE_RANGE_N[self.model]

    def width_of(self, position):
        """Clear width between the fingertips at a device position; the manual says it is linear."""
        (p0, w0), (p1, w1) = self.width_calibration
        return w0 + (w1 - w0) * (position - p0) / (p1 - p0)

    def position_of(self, width):
        (p0, w0), (p1, w1) = self.width_calibration
        return round(p0 + (width - w0) * (p1 - p0) / (w1 - w0))

    @property
    def max_width_m(self):
        return self.width_of(0)

    @property
    def min_width_m(self):
        return max(0.0, self.width_of(255))

    def topic(self, leaf):
        return f"{self.topic_prefix}/{leaf}"


def calibration(points):
    """Two measured ``[position, width_m]`` pairs; the width must shrink as the position grows."""
    if not isinstance(points, (list, tuple)) or len(points) != 2 \
            or not all(isinstance(p, (list, tuple)) and len(p) == 2 for p in points):
        raise ValueError("width_calibration must be two [position, width_m] pairs")
    pairs = tuple((byte(p, "width_calibration position"),
                   number(w, "width_calibration width")) for p, w in points)
    (p0, w0), (p1, w1) = pairs
    if p0 == p1 or (w1 - w0) / (p1 - p0) >= 0 or min(w0, w1) < 0:
        raise ValueError("width_calibration widths must be nonnegative and shrink as the position grows")
    return pairs
