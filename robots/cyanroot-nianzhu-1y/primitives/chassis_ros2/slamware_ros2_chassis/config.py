"""Configuration table: every tunable value, its default and its check.

Shared keys and defaults follow spec/BEHAVIOR.md section 4; the last block is
specific to this package. Flow code reads the resolved ``Config`` and never
hard-codes a limit.

Rows with ``safety=True`` bound how the robot moves. Their defaults are
conservative starting points and must be reviewed for each robot before it
drives on real hardware; users may lower them, raising them is at their own
risk.
"""
from __future__ import annotations

import dataclasses
from typing import Any, Mapping, Optional

from .backend import finite


@dataclasses.dataclass(frozen=True)
class Knob:
    default: Any
    kind: str                      # "positive", "percent", "name", "choice", "positive_or_null"
    safety: bool = False
    choices: tuple = ()


KNOBS: dict[str, Knob] = {
    # spec section 4 ---------------------------------------------------------
    "max_linear_mps": Knob(0.20, "positive", True),
    "max_angular_rps": Knob(0.30, "positive", True),
    "max_forward_m": Knob(2.0, "positive", True),
    "max_rotate_deg": Knob(360.0, "positive", True),
    "default_move_duration_sec": Knob(1.0, "positive", True),
    "max_move_duration_sec": Knob(10.0, "positive", True),
    "twist_timeout_sec": Knob(0.5, "positive", True),
    "control_period_sec": Knob(0.05, "positive"),
    "nav_max_linear_mps": Knob(None, "positive_or_null", True),
    "nav_default_percentage": Knob(50.0, "percent", True),
    "nav_min_percentage": Knob(10.0, "percent", True),
    "nav_step_percentage": Knob(10.0, "percent", True),
    "scan_angle_increment_deg": Knob(1.0, "positive"),
    "scan_range_min_m": Knob(0.05, "positive"),
    "scan_range_max_m": Knob(25.0, "positive"),
    "odom_frame": Knob("odom", "name"),
    "base_frame": Knob("base_link", "name"),
    "map_frame": Knob("map", "name"),
    "laser_frame": Knob("laser", "name"),
    "imu_frame": Knob("imu_link", "name"),
    # this package -----------------------------------------------------------
    "backend": Knob("fake", "choice", choices=("fake", "ros2")),
    "map_dir": Knob("maps", "name"),
    "topic_prefix": Knob("/slamware_chassis", "name"),
    "publish_period_sec": Knob(0.05, "positive"),
    "health_period_sec": Knob(1.0, "positive"),
    "map_period_sec": Knob(1.0, "positive"),
    "scan_period_sec": Knob(0.1, "positive"),
    # vendor ROS 2 node (backend "ros2"); defaults are the node's own defaults
    "vendor_node": Knob("/slamware_ros_sdk_server_node", "name"),
    "vendor_cmd_vel_topic": Knob("/cmd_vel", "name"),
    "vendor_get_map_service": Knob("/sync_get_stcm", "name"),
    "vendor_set_map_service": Knob("/sync_set_stcm", "name"),
    "device_timeout_sec": Knob(1.0, "positive"),
    "connect_timeout_sec": Knob(5.0, "positive"),
    "service_timeout_sec": Knob(5.0, "positive"),
    # judging the end of a navigation run (the vendor node does not report it)
    "nav_goal_tolerance_m": Knob(0.15, "positive"),
    "nav_goal_yaw_tolerance_deg": Knob(10.0, "positive"),
    "nav_still_linear_mps": Knob(0.02, "positive"),
    "nav_still_angular_rps": Knob(0.05, "positive"),
    "nav_settle_sec": Knob(1.0, "positive"),
    "nav_stall_sec": Knob(15.0, "positive"),
}

# Cross-key rules: (key named in the error, check, message).
RELATIONS = (
    ("default_move_duration_sec",
     lambda v: v["default_move_duration_sec"] <= v["max_move_duration_sec"],
     "must not exceed max_move_duration_sec"),
    ("nav_min_percentage",
     lambda v: v["nav_min_percentage"] <= v["nav_default_percentage"],
     "must not exceed nav_default_percentage"),
    ("scan_range_min_m",
     lambda v: v["scan_range_min_m"] < v["scan_range_max_m"],
     "must be below scan_range_max_m"),
)


class ConfigError(ValueError):
    pass


class Config:
    """Resolved configuration: defaults overlaid with deployment values."""

    def __init__(self, overrides: Optional[Mapping[str, Any]] = None) -> None:
        values = {key: knob.default for key, knob in KNOBS.items()}
        for key, value in (overrides or {}).items():
            if key not in KNOBS:
                raise ConfigError(f"unknown configuration key '{key}'")
            values[key] = _check(key, KNOBS[key], value)
        for key, rule, message in RELATIONS:
            if not rule(values):
                raise ConfigError(f"{key} {message}")
        self._values = values

    def __getattr__(self, name: str) -> Any:
        try:
            return self.__dict__["_values"][name]
        except KeyError as exc:
            raise AttributeError(name) from exc

    def as_dict(self) -> dict:
        return dict(self._values)


def _check(key: str, knob: Knob, value: Any) -> Any:
    if knob.kind == "name":
        if not isinstance(value, str) or not value:
            raise ConfigError(f"{key} must be a non-empty string")
        return value
    if knob.kind == "choice":
        if value not in knob.choices:
            raise ConfigError(f"{key} must be one of {', '.join(knob.choices)}")
        return value
    if knob.kind == "positive_or_null" and value is None:
        return None
    if not finite(value) or value <= 0:
        raise ConfigError(f"{key} must be a finite number greater than zero")
    if knob.kind == "percent" and value > 100:
        raise ConfigError(f"{key} must not exceed 100")
    return float(value)
