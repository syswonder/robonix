"""Configuration parsing and safety validation for Lite3 backends."""

from __future__ import annotations

import math
import os
import re
from collections.abc import Mapping
from dataclasses import dataclass
from ipaddress import IPv4Address
from typing import Any


class ConfigError(ValueError):
    pass


HARDWARE_ONLY_KEYS = (
    "target_ip",
    "target_port",
    "local_ip",
    "local_port",
    "app_port",
    "state_frame_bytes",
    "allow_initial_stand_from_zero_state",
    "initial_stand_basic_state",
)


@dataclass(frozen=True)
class RuntimeConfig:
    backend: str
    odom_topic: str
    twist_in_topic: str
    sentinel_timeout_s: float
    speed: float
    angular_speed: float
    duration: float
    tolerance: float
    raw: dict[str, Any]


def positive_number(name: str, value: Any) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ConfigError(f"{name} must be a number") from exc
    if isinstance(value, bool) or not math.isfinite(number) or number <= 0:
        raise ConfigError(f"{name} must be finite and positive")
    return number


def _validate_network(raw: dict[str, Any]) -> None:
    if "local_ip" in raw:
        raw["local_ip"] = str(IPv4Address(str(raw["local_ip"])))
    if "target_ip" in raw:
        try:
            addr = IPv4Address(str(raw["target_ip"]))
            raw["target_ip"] = str(addr)
            if addr.is_unspecified or addr.is_multicast or int(addr) == 0xFFFFFFFF:
                raise ValueError("expected a unicast address")
        except ValueError as exc:
            raise ConfigError("target_ip must be an IPv4 address") from exc
    for key in ("target_port", "local_port", "app_port"):
        if key in raw:
            port = str(raw[key])
            if not re.fullmatch("[0-9]{1,5}", port) or not 1 <= int(port) <= 65535:
                raise ConfigError(f"invalid {key}")
            raw[key] = int(port)
    if raw.get("local_port", 43897) == raw.get("app_port", 43899):
        raise ConfigError("local_port and app_port must differ")


def parse_config(source: Mapping[str, Any] | None) -> RuntimeConfig:
    raw = dict(source or {})
    modes = [raw["backend"]] if "backend" in raw else []
    modes.extend(
        os.environ[k]
        for k in ("LITE3_BACKEND", "ROBONIX_LITE3_MODE")
        if k in os.environ
    )
    choices = {str(mode).strip().lower() for mode in modes}
    if len(choices) > 1:
        raise ConfigError("backend, LITE3_BACKEND and ROBONIX_LITE3_MODE disagree")
    backend = next(iter(choices), "hardware")
    if backend not in {"hardware", "simulation"}:
        raise ConfigError("backend must be 'hardware' or 'simulation'")

    if backend == "simulation":
        forbidden = [
            key
            for key in HARDWARE_ONLY_KEYS
            if key in raw and raw[key] not in (None, "")
        ]
        if forbidden:
            raise ConfigError(
                "simulation backend refuses hardware network settings: "
                + ", ".join(sorted(forbidden))
            )

    else:
        _validate_network(raw)
        if "initial_stand_basic_state" in raw or raw.get("allow_initial_stand_from_zero_state", False) is not False:
            raise ConfigError("initial stand overrides are unsupported, verify posture first")
        if raw.get("state_frame_bytes", 212) not in (212, 220):
            raise ConfigError("state_frame_bytes must be 212 or 220")

    if not isinstance(raw.get("publish_odom_tf", True), bool):
        raise ConfigError("publish_odom_tf must be a boolean")

    for key in ("odom_rate_hz", "cmd_timeout_s"):
        if key in raw:
            raw[key] = positive_number(key, raw[key])
    if not isinstance(raw.get("use_sim_time", False), bool):
        raise ConfigError("use_sim_time must be a boolean")
    if backend == "hardware" and raw.get("use_sim_time"):
        raise ConfigError("hardware requires a wall clock")
    for key in ("odom_frame", "base_frame"):
        if key in raw and (
            not isinstance(raw[key], str)
            or not raw[key].strip()
            or raw[key].startswith("/")
        ):
            raise ConfigError(f"invalid {key}")
    if raw.get("odom_frame", "odom") == raw.get("base_frame", "base_link"):
        raise ConfigError("odometry frames must differ")

    def topic(key, value):
        if not isinstance(value, str) or not re.fullmatch(
            r"/?[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*", value
        ):
            raise ConfigError(f"invalid {key}")
        return value

    odom_topic = topic(
        "odom_topic", raw.get("odom_topic", os.environ.get("LITE3_ODOM_TOPIC", "/odom"))
    )
    twist_in_topic = topic(
        "twist_in_topic",
        raw.get("twist_in_topic", os.environ.get("LITE3_CMD_VEL_TOPIC", "/cmd_vel")),
    )
    if odom_topic.lstrip("/") == twist_in_topic.lstrip("/"):
        raise ConfigError("odom_topic and twist_in_topic must differ")
    timeout = positive_number("sentinel_timeout_s", raw.get("sentinel_timeout_s", 30.0))

    sensors = raw.get("health_topics", {})
    if not isinstance(sensors, Mapping):
        raise ConfigError("health_topics must be a mapping")
    for key, spec in sensors.items():
        if (
            not isinstance(key, str)
            or not re.fullmatch(r"[A-Za-z0-9_]+", key)
            or not isinstance(spec, Mapping)
            or spec.get("type") not in ("PointCloud2", "Imu", "CameraInfo")
            or not isinstance(spec.get("topic"), str)
            or not spec["topic"].startswith("/")
        ):
            raise ConfigError(f"invalid health topic for {key}")
        topic(key, spec["topic"])
    if "audio_bridge_port" in raw and (
        type(raw["audio_bridge_port"]) is not int
        or not 1 <= raw["audio_bridge_port"] <= 65535
    ):
        raise ConfigError("invalid audio_bridge_port")
    if "audio_card" in raw and not isinstance(raw["audio_card"], str):
        raise ConfigError("invalid audio_card")

    if raw.get("cmd_timeout_s", 0.5) < 0.2:
        raise ConfigError("cmd_timeout_s must allow at least two 10 Hz commands")

    def setting(key, default):
        return positive_number(key, os.environ.get(key, default))

    return RuntimeConfig(
        backend=backend,
        odom_topic=odom_topic,
        twist_in_topic=twist_in_topic,
        sentinel_timeout_s=timeout,
        speed=setting("LITE3_QUADRUPED_SPEED_MPS", 0.2),
        angular_speed=setting("LITE3_QUADRUPED_ANG_SPEED_RPS", 0.6),
        duration=setting("LITE3_QUADRUPED_CMD_DURATION_SEC", 1.0),
        tolerance=setting("LITE3_ROTATE_TOLERANCE_DEG", 3.0),
        raw=raw,
    )
