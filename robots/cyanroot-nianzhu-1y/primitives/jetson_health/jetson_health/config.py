# SPDX-License-Identifier: Apache-2.0
"""Runtime configuration: defaults, validation, and fixed sysfs layout rules.

Every tunable lives in DEFAULTS and is documented in config.spec. The reader
modules only consume a validated Settings object, so a rule change touches
this file (and config.spec) only.
"""
from __future__ import annotations

from dataclasses import dataclass

# Tunables accepted from the package `config:` mapping.
DEFAULTS = {
    # Filesystem root that contains `sys/`. Tests point it at a fake tree.
    "sysfs_root": "/",
    # A thermal zone is reported when its lower-cased `type` starts with one
    # of these prefixes. `tj` is the junction-temperature zone (the maximum
    # over the SoC's on-die sensors).
    "thermal_prefixes": ["cpu", "gpu", "soc", "tj"],
    # Readings outside this window are treated as "sensor not available"
    # (temp_c = -1), e.g. the -256 C value Orin reports for powered-off CV
    # clusters.
    "temp_min_c": -40.0,
    "temp_max_c": 150.0,
    # Interval between frames on the health/stream contract.
    "stream_period_s": 1.0,
    # Power-monitor rail whose bus voltage becomes HealthState.voltage.
    "input_rail": "VDD_IN",
}

# Fixed sysfs layout (kernel ABI, not user tunables). Paths are relative to
# sysfs_root.
THERMAL_DIR = "sys/class/thermal"
THERMAL_ZONE_GLOB = "thermal_zone*"
INA3221_HWMON_GLOB = "sys/bus/i2c/drivers/ina3221/*/hwmon/hwmon*"

# Marker reading emitted when no thermal zone produced a usable temperature,
# so an empty or broken thermal tree is visible to consumers.
THERMAL_UNAVAILABLE = "thermal_unavailable"

# Value the standard health messages use for "unknown / not available".
UNKNOWN = -1.0

MIN_STREAM_PERIOD_S = 0.05


class ConfigError(ValueError):
    """Raised when the supplied config mapping is invalid."""


@dataclass(frozen=True)
class Settings:
    sysfs_root: str
    thermal_prefixes: tuple[str, ...]
    temp_min_c: float
    temp_max_c: float
    stream_period_s: float
    input_rail: str


def _number(cfg: dict, key: str) -> float:
    value = cfg[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{key} must be a number, got {value!r}")
    return float(value)


def _text(cfg: dict, key: str) -> str:
    value = cfg[key]
    if not isinstance(value, str) or not value.strip():
        raise ConfigError(f"{key} must be a non-empty string, got {value!r}")
    return value.strip()


def _prefixes(value) -> tuple[str, ...]:
    if isinstance(value, str):
        value = value.split(",")
    if not isinstance(value, (list, tuple)):
        raise ConfigError(f"thermal_prefixes must be a list of strings, got {value!r}")
    items = []
    for item in value:
        if not isinstance(item, str) or not item.strip():
            raise ConfigError(f"thermal_prefixes entries must be non-empty strings, got {item!r}")
        items.append(item.strip().lower())
    if not items:
        raise ConfigError("thermal_prefixes must not be empty")
    return tuple(items)


def load_settings(cfg: dict | None) -> tuple[Settings, list[str]]:
    """Merge `cfg` over DEFAULTS and validate.

    Returns (settings, unknown_keys). Unknown keys are reported rather than
    rejected so a deployer typo shows up in the log without blocking startup.
    """
    cfg = dict(cfg or {})
    unknown = sorted(k for k in cfg if k not in DEFAULTS)
    merged = {**DEFAULTS, **{k: v for k, v in cfg.items() if k in DEFAULTS}}

    settings = Settings(
        sysfs_root=_text(merged, "sysfs_root"),
        thermal_prefixes=_prefixes(merged["thermal_prefixes"]),
        temp_min_c=_number(merged, "temp_min_c"),
        temp_max_c=_number(merged, "temp_max_c"),
        stream_period_s=_number(merged, "stream_period_s"),
        input_rail=_text(merged, "input_rail"),
    )
    if settings.temp_min_c >= settings.temp_max_c:
        raise ConfigError("temp_min_c must be lower than temp_max_c")
    if settings.stream_period_s < MIN_STREAM_PERIOD_S:
        raise ConfigError(f"stream_period_s must be at least {MIN_STREAM_PERIOD_S}")
    return settings, unknown
