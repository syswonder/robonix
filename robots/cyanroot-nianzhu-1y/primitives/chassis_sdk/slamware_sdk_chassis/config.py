"""Configuration loading and validation.

Defaults and per-key checks live in defaults.yaml; this module only applies
them, plus the few rules that relate two keys (spec rule C1).
"""

import math
from pathlib import Path

import yaml

TABLE_FILE = Path(__file__).with_name("defaults.yaml")


class ConfigError(ValueError):
    """A configuration value is invalid; the message names the key."""


def table():
    return yaml.safe_load(TABLE_FILE.read_text(encoding="utf-8"))


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _check(key, value, check):
    if check == "positive_or_null" and value is None:
        return value
    if check in ("positive", "positive_or_null"):
        if _is_number(value) and value > 0:
            return float(value)
        raise ConfigError(f"{key}: must be a finite number > 0, got {value!r}")
    if check == "percent":
        if _is_number(value) and 0 < value <= 100:
            return float(value)
        raise ConfigError(f"{key}: must be a number in (0, 100], got {value!r}")
    if check == "name":
        if isinstance(value, str) and value.strip():
            return value
        raise ConfigError(f"{key}: must be a non-empty string, got {value!r}")
    if check == "path":
        if isinstance(value, str):
            return value
        raise ConfigError(f"{key}: must be a string, got {value!r}")
    if check.startswith("choice:"):
        options = check.split(":", 1)[1].split(",")
        if value in options:
            return value
        raise ConfigError(f"{key}: must be one of {options}, got {value!r}")
    raise ConfigError(f"{key}: unknown check {check!r} in {TABLE_FILE.name}")


def _require(ok, message):
    if not ok:
        raise ConfigError(message)


def validate(overrides=None):
    """Return the effective configuration, or raise ConfigError."""
    rows = table()
    overrides = dict(overrides or {})
    unknown = sorted(set(overrides) - set(rows))
    _require(not unknown, f"unknown configuration key(s): {', '.join(unknown)}")
    cfg = {}
    for key, row in rows.items():
        cfg[key] = _check(key, overrides.get(key, row["default"]), row["check"])
    _require(cfg["default_move_duration_sec"] <= cfg["max_move_duration_sec"],
             "default_move_duration_sec must be <= max_move_duration_sec")
    _require(cfg["nav_min_percentage"] <= cfg["nav_default_percentage"],
             "nav_min_percentage must be <= nav_default_percentage")
    _require(cfg["scan_range_min_m"] < cfg["scan_range_max_m"],
             "scan_range_min_m must be < scan_range_max_m")
    return cfg
