"""Configuration table: every tunable value, its default and allowed range.

This is the single place where defaults live. Flow code reads the resolved
``Config``; it never hard-codes a limit. Values come from the deployment
manifest entry's ``config:`` map, delivered by Robonix at init time.
"""
from __future__ import annotations

import dataclasses
import ipaddress
import urllib.parse
from typing import Any, Mapping
from zoneinfo import ZoneInfo, ZoneInfoNotFoundError


@dataclasses.dataclass(frozen=True)
class Knob:
    default: Any
    low: float | None = None
    high: float | None = None
    doc: str = ""


KNOBS: dict[str, Knob] = {
    "enabled": Knob(False, doc="declare the tool to Atlas; off = the model never sees it"),
    "backend": Knob("deepseek", doc="deepseek | fake (canned results, no network)"),
    "endpoint": Knob("https://api.deepseek.com/v1/tools/search",
                     doc="search URL; https, or plain http to a loopback host only"),
    "api_key_env": Knob("DEEPSEEK_API_KEY", doc="environment variable that holds the API key"),
    "timeout_s": Knob(3.0, 0.5, 30.0, doc="total time per search, DNS lookup included"),
    "daily_cap": Knob(300, 1, 100000, doc="requests sent per day; the cost ceiling"),
    "timezone": Knob("UTC", doc="IANA zone for the daily reset and for result dates"),
    "result_count": Knob(5, 1, 50, doc="results asked from the backend"),
    "max_query_chars": Knob(128, 1, 128, doc="query is cut to this many characters"),
    "max_text_chars": Knob(600, 200, 4000, doc="whole reply to the model is cut to this length"),
}

BACKENDS = ("deepseek", "fake")


class ConfigError(ValueError):
    pass


class Config:
    """Resolved configuration: defaults overlaid with deployment values."""

    def __init__(self, overrides: Mapping[str, Any] | None = None) -> None:
        values = {k: v.default for k, v in KNOBS.items()}
        for key, value in (overrides or {}).items():
            if key not in KNOBS:
                raise ConfigError(f"unknown config key: {key}")
            values[key] = _check(key, value)
        if values["backend"] not in BACKENDS:
            raise ConfigError(f"backend must be one of {BACKENDS}")
        _check_endpoint(values["endpoint"])
        try:
            self.tz = ZoneInfo(values["timezone"])
        except (ZoneInfoNotFoundError, ValueError) as e:
            raise ConfigError(f"unknown timezone: {values['timezone']}") from e
        self.__dict__.update(values)


def _check(key: str, value: Any) -> Any:
    knob = KNOBS[key]
    want = type(knob.default)
    if want is float and isinstance(value, int) and not isinstance(value, bool):
        value = float(value)
    if type(value) is not want:
        raise ConfigError(f"{key} must be {want.__name__}, got {type(value).__name__}")
    if knob.low is not None and not knob.low <= value <= knob.high:
        raise ConfigError(f"{key}={value} outside [{knob.low}, {knob.high}]")
    return value


def _check_endpoint(url: str) -> None:
    # The API key travels in a header: never send it in clear text off-host.
    parts = urllib.parse.urlsplit(url)
    if parts.scheme == "https" and parts.hostname:
        return
    if parts.scheme == "http" and _is_loopback(parts.hostname or ""):
        return
    raise ConfigError("endpoint must be https (plain http only to a loopback host)")


def _is_loopback(host: str) -> bool:
    if host == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False
