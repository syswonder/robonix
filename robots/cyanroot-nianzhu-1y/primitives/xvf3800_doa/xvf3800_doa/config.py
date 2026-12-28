# SPDX-License-Identifier: Apache-2.0
"""Configuration keys, defaults, limits, and fixed internal constants.

Config arrives as a dict through the Robonix Driver INIT command. Unknown keys
are ignored so a deployment can carry keys meant for other tooling.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

# Fixed internal constants (not configurable; listed in the README).
RING_S = 5.0          # history kept for the windowed statistics
RECHECK_S = 1.0       # how often a missing host tool is looked for again
READ_TIMEOUT_S = 1.0  # one host-tool read may take at most this long

SOURCES = ("xvf_host", "fake_fixed", "fake_sweep", "fake_silent")

# key -> (default, minimum, maximum); None bounds are unchecked.
NUMERIC_LIMITS = {
    "beat_s": (0.15, 0.05, 2.0),
    "spread_window_s": (0.5, 0.05, RING_S),
    "median_window_s": (2.0, 0.05, RING_S),
    "fake_azimuth_deg": (90.0, None, None),
}


@dataclass(frozen=True)
class Config:
    xvf_host_path: str = "xvf_host"
    beat_s: float = NUMERIC_LIMITS["beat_s"][0]
    zero_offset_deg: float | None = None
    azimuth_sign: int = 1
    spread_window_s: float = NUMERIC_LIMITS["spread_window_s"][0]
    median_window_s: float = NUMERIC_LIMITS["median_window_s"][0]
    source: str = "xvf_host"
    fake_azimuth_deg: float = NUMERIC_LIMITS["fake_azimuth_deg"][0]

    @property
    def calibrated(self) -> bool:
        return self.zero_offset_deg is not None


def _finite(key: str, value) -> float:
    try:
        v = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{key}: expected a number, got {value!r}") from None
    if not math.isfinite(v):
        raise ValueError(f"{key}: must be finite, got {value!r}")
    return v


def parse_config(raw: dict | None) -> Config:
    """Validate a raw config dict; raise ValueError naming the bad key."""
    raw = dict(raw or {})
    out: dict = {}
    for key, (_default, lo, hi) in NUMERIC_LIMITS.items():
        if raw.get(key) is None:
            continue
        v = _finite(key, raw[key])
        if (lo is not None and v < lo) or (hi is not None and v > hi):
            raise ValueError(f"{key}: {v} outside [{lo}, {hi}]")
        out[key] = v
    if raw.get("zero_offset_deg") is not None:
        out["zero_offset_deg"] = _finite("zero_offset_deg", raw["zero_offset_deg"])
    if raw.get("azimuth_sign") is not None:
        sign = _finite("azimuth_sign", raw["azimuth_sign"])
        if sign not in (1.0, -1.0):
            raise ValueError(f"azimuth_sign: must be 1 or -1, got {raw['azimuth_sign']!r}")
        out["azimuth_sign"] = int(sign)
    if raw.get("xvf_host_path") is not None:
        path = str(raw["xvf_host_path"]).strip()
        if not path:
            raise ValueError("xvf_host_path: must not be empty")
        out["xvf_host_path"] = path
    if raw.get("source") is not None:
        if raw["source"] not in SOURCES:
            raise ValueError(f"source: must be one of {SOURCES}, got {raw['source']!r}")
        out["source"] = raw["source"]
    return Config(**out)
