# SPDX-License-Identifier: Apache-2.0
"""Read-only collection of Jetson thermal zones and INA3221 power rails.

This module only opens files for reading under the configured sysfs root.
It never writes to sysfs, never changes power modes or clocks, and never
starts external processes. Any file that is missing or unparsable yields
the "unknown" value (-1) for that field instead of an exception.
"""
from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path

from .config import (
    INA3221_HWMON_GLOB,
    THERMAL_DIR,
    THERMAL_UNAVAILABLE,
    THERMAL_ZONE_GLOB,
    UNKNOWN,
    Settings,
)

# sysfs attributes are short; cap reads so a bad file cannot stall us.
_MAX_ATTR_BYTES = 256
_LABEL_RE = re.compile(r"^in(\d+)_label$")


@dataclass(frozen=True)
class Reading:
    """Plain mirror of the standard SensorReading message."""

    name: str
    temp_c: float = UNKNOWN
    voltage: float = UNKNOWN
    current_a: float = UNKNOWN
    battery_percent: float = UNKNOWN


@dataclass(frozen=True)
class Snapshot:
    """Plain mirror of the standard HealthState message."""

    voltage: float = UNKNOWN
    charging: bool = False
    remaining_s: int = -1
    readings: list[Reading] = field(default_factory=list)


def _read_text(path: Path) -> str | None:
    try:
        with open(path, "r", encoding="ascii", errors="replace") as fh:
            return fh.read(_MAX_ATTR_BYTES).strip()
    except OSError:
        return None


def _read_int(path: Path) -> int | None:
    text = _read_text(path)
    if text is None:
        return None
    try:
        return int(text)
    except ValueError:
        return None


def _index(path: Path, prefix: str) -> int:
    suffix = path.name[len(prefix):]
    return int(suffix) if suffix.isdigit() else 1 << 30


def read_thermal(settings: Settings) -> list[Reading]:
    """One reading per whitelisted thermal zone, ordered by zone number.

    Zones whose temperature is unreadable or outside the plausibility window
    are kept with temp_c = -1. When no zone yields a usable temperature
    (including a missing thermal directory) a THERMAL_UNAVAILABLE marker is
    appended so the condition is visible.
    """
    base = Path(settings.sysfs_root) / THERMAL_DIR
    zones = sorted(base.glob(THERMAL_ZONE_GLOB), key=lambda p: _index(p, "thermal_zone"))

    readings: list[Reading] = []
    seen: set[str] = set()
    for zone in zones:
        zone_type = _read_text(zone / "type")
        if not zone_type:
            continue
        if not zone_type.lower().startswith(settings.thermal_prefixes):
            continue
        name = zone_type if zone_type not in seen else f"{zone_type}@{zone.name}"
        seen.add(name)

        temp_c = UNKNOWN
        milli = _read_int(zone / "temp")
        if milli is not None:
            value = milli / 1000.0
            if settings.temp_min_c <= value <= settings.temp_max_c:
                temp_c = value
        readings.append(Reading(name=name, temp_c=temp_c))

    if not any(r.temp_c != UNKNOWN for r in readings):
        readings.append(Reading(name=THERMAL_UNAVAILABLE))
    return readings


def _scaled(path: Path) -> float:
    raw = _read_int(path)
    return UNKNOWN if raw is None else raw / 1000.0


def read_power(settings: Settings) -> list[Reading]:
    """One reading per labelled INA3221 rail; empty when there is no monitor.

    A channel N is a rail when both `in<N>_label` and `curr<N>_input` exist:
    bus voltage `in<N>_input` is in mV and current `curr<N>_input` in mA.
    Channels without a matching current file (for example a summation
    channel) are not rails and are skipped.
    """
    root = Path(settings.sysfs_root)
    readings: list[Reading] = []
    for hwmon in sorted(root.glob(INA3221_HWMON_GLOB)):
        labels = []
        for label_file in hwmon.glob("in*_label"):
            match = _LABEL_RE.match(label_file.name)
            if match:
                labels.append((int(match.group(1)), label_file))
        for channel, label_file in sorted(labels):
            current_file = hwmon / f"curr{channel}_input"
            if not current_file.exists():
                continue
            label = _read_text(label_file)
            if not label:
                continue
            readings.append(
                Reading(
                    name=label,
                    voltage=_scaled(hwmon / f"in{channel}_input"),
                    current_a=_scaled(current_file),
                )
            )
    return readings


def snapshot(settings: Settings) -> Snapshot:
    """Collect one HealthState-equivalent frame. Jetson has no battery."""
    power = read_power(settings)
    voltage = next((r.voltage for r in power if r.name == settings.input_rail), UNKNOWN)
    return Snapshot(
        voltage=voltage,
        charging=False,
        remaining_s=-1,
        readings=read_thermal(settings) + power,
    )
