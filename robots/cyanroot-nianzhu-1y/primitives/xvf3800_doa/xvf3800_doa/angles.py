# SPDX-License-Identifier: Apache-2.0
"""Angle normalisation and circular statistics, all in degrees."""
from __future__ import annotations

import math


def wrap180(deg: float) -> float:
    """Map any angle into (-180, 180]."""
    a = math.fmod(deg, 360.0)
    if a > 180.0:
        a -= 360.0
    elif a <= -180.0:
        a += 360.0
    return a + 0.0  # turn -0.0 into 0.0


def wrap360(deg: float) -> float:
    """Map any angle into [0, 360)."""
    a = math.fmod(deg, 360.0)
    if a < 0.0:
        a += 360.0
    if a >= 360.0:  # -1e-15 + 360.0 rounds to 360.0
        a -= 360.0
    return a + 0.0


def to_bearing(raw_deg: float, zero_offset_deg: float, sign: int) -> float:
    """Chip azimuth -> robot bearing, left positive (REP-103), in (-180, 180]."""
    return wrap180(sign * (raw_deg - zero_offset_deg))


def arc(a: float, b: float) -> float:
    """Shortest arc between two angles, in [0, 180]."""
    return abs(wrap180(a - b))


def circular_std(angles: list[float]) -> float | None:
    """Circular standard deviation sqrt(-2 ln R); None for fewer than 2 angles."""
    if len(angles) < 2:
        return None
    s = sum(math.sin(math.radians(a)) for a in angles)
    c = sum(math.cos(math.radians(a)) for a in angles)
    r = min(1.0, max(math.hypot(s, c) / len(angles), 1e-12))
    return math.degrees(math.sqrt(-2.0 * math.log(r))) + 0.0  # R == 1 gives -0.0


def circular_median(angles: list[float]) -> float | None:
    """Sample circular median: the sample with the smallest summed arc to all
    others (first one on ties), in (-180, 180]. None for no angles."""
    if not angles:
        return None
    best = min(angles, key=lambda m: sum(arc(m, a) for a in angles))
    return wrap180(best)
