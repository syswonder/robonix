# SPDX-License-Identifier: MulanPSL-2.0
"""Layout-agnostic finger-dance trajectory in (finger, type) motion groups.

Every frame is a set of normalized [0, 1] targets for the standard hand
contract groups: the five finger bend groups and thumb oppose are always
commanded; finger sway and thumb roll are added when ``hand/info`` reports
them. A phased sine wave moves the fingers out of step, producing a rolling
finger wave with thumb (and, on the L20, finger fan and thumb roll) motion.

All targets stay inside deliberately conservative bounds so the dance is a
safe capability showcase, not a force test: finger bends 0..0.8, thumb
bend/oppose 0..0.3, finger sway 0.38..0.62 (neutral 0.5), thumb roll
0.4..0.6 (mid-travel 0.5, between the two end stops the contract defines).
"""
from __future__ import annotations

import math
from collections.abc import Iterable

from .poses import (
    FINGER_BENDS,
    OPTIONAL_SWAY_PAIRS,
    THUMB_BEND,
    THUMB_OPPOSE,
    THUMB_ROLL,
)

DEFAULT_DURATION_S = 3.0
MAX_DURATION_S = 30.0
INTERVAL_S = 0.1
_PERIOD_S = 2.0


def parse_duration_s(text: str | None) -> float:
    """Parse the optional dance duration: empty -> default, else a positive
    float clamped to MAX_DURATION_S. Raises ValueError for non-numeric/<=0."""
    s = (text or "").strip()
    if not s:
        return DEFAULT_DURATION_S
    try:
        value = float(s)
    except ValueError as exc:
        raise ValueError(f"duration_s must be a number, got {text!r}") from exc
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"duration_s must be positive, got {value}")
    return min(value, MAX_DURATION_S)


def total_steps(duration_s: float) -> int:
    """Number of 0.1 s frames needed to cover duration_s (at least one)."""
    return max(1, int(math.ceil(duration_s / INTERVAL_S - 1e-9)))


def _bounded(value: float, lo: float, hi: float) -> float:
    return round(max(lo, min(hi, value)), 4)


def frame(
    step: int, available_pairs: Iterable[tuple[str, str]]
) -> dict[tuple[str, str], float]:
    """Build the normalized target dict for one 0.1 s dance frame.

    Required bend/oppose groups are always present. Optional sway groups and
    ``(thumb, other)`` are included only when present in available_pairs.
    """
    have = {(str(f), str(t)) for f, t in available_pairs if f}
    phase = 2.0 * math.pi * (step * INTERVAL_S) / _PERIOD_S
    targets: dict[tuple[str, str], float] = {
        THUMB_OPPOSE: _bounded(0.15 + 0.15 * math.sin(phase - 2.0), 0.0, 0.3),
        THUMB_BEND: _bounded(0.15 + 0.15 * math.sin(phase + 0.9), 0.0, 0.3),
    }
    for index, pair in enumerate(FINGER_BENDS):
        targets[pair] = _bounded(
            0.4 + 0.4 * math.sin(phase - 0.6 * index), 0.0, 0.8
        )
    if THUMB_ROLL in have:
        targets[THUMB_ROLL] = _bounded(
            0.5 + 0.1 * math.sin(phase + 0.4), 0.4, 0.6
        )
    for index, pair in enumerate(OPTIONAL_SWAY_PAIRS):
        if pair in have:
            targets[pair] = _bounded(
                0.5 + 0.12 * math.sin(phase - 0.5 * index + 1.1),
                0.38,
                0.62,
            )
    return targets
