# SPDX-License-Identifier: MulanPSL-2.0
"""Safe static gestures expressed in the hand contract's (finger, type) groups.

The skill never addresses individual axes by name: each pose entry targets a
standard hand-contract motion group — a ``(finger, type)`` pair as defined by
JointInfo (finger in thumb/index/middle/ring/pinky, type in
bend/sway/oppose/other) — sent through ``hand/move_finger``. Values are
normalized [0, 1] with the contract semantics: bend/oppose 0 = extended/neutral,
1 = flexed/full opposition.

Poses mirror the generic six-axis hand_pose skill: deliberately conservative
(thumb stays neutral, finger bends stay inside 0..0.8). Static pose vectors
command only ``bend`` groups and ``(thumb, oppose)``; optional ``sway`` and
``other`` groups are used only by the finger-dance trajectory and reset by
``rest_pose``. The required groups are validated against ``hand/info`` at
activation, so the same gestures work on any hand that reports them.
"""
from __future__ import annotations

import math
from collections.abc import Iterable, Mapping

# (finger, type) motion groups addressed by this skill.
THUMB_OPPOSE = ("thumb", "oppose")
THUMB_BEND = ("thumb", "bend")
FINGER_BENDS = (
    ("index", "bend"),
    ("middle", "bend"),
    ("ring", "bend"),
    ("pinky", "bend"),
)
REQUIRED_PAIRS = (THUMB_OPPOSE, THUMB_BEND) + FINGER_BENDS

# Optional groups this skill may animate when hand/info reports them (L20
# reports all of these). Sway is neutral at its midpoint; the thumb roll
# "other" group defines 0 and 1 as its two end stops, so its mid-travel 0.5 is
# the safe rest value.
SWAY_NEUTRAL = 0.5
THUMB_ROLL_REST = 0.5
OPTIONAL_SWAY_PAIRS = (
    ("index", "sway"),
    ("middle", "sway"),
    ("ring", "sway"),
    ("pinky", "sway"),
)
THUMB_ROLL = ("thumb", "other")
OPTIONAL_GROUPS = OPTIONAL_SWAY_PAIRS + (THUMB_ROLL,)


def _pose(
    thumb_bend: float,
    index: float,
    middle: float,
    ring: float,
    pinky: float,
) -> dict[tuple[str, str], float]:
    """Build a full pose over REQUIRED_PAIRS; thumb opposition stays neutral."""
    return {
        THUMB_OPPOSE: 0.0,
        THUMB_BEND: thumb_bend,
        ("index", "bend"): index,
        ("middle", "bend"): middle,
        ("ring", "bend"): ring,
        ("pinky", "bend"): pinky,
    }


POSES: dict[str, dict[tuple[str, str], float]] = {
    "open": _pose(0.0, 0.0, 0.0, 0.0, 0.0),
    "fist": _pose(0.2, 0.8, 0.8, 0.8, 0.8),
    "point": _pose(0.15, 0.0, 0.8, 0.8, 0.8),
    "peace": _pose(0.15, 0.0, 0.0, 0.8, 0.8),
    "three": _pose(0.15, 0.0, 0.0, 0.0, 0.8),
    "four": _pose(0.8, 0.0, 0.0, 0.0, 0.0),
    "thumbs_up": _pose(0.0, 0.8, 0.8, 0.8, 0.8),
    "six": _pose(0.0, 0.8, 0.8, 0.8, 0.0),
    "claw": _pose(0.2, 0.4, 0.4, 0.4, 0.4),
    "relaxed": _pose(0.1, 0.3, 0.3, 0.3, 0.3),
}

OPEN_POSE: dict[tuple[str, str], float] = dict(POSES["open"])


def rest_pose(pairs: Iterable[tuple[str, str]]) -> dict[tuple[str, str], float]:
    """Return safe neutral targets for every group this skill may drive.

    Required bend/oppose groups reset to 0. Available sway groups reset to
    their midpoint (0.5) and an available thumb roll group resets to its
    mid-travel (0.5, between its two defined end stops); any other groups
    reported by hand/info are left untouched.
    """
    have = {(str(f), str(t)) for f, t in pairs if f}
    pose = dict(OPEN_POSE)
    for pair in OPTIONAL_SWAY_PAIRS:
        if pair in have:
            pose[pair] = SWAY_NEUTRAL
    if THUMB_ROLL in have:
        pose[THUMB_ROLL] = THUMB_ROLL_REST
    return pose


ALIASES: dict[str, str] = {
    "paper": "open",
    "rock": "fist",
    "scissors": "peace",
    "victory": "peace",
    "two": "peace",
    "five": "open",
    "one": "point",
    "thumb_up": "thumbs_up",
    "like": "thumbs_up",
    "shaka": "six",
    "phone": "six",
    "call_me": "six",
    "half_grip": "claw",
    "rest": "relaxed",
}

GESTURE_NAMES = tuple(POSES)
ALIAS_NAMES = tuple(ALIASES)

# Count demonstration: one through five fingers, with the hand reopening
# immediately after each pose before the next one.
COUNT_SEQUENCE = ("point", "peace", "three", "four", "open")

DEFAULT_HOLD_S = 2.0
MAX_HOLD_S = 10.0


def resolve_gesture(name: str) -> str:
    """Validate a user gesture name and return its canonical pose name.

    Accepts canonical names and documented aliases, case-insensitively, with
    optional surrounding whitespace. Raises ValueError on anything else.
    """
    key = (name or "").strip().lower().replace("-", "_").replace(" ", "_")
    key = ALIASES.get(key, key)
    if key not in POSES:
        supported = ", ".join(GESTURE_NAMES + ALIAS_NAMES)
        raise ValueError(f"unknown gesture {name!r}; supported: {supported}")
    return key


def pose_vector(name: str) -> dict[tuple[str, str], float]:
    """Return a copy of the (finger, type) pose for ``name`` (alias-aware)."""
    return dict(POSES[resolve_gesture(name)])


def parse_hold_s(text: str | None) -> float:
    """Parse the optional hold duration: empty -> default, else a positive
    float clamped to MAX_HOLD_S. Raises ValueError for non-numeric/<=0."""
    s = (text or "").strip()
    if not s:
        return DEFAULT_HOLD_S
    try:
        value = float(s)
    except ValueError as exc:
        raise ValueError(f"hold_s must be a number, got {text!r}") from exc
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"hold_s must be positive, got {value}")
    return min(value, MAX_HOLD_S)


def validate_layout(pairs: Iterable[tuple[str, str]]) -> frozenset[tuple[str, str]]:
    """Validate the (finger, type) groups reported by hand/info.

    Requires every group any pose addresses (REQUIRED_PAIRS). Extra groups
    such as ``sway`` or ``other`` are ignored and hold position. Returns the
    set of available pairs; raises ValueError when a required group is missing.
    """
    have = {(str(f), str(t)) for f, t in pairs if f}
    missing = [p for p in REQUIRED_PAIRS if p not in have]
    if missing:
        listed = ", ".join(f"({f}, {t})" for f, t in sorted(have)) or "none"
        wanted = ", ".join(f"({f}, {t})" for f, t in missing)
        raise ValueError(
            f"hand layout is missing required (finger, type) group(s): {wanted} "
            f"(hand/info reports: {listed})"
        )
    return frozenset(have)


def validate_pose(pose: Mapping[tuple[str, str], float]) -> None:
    """Validate that a pose covers exactly REQUIRED_PAIRS, each finite and
    within [0, 1]."""
    missing = [p for p in REQUIRED_PAIRS if p not in pose]
    extra = sorted(set(pose) - set(REQUIRED_PAIRS))
    if missing or extra:
        parts = []
        if missing:
            parts.append("missing " + ", ".join(map(str, missing)))
        if extra:
            parts.append("unexpected " + ", ".join(map(str, extra)))
        raise ValueError(f"invalid pose groups: {'; '.join(parts)}")
    for pair in REQUIRED_PAIRS:
        value = pose[pair]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"pose value {pair!r} must be a number, got {value!r}")
        f = float(value)
        if not math.isfinite(f) or not 0.0 <= f <= 1.0:
            raise ValueError(
                f"pose value {pair!r}={value!r} outside normalized [0, 1]"
            )
