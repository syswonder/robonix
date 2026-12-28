# SPDX-License-Identifier: MulanPSL-2.0
"""Request validation for the hand contracts (hardware-independent).

Every rule here is a REJECTION, never a clamp or coercion, mirroring
capabilities/primitive/hand/*.v1.toml:

  * move_joint / set_joint_*_limits : JointValue[] by JointInfo.name
      - empty request, unknown name, duplicate name,
        value non-finite or outside [0,1]
  * move_finger / set_finger_*_limits : FingerValue[] by (finger, type)
      - empty request, finger == "", type outside the closed set
        {bend, sway, oppose, other}, (finger, type) not provided by this
        hand, duplicate pair, value non-finite or outside [0,1]

Inputs are duck-typed (`.name`/`.value` or `.finger`/`.type`/`.value`) so
this module imports without the generated protobuf stubs and is unit-testable
on a machine with no hand attached.
"""
from __future__ import annotations

import math
from typing import Iterable, Mapping, Sequence

MOTION_TYPES = ("bend", "sway", "oppose", "other")
_MOTION_TYPE_SET = frozenset(MOTION_TYPES)


def validate_normalized(value: object, what: str) -> float:
    """Return `value` as float if it is a finite number in [0,1]; else raise."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{what} must be a number, got {value!r}")
    v = float(value)
    if not math.isfinite(v):
        raise ValueError(f"{what} must be finite, got {value!r}")
    if v < 0.0 or v > 1.0:
        raise ValueError(f"{what}={v} is outside [0,1] (rejected, not clamped)")
    return v


def overlay_joint(
    items: Sequence, known_names: Iterable[str]
) -> dict[str, float]:
    """Validate JointValue[] (or limits) -> {axis_name: normalized_value}."""
    names = set(known_names)
    items = list(items)
    if not items:
        raise ValueError("empty request: no axes listed")
    updates: dict[str, float] = {}
    for item in items:
        name = item.name
        if name not in names:
            raise ValueError(
                f"unknown axis name {name!r} (known: {', '.join(sorted(names))})"
            )
        if name in updates:
            raise ValueError(f"duplicate axis name {name!r}")
        updates[name] = validate_normalized(item.value, f"axis {name!r} value")
    return updates


def overlay_finger(
    items: Sequence, pairs: Mapping[tuple[str, str], object]
) -> dict[tuple[str, str], float]:
    """Validate FingerValue[] (or limits) -> {(finger, type): normalized_value}."""
    items = list(items)
    if not items:
        raise ValueError("empty request: no (finger, type) pairs listed")
    updates: dict[tuple[str, str], float] = {}
    for item in items:
        finger = item.finger
        ftype = item.type
        if finger == "":
            raise ValueError(
                "finger must not be empty; non-finger-mapped axes are driven "
                "by name via move_joint / set_joint_*_limits"
            )
        if ftype not in _MOTION_TYPE_SET:
            raise ValueError(
                f"unsupported type {ftype!r}; expected one of "
                f"{', '.join(MOTION_TYPES)}"
            )
        key = (finger, ftype)
        if key not in pairs:
            supported = ", ".join(
                f"({f}, {t})" for f, t in sorted(pairs)
            )
            raise ValueError(
                f"finger motion ({finger!r}, {ftype!r}) is not provided by "
                f"this hand (supported: {supported})"
            )
        if key in updates:
            raise ValueError(f"duplicate finger motion ({finger!r}, {ftype!r})")
        updates[key] = validate_normalized(
            item.value, f"finger motion ({finger!r}, {ftype!r}) value"
        )
    return updates
