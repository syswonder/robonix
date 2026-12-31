# SPDX-License-Identifier: MulanPSL-2.0
"""Shared LinkerHand L20 wire protocol: 16 control axes, normalization, faults.

Everything above the backend speaks normalized [0, 1] units per axis
(position 1 = flexed/contracted, speed/torque 1 = max); the backend speaks the
raw 0..255 vector values of the `linkerbot-hand` SDK. The vendor does not
document raw position direction (its percent normalization is explicitly not a
physical calibration), so per-axis polarity lives in INVERTED_AXES and is
calibrated against hardware; speed and torque limits are never inverted.
"""
from __future__ import annotations

# Control-axis layout, in SDK/firmware order (index 0..15 = 16-value vector
# order). (name, finger, type, joint_index, description). Endpoint semantics
# follow JointInfo.msg: bend 0=extended/1=flexed, sway 0=toward pinky
# (ulnar)/1=toward thumb (radial), oppose 0=neutral/1=full opposition.
AXES = [
    ("thumb_rotation", "thumb", "oppose", 0, "Thumb CMC yaw/opposition: 0=neutral, 1=full opposition"),
    ("thumb_roll", "thumb", "other", 0, "Thumb CMC roll: 0 and 1 are the two end stops (see polarity table in README)"),
    ("thumb_root", "thumb", "bend", 1, "Thumb CMC pitch (root flexion): 0=extended, 1=flexed"),
    ("thumb_tip", "thumb", "bend", 2, "Thumb MCP flexion (+DIP mimic): 0=extended, 1=flexed"),
    ("index_abd", "index", "sway", 0, "Index MCP abduction: 0=toward pinky, 1=toward thumb"),
    ("index_root", "index", "bend", 1, "Index MCP flexion: 0=extended, 1=flexed"),
    ("index_tip", "index", "bend", 2, "Index PIP flexion: 0=extended, 1=flexed"),
    ("middle_abd", "middle", "sway", 0, "Middle MCP abduction: 0=toward pinky, 1=toward thumb"),
    ("middle_root", "middle", "bend", 1, "Middle MCP flexion: 0=extended, 1=flexed"),
    ("middle_tip", "middle", "bend", 2, "Middle PIP flexion: 0=extended, 1=flexed"),
    ("ring_abd", "ring", "sway", 0, "Ring MCP abduction: 0=toward pinky, 1=toward thumb"),
    ("ring_root", "ring", "bend", 1, "Ring MCP flexion: 0=extended, 1=flexed"),
    ("ring_tip", "ring", "bend", 2, "Ring PIP flexion: 0=extended, 1=flexed"),
    ("pinky_abd", "pinky", "sway", 0, "Pinky MCP abduction: 0=toward pinky, 1=toward thumb"),
    ("pinky_root", "pinky", "bend", 1, "Pinky MCP flexion: 0=extended, 1=flexed"),
    ("pinky_tip", "pinky", "bend", 2, "Pinky PIP flexion: 0=extended, 1=flexed"),
]
AXIS_NAMES = [a[0] for a in AXES]
AXIS_INDEX = {name: i for i, name in enumerate(AXIS_NAMES)}
NUM_AXES = len(AXES)

# Axis indices grouped by (finger, type), in AXES order. move_finger and the
# finger-level limit calls write one value across the whole group.
FINGER_GROUPS: dict[tuple[str, str], list[int]] = {}
for _idx, (_name, _finger, _type, _ji, _desc) in enumerate(AXES):
    FINGER_GROUPS.setdefault((_finger, _type), []).append(_idx)

# Axes whose raw direction is reversed relative to the default convention
# (default: pos 0 -> raw 0, pos 1 -> raw 255; listed axes: pos 0 -> raw 255,
# pos 1 -> raw 0). Calibrated on a RIGHT L20 only (firmware 1.0.18, 2026-12-29):
# every bend axis has raw 255 = extended, raw 0 = flexed, the opposite of the
# contract's bend 0 = extended; the four sway axes have raw 255 = toward thumb
# (radial), matching the contract, so they are not listed. The thumb rotation
# (oppose) and roll axes keep the uncalibrated default (raw 255 = position 1).
# A LEFT hand may mirror the sway/oppose polarity; the backend logs a warning
# when side=left until left-hand polarity is verified on hardware.
INVERTED_AXES: frozenset[str] = frozenset({
    "thumb_root", "thumb_tip",
    "index_root", "index_tip",
    "middle_root", "middle_tip",
    "ring_root", "ring_tip",
    "pinky_root", "pinky_tip",
})

_RAW_MAX = 255


def clamp01(value: float) -> float:
    return 0.0 if value < 0.0 else (1.0 if value > 1.0 else value)


def pos_to_raw(idx: int, pos: float) -> int:
    """Normalized position [0,1] (1=flexed) for axis `idx` -> firmware 0..255."""
    raw = int(round(clamp01(pos) * _RAW_MAX))
    return _RAW_MAX - raw if AXES[idx][0] in INVERTED_AXES else raw


def raw_to_pos(idx: int, raw: float) -> float:
    """Firmware 0..255 for axis `idx` -> normalized position [0,1] (1=flexed)."""
    norm = clamp01(float(raw) / _RAW_MAX)
    return 1.0 - norm if AXES[idx][0] in INVERTED_AXES else norm


def limit_to_raw(value: float) -> int:
    """Normalized speed/torque limit [0,1] (1=max) -> firmware 0..255."""
    return int(round(clamp01(value) * _RAW_MAX))


def raw_to_limit(raw: float) -> float:
    """Firmware 0..255 speed/torque -> normalized [0,1] (1=max)."""
    return clamp01(float(raw) / _RAW_MAX)


def decode_faults(statuses) -> list[str]:
    """Format per-axis SDK fault code tuples as contract fault strings.

    `statuses` is `FaultSample.fault_statuses` from the linkerbot-hand SDK:
    one tuple of decoded code names per axis in joint order (empty = healthy).
    Raises ValueError unless there is one tuple per axis.
    """
    if len(statuses) != NUM_AXES:
        raise ValueError(f"fault reply has {len(statuses)} statuses, expected {NUM_AXES}")
    out = []
    for name, codes in zip(AXIS_NAMES, statuses):
        codes = tuple(str(c) for c in codes)
        if not codes:
            continue
        out.append(f"{name}: {', '.join(codes)}")
    return out
