# SPDX-License-Identifier: MulanPSL-2.0
"""Shared LinkerHand O6 wire protocol: axes, normalization, Modbus framing.

Everything above the transport backends speaks normalized [0, 1] units per
axis (position 1 = flexed, speed/torque 1 = max); everything below speaks the
firmware's raw values. Position polarity is inverted (raw 255 = extended,
raw 0 = fully flexed); speed and torque are not.
"""
from __future__ import annotations

import struct

AXIS_NAMES = [
    "thumb_cmc_pitch",
    "thumb_cmc_yaw",
    "index_mcp_pitch",
    "middle_mcp_pitch",
    "ring_mcp_pitch",
    "pinky_mcp_pitch",
]
NUM_AXES = len(AXIS_NAMES)

# Control-axis layout, in firmware order (index 0..5 = frame byte order).
# (name, finger, type, joint_index, description). Endpoint semantics follow
# JointInfo.msg: bend 0=extended/1=flexed, oppose 0=neutral/1=full opposition.
AXES = [
    ("thumb_cmc_pitch", "thumb", "bend", 0, "Thumb CMC flexion: 0=open, 1=closed"),
    ("thumb_cmc_yaw", "thumb", "oppose", 0, "Thumb CMC opposition/abduction: 0=neutral, 1=full opposition"),
    ("index_mcp_pitch", "index", "bend", 0, "Index MCP flexion: 0=open, 1=closed"),
    ("middle_mcp_pitch", "middle", "bend", 0, "Middle MCP flexion: 0=open, 1=closed"),
    ("ring_mcp_pitch", "ring", "bend", 0, "Ring MCP flexion: 0=open, 1=closed"),
    ("pinky_mcp_pitch", "pinky", "bend", 0, "Pinky MCP flexion: 0=open, 1=closed"),
]
_NAMES = [a[0] for a in AXES]

# CAN arbitration ids / Modbus slave ids per hand side.
HAND_IDS = {"right": 0x27, "left": 0x28}

# O6 Modbus register map (input registers FC 0x04, holding registers FC 0x10).
REG_ANGLE = 0
REG_TORQUE = 6
REG_SPEED = 12
REG_TEMP = 18
REG_FAULT = 24
REG_DOF = 30
REG_MODEL = 31
REG_DIRECTION = 38

# O6 motor fault codes: 0 = normal.
FAULT_MEANINGS = {
    1: "current overload",
    2: "over-temperature",
    3: "encoder error",
    4: "over/under-voltage",
}

_RAW_MIN, _RAW_MAX = 0, 255


def clamp01(value: float) -> float:
    return 0.0 if value < 0.0 else (1.0 if value > 1.0 else value)


def pos_to_raw(value: float) -> int:
    """Normalized position [0,1] (1=flexed) -> firmware 0..255 (255=extended)."""
    return int(round((1.0 - clamp01(value)) * (_RAW_MAX - _RAW_MIN) + _RAW_MIN))


def raw_to_pos(raw: float) -> float:
    """Firmware 0..255 (255=extended) -> normalized position [0,1] (1=flexed)."""
    return clamp01(1.0 - (float(raw) - _RAW_MIN) / (_RAW_MAX - _RAW_MIN))


def limit_to_raw(value: float) -> int:
    """Normalized speed/torque limit [0,1] (1=max) -> firmware 0..255."""
    return int(round(clamp01(value) * (_RAW_MAX - _RAW_MIN) + _RAW_MIN))


def raw_to_limit(raw: float) -> float:
    """Firmware 0..255 speed/torque -> normalized [0,1] (1=max)."""
    return clamp01((float(raw) - _RAW_MIN) / (_RAW_MAX - _RAW_MIN))


def decode_faults(raw6) -> list[str]:
    """Decode per-axis fault codes into contract fault strings.

    Raises ValueError when `raw6` does not hold one code per axis. Unknown
    non-zero codes are reported verbatim.
    """
    if len(raw6) != NUM_AXES:
        raise ValueError(f"fault reply has {len(raw6)} codes, expected {NUM_AXES}")
    out = []
    for name, code in zip(_NAMES, raw6):
        code = int(code)
        if code == 0:
            continue
        meaning = FAULT_MEANINGS.get(code)
        if meaning is None:
            out.append(f"{name}: motor fault code {code}")
        else:
            out.append(f"{name}: motor fault code {code} ({meaning})")
    return out


def modbus_crc16(data: bytes) -> bytes:
    """Modbus RTU CRC16, returned low byte first (wire order)."""
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ 0xA001 if value & 1 else value >> 1
    return struct.pack("<H", value)


def build_fc10_frame(slave_id: int, start_addr: int, values: list[int]) -> bytes:
    """Build a Modbus RTU FC 0x10 (write multiple holding registers) frame."""
    values = [int(v) & 0xFFFF for v in values]
    payload = b"".join(v.to_bytes(2, "big") for v in values)
    body = (
        bytes([int(slave_id) & 0xFF, 0x10])
        + (int(start_addr) & 0xFFFF).to_bytes(2, "big")
        + len(values).to_bytes(2, "big")
        + bytes([len(payload)])
        + payload
    )
    return body + modbus_crc16(body)
