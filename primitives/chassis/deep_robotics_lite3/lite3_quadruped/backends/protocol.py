# SPDX-License-Identifier: MulanPSL-2.0
"""Lite3 motion host wire layout and posture feedback."""

import math
import struct
from dataclasses import dataclass

VELOCITY = struct.Struct("<IIId")
HEADER = struct.Struct("<III")
# The envelope is packed to 4 bytes. RobotState has native 8-byte alignment.
STATE = struct.Struct("<ii18dI?3xIidi??2x2d")
POLICY_STATE = struct.Struct("<iii4x18dI?3xIidi??2x2d")
# Lite3 Motion Host Communication Interface v1.1.0, appendix 2.2.
STANDING_GAITS = {0, 2, 4, 5, 6, 13}
JOINTS = struct.Struct("<12d")
HANDLE = struct.Struct("<6d")
IMU = struct.Struct("<I9f")
LAYOUTS = {2305: STATE, 2306: JOINTS, 2309: HANDLE, 0x010901: IMU}


@dataclass(frozen=True)
class State:
    yaw_deg: float
    yaw_rate: float
    position: tuple
    velocity: tuple
    is_charging: bool
    error_state: int
    battery_level: float
    ultrasound: float
    basic: int
    gait: int
    motion: int
    policy: int | None
    zero_position_flag: bool

    @property
    def posture(self) -> str:
        if (self.basic, self.gait, self.motion) == (1, 0, 0):
            return "sit"
        if self.basic == 6 and self.gait in STANDING_GAITS and self.motion == 0:
            return "stand"
        return "unknown"

    @property
    def can_move(self) -> bool:
        if self.basic == 16:
            return self.motion == 1 and self.policy in (0, 20)
        return self.basic == 6 and self.gait in STANDING_GAITS and self.motion in (0, 1)


def decode(packet, state_frame_bytes=212):
    if len(packet) < HEADER.size:
        return None
    code, size, kind = HEADER.unpack_from(packet)
    layout = LAYOUTS.get(code)
    if layout is STATE:
        if (
            kind != 1
            or size != len(packet) - HEADER.size
            or len(packet) != state_frame_bytes
        ):
            return None
        if state_frame_bytes == 220:
            layout = POLICY_STATE
    if layout is None or len(packet) != HEADER.size + layout.size:
        return None
    fields = layout.unpack_from(packet, HEADER.size)
    if not all(math.isfinite(v) for v in fields):
        return None
    if layout in (STATE, POLICY_STATE):
        policy = None
        if layout is POLICY_STATE:
            policy = fields[2]
            fields = fields[:2] + fields[3:]
        return State(
            fields[4],
            fields[7],
            fields[11:14],
            fields[17:20],
            fields[21],
            fields[22],
            fields[24],
            fields[-1],
            basic=fields[0],
            gait=fields[1],
            motion=fields[23],
            policy=policy,
            zero_position_flag=fields[27],
        )
    return code, fields


def velocity_packets(x, y, yaw):
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        raise ValueError("non-finite velocity")
    return tuple(
        VELOCITY.pack(code, 8, 1, value)
        for code, value in ((320, x), (325, y), (321, -yaw))
    )
