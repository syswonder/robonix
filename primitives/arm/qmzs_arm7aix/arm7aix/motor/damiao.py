# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping


MOTOR_STATUS_NAMES = {
    0x0: "DISABLED/disabled",
    0x1: "ENABLED/normal",
    0x8: "OVER_VOLTAGE/over-voltage protection",
    0x9: "UNDER_VOLTAGE/under-voltage protection",
    0xA: "OVER_CURRENT/over-current protection",
    0xB: "MOS_OVER_TEMPERATURE/MOS over-temperature protection",
    0xC: "ROTOR_OVER_TEMPERATURE/coil over-temperature protection",
    0xD: "COMMUNICATION_LOST/communication lost protection",
    0xE: "OVERLOAD/overload protection",
}


def motor_status_name(status: int) -> str:
    """Return a readable label for the Damiao feedback status nibble."""
    code = int(status) & 0x0F
    return MOTOR_STATUS_NAMES.get(code, "UNKNOWN_OR_FIRMWARE_SPECIFIC/unmapped or firmware-specific status")


def decode_feedback_telemetry(payload):
    """Decode the status nibble and temperature bytes in a DM MIT feedback frame."""
    data = bytes(payload)
    if len(data) < 6:
        raise ValueError("DM feedback payload must contain at least six bytes")
    status = (data[0] >> 4) & 0x0F
    mos_temperature = int(data[6]) if len(data) >= 8 else None
    coil_temperature = int(data[7]) if len(data) >= 8 else None
    return status, mos_temperature, coil_temperature


@dataclass(frozen=True)
class MotorJointMap:
    name: str
    can_id: int
    master_id: int
    channel: int
    model: str
    sdk_motor_type: str
    direction: float
    zero_offset_rad: float
    gear_ratio: float
    limits: Mapping[str, float]
    gains: Mapping[str, float]
    protocol: Mapping[str, float]

    @classmethod
    def from_config(cls, name, value):
        return cls(
            name=name, can_id=int(value["can_id"]), master_id=int(value["master_id"]),
            channel=int(value.get("channel", 0)), model=value["model"], sdk_motor_type=value["sdk_motor_type"],
            direction=float(value["direction"]), zero_offset_rad=float(value["zero_offset_rad"]),
            gear_ratio=float(value["gear_ratio"]), limits=dict(value["limits"]),
            gains=dict(value["gains"]), protocol=dict(value["protocol"]),
        )

    def joint_to_motor_position(self, q_joint: float) -> float:
        return self.direction * self.gear_ratio * q_joint + self.zero_offset_rad

    def motor_to_joint_position(self, q_motor: float) -> float:
        return self.direction * (q_motor - self.zero_offset_rad) / self.gear_ratio

    def joint_to_motor_velocity(self, dq_joint: float) -> float:
        return self.direction * self.gear_ratio * dq_joint

    def motor_to_joint_velocity(self, dq_motor: float) -> float:
        return self.direction * dq_motor / self.gear_ratio

    def joint_to_motor_torque(self, tau_joint: float) -> float:
        return self.direction * tau_joint / self.gear_ratio

    def motor_to_joint_torque(self, tau_motor: float) -> float:
        return self.direction * self.gear_ratio * tau_motor
