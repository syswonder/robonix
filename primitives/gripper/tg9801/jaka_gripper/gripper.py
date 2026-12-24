# SPDX-License-Identifier: MIT
# -*- coding: utf-8 -*-
# Adapted from AIIT-Roboarm (arm/jaka_gripper.py), MIT License,
# Copyright (c) 2025 Xu Jinyang & Hou Yunlong. See NOTICE.
"""TG-9801 register driver over the JAKA controller end RS485 channel.

This module carries the gripper's register map and Modbus RTU frame building.
The physical channel is injected as a transport (``write_frame`` and
``read_register``); the JAKA controller session and its global RS485 signal
table belong to the arm primitive and are reached over the internal
``robonix/primitive/jaka/rs485`` gRPC contract.

Byte order: the manual (3.3.2) specifies little-endian communication for u32
registers (grip_count/baudrate), low word first.

Read strategy (controller RC 1.7.2): the signal table misplaces slots when it
holds 2+ entries, and the only reliable read is a single entry forced with
``update_tio_rs_signal``. That single-entry protocol lives in the arm
primitive's RS485 transport; this driver reads registers one at a time through
it.

The device has no verified absolute-width command and no halt command; those
contracts are deliberately not advertised (see CAPABILITY.md).
"""
from __future__ import annotations

def crc16_modbus(payload: bytes) -> bytes:
    """Modbus RTU CRC16, returned low byte first (line order)."""
    value = 0xFFFF
    for byte in payload:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ 0xA001 if value & 1 else value >> 1
    return value.to_bytes(2, byteorder="little")


# TG-9801 Modbus register addresses (manual, same as hkv_tg9801/modbus.py).
REG = {
    "force_fx": 0x0000,        # three-axis force Fx (signed int16)
    "force_fy": 0x0001,        # Fy
    "force_fz": 0x0002,        # Fz
    "state": 0x0006,           # 0 idle / 1 moving / 2 holding / 3 slip monitoring
    "hardness": 0x0007,        # hardness
    "position": 0x0008,        # position
    "current": 0x0009,         # current (mA)
    "adaptive_speed": 0x000A,  # adaptive speed
    "action": 0x000B,          # 0 release / 1 grip
    "protocol": 0x000C,        # 1 custom / 2 Modbus
    "device_id": 0x000D,       # slave address
    "control_mode": 0x000E,    # 0 adaptive / 1 force-position
    "force_pos_speed": 0x000F, # force-position speed
    "force_pos_target": 0x0010,# force-position target
    "fingertip_calibration": 0x0011,  # maintenance
    "target_force": 0x0012,    # target force
    "factory_number": 0x0013,  # factory number (input regs, 6 ASCII)
    "grip_count": 0x0019,      # grip count (u32, little-endian)
    "follow_speed": 0x001B,    # follow speed
    "fingertip_zero": 0x001D,  # fingertip force zero (maintenance)
    "baudrate": 0x0021,        # baudrate (u32, little-endian)
    "error_flags": 0x0023,     # error flags
    "open_position": 0x002D,   # open position
    "close_position": 0x002E,  # close position
    "force_pos_state": 0x002F, # force-position state
    "eeprom_enabled": 0x00EE,  # EEPROM switch
}

SIG_HOLDING = 3   # holding register (function 03)
SIG_INPUT = 4     # input register (function 04)


class Tg9801Gripper:
    """TG-9801 register semantics over an injected RS485 transport.

    ``transport`` must provide ``write_frame(payload: bytes) -> int`` and
    ``read_register(addr, sig_type=..., retries=...) -> int | None``. The
    serialized bus and the controller-global signal table are owned by that
    transport, not by this class.
    """

    def __init__(self, transport, slave_id=1):
        self.transport = transport
        self.slave_id = int(slave_id)

    # ---------- write: raw Modbus RTU frame through the transport ----------
    def _send(self, payload: bytes) -> int:
        frame = payload + crc16_modbus(payload)
        return int(self.transport.write_frame(frame))

    def _write_reg(self, addr: int, value: int) -> int:
        payload = (bytes([self.slave_id, 0x06])
                   + addr.to_bytes(2, "big") + value.to_bytes(2, "big"))
        return self._send(payload)

    def _write_regs(self, addr: int, values: list) -> int:
        data = b"".join(v.to_bytes(2, "big") for v in values)
        payload = (bytes([self.slave_id, 0x10])
                   + addr.to_bytes(2, "big")
                   + len(values).to_bytes(2, "big")
                   + bytes([len(data)]) + data)
        return self._send(payload)

    # ---------- read: one register at a time through the transport ----------
    def _read_reg(self, addr: int, sig_type: int = SIG_HOLDING, retries: int = 2):
        value = self.transport.read_register(addr, sig_type=sig_type, retries=retries)
        return None if value is None else int(value)

    def _read_regs(self, addr: int, count: int, sig_type: int = SIG_HOLDING) -> list:
        return [self._read_reg(addr + i, sig_type) for i in range(count)]

    # ---------- motion ----------
    def grip(self, speed: int = 1000) -> int:
        return self._write_regs(REG["adaptive_speed"], [speed, 1])

    def release(self, speed: int = 1000) -> int:
        """Release. Same 0x10 multi-register write [speed, action=0] as grip:
        a 0x06 single-register write to the action register does not take
        effect on this gripper firmware (measured)."""
        return self._write_regs(REG["adaptive_speed"], [speed, 0])

    def force_position_control(self, speed: int, position: int) -> int:
        return self._write_regs(REG["force_pos_speed"], [speed, position])

    def follow_control(self, speed: int, position: int) -> int:
        return self._write_regs(REG["follow_speed"], [speed, position])

    # ---------- maintenance ----------
    def calibrate_fingertip(self, value: int = 1) -> int:
        return self._write_reg(REG["fingertip_calibration"], value)

    def clear_fingertip_zero(self, value: int = 1) -> int:
        return self._write_reg(REG["fingertip_zero"], value)

    # ---------- runtime parameters ----------
    def set_adaptive_speed(self, speed: int) -> int:
        return self._write_reg(REG["adaptive_speed"], speed)

    def set_target_force(self, force: int) -> int:
        return self._write_reg(REG["target_force"], force)

    def set_control_mode(self, mode: int) -> int:
        return self._write_reg(REG["control_mode"], mode)

    def set_force_position_speed(self, speed: int) -> int:
        return self._write_reg(REG["force_pos_speed"], speed)

    def set_force_position_target(self, position: int) -> int:
        return self._write_reg(REG["force_pos_target"], position)

    # ---------- reads ----------
    def _read_force(self, addr: int):
        value = self._read_reg(addr)
        if value is None:
            return None
        return value - 0x10000 if value >= 0x8000 else value

    def read_force_fx(self): return self._read_force(REG["force_fx"])
    def read_force_fy(self): return self._read_force(REG["force_fy"])
    def read_force_fz(self): return self._read_force(REG["force_fz"])

    def read_state(self):            return self._read_reg(REG["state"])
    def read_hardness(self):         return self._read_reg(REG["hardness"])
    def read_position(self):         return self._read_reg(REG["position"])
    def read_current(self):          return self._read_reg(REG["current"])
    def read_adaptive_speed(self):   return self._read_reg(REG["adaptive_speed"])
    def read_action(self):           return self._read_reg(REG["action"])

    def read_protocol(self):         return self._read_reg(REG["protocol"])
    def read_device_id(self):        return self._read_reg(REG["device_id"])
    def read_control_mode(self):     return self._read_reg(REG["control_mode"])
    def read_force_position_speed(self):  return self._read_reg(REG["force_pos_speed"])
    def read_force_position_target(self): return self._read_reg(REG["force_pos_target"])
    def read_target_force(self):     return self._read_reg(REG["target_force"])
    def read_open_position(self):    return self._read_reg(REG["open_position"])
    def read_close_position(self):   return self._read_reg(REG["close_position"])
    def read_force_position_state(self): return self._read_reg(REG["force_pos_state"])
    def read_eeprom_enabled(self):   return self._read_reg(REG["eeprom_enabled"])
    def read_error_flags(self):      return self._read_reg(REG["error_flags"])

    def read_grip_count(self):
        lo, hi = self._read_regs(REG["grip_count"], 2)
        if lo is None or hi is None:
            return None
        return (hi << 16) | lo  # manual: little-endian (low word first)

    def read_baudrate(self):
        lo, hi = self._read_regs(REG["baudrate"], 2)
        if lo is None or hi is None:
            return None
        return (hi << 16) | lo  # manual: little-endian (low word first)

    def read_factory_number(self):
        regs = self._read_regs(REG["factory_number"], 6, SIG_INPUT)
        if any(r is None for r in regs):
            return None
        length = regs[0]
        raw = bytes(r & 0xFF for r in regs[1:])
        return raw[:length].decode("ascii", errors="replace")


__all__ = [
    "REG",
    "SIG_HOLDING",
    "SIG_INPUT",
    "Tg9801Gripper",
    "crc16_modbus",
]
