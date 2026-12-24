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

# Extended-IO analog channel mapping used by the Lumi controller's Coboπ
# Modbus-RTU slave. Keep this table in sync with the slave configuration.
EXTIO_AI = {
    "position": 0,        # 0x0008 position (closure amount: 1000 closed, 0 open)
    "current": 1,         # 0x0009 current (mA)
    "state": 2,           # 0x0006 holding state
    "force_fx": 3,        # 0x0000 force Fx (unsigned read, signed 16-bit value)
    "force_fy": 4,        # 0x0001 force Fy
    "force_fz": 5,        # 0x0002 force Fz
    "hardness": 6,        # 0x0007 hardness
    "error_flags": 7,     # 0x0023 error flags
    "force_pos_state": 8, # 0x002F force-position state
    "grip_count_lo": 9,   # 0x0019 grip count low 16 bits
    "grip_count_hi": 10,  # 0x001A grip count high 16 bits
}
EXTIO_AO = {
    "adaptive_speed": 0,   # 0x000A adaptive speed
    "action": 1,           # 0x000B action: 1 = grip, 0 = release
    "control_mode": 2,     # 0x000E control mode: 0 adaptive, 1 force-position
    "force_pos_speed": 3,  # 0x000F force-position speed
    "force_pos_target": 4, # 0x0010 force-position target position
    "target_force": 5,     # 0x0012 target force
    "follow_speed": 6,     # 0x001B follow speed
    "open_position": 7,    # 0x002D open position
    "close_position": 8,   # 0x002E close position
}

# Extended-IO travel endpoints: position is a closure amount (1000 closed,
# 0 open), so the fixed endpoints are close=1000 and open=0.
EXTIO_CLOSE_POS = 1000
EXTIO_OPEN_POS = 0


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
    "EXTIO_AI",
    "EXTIO_AO",
    "EXTIO_CLOSE_POS",
    "EXTIO_OPEN_POS",
    "Tg9801Gripper",
    "Tg9801ExtIoGripper",
    "crc16_modbus",
]


class Tg9801ExtIoGripper:
    """TG-9801 over the controller's extended-IO analog channels.

    ``transport`` must provide ``extio_is_running()``,
    ``extio_read_ai(channel, submodule_id=...) -> int | None`` and
    ``extio_write_ao(channel, value, submodule_id=...) -> int``. The slave and
    the controller session belong to the arm primitive, not to this class.
    """

    def __init__(self, transport, submodule_id: int = 1):
        self.transport = transport
        self.submodule_id = int(submodule_id)

    def configure(self) -> None:
        """Verify the extended-IO Modbus slave is running before use."""
        if not self.transport.extio_is_running():
            raise RuntimeError(
                "extended-IO slave is not running; start it in the controller "
                "App (Modbus settings) or enable extio_autostart"
            )

    def _read_ai(self, name: str) -> int | None:
        value = self.transport.extio_read_ai(
            EXTIO_AI[name], self.submodule_id
        )
        return None if value is None else int(value)

    def _write_ao(self, name: str, value: float) -> int:
        return int(self.transport.extio_write_ao(
            EXTIO_AO[name], float(value), self.submodule_id
        ))

    # ---------- motion ----------
    def grip(self, speed: int = 1000) -> int:
        """Write the adaptive speed, then action=1 (close to 1000)."""
        code = self._write_ao("adaptive_speed", int(speed))
        if code != 0:
            return code
        return self._write_ao("action", 1)

    def release(self, speed: int = 1000) -> int:
        """Write the adaptive speed, then action=0 (open to 0)."""
        code = self._write_ao("adaptive_speed", int(speed))
        if code != 0:
            return code
        return self._write_ao("action", 0)

    # ---------- reads ----------
    def read_position(self): return self._read_ai("position")
    def read_state(self):    return self._read_ai("state")
    def read_current(self):  return self._read_ai("current")

    def read_travel(self) -> tuple[int, int]:
        """Return fixed ``(close, open)`` travel endpoints in register units."""
        return EXTIO_CLOSE_POS, EXTIO_OPEN_POS
