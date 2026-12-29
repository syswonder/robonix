# SPDX-License-Identifier: MIT
# -*- coding: utf-8 -*-
"""RS485 end-channel transport for the JAKA controller.

This module owns the controller-global RS485 signal table and the Modbus RTU
master configuration on the end channel. It carries no gripper register
semantics: the end-effector primitive builds its own Modbus frames and
register addresses and reaches them through the internal
``robonix/primitive/jaka/rs485`` gRPC contract.

The JAKA controller permits one active jkrc session (a second login makes the
first process's joint feedback hang), so this transport lives in ``jaka_arm``,
the only session owner, instead of in a separate end-effector process.

Reads use the only reliable signal-table path on this controller (RC 1.7.2):
the table must hold a single entry and ``update_tio_rs_signal`` must force a
poll. Reads are suppressed while the arm is moving; concurrent RS485 polling
during motion previously crashed the controller SDK.

The same contract also exposes the controller's extended-IO analog channels
(``is_extio_running``, ``get_analog_input``, ``set_analog_output``); those
require a gRPC jkrc session and are used by the TG-9801 gripper on the Lumi
controller, where the RS485 signal table is unusable.
"""
from __future__ import annotations

import json
import threading
import time
from contextlib import contextmanager

SIG_HOLDING = 3   # holding register (function code 03)
SIG_INPUT = 4     # input register (function code 04)

# Single-entry read timings. 2026-12-29 sweep against the TG-9801 with a
# nonzero ground-truth register (pos=1000, state=1) hit 100% at (0.05, 0.05);
# (0.10, 0.10) keeps a 2x margin (~0.43 s/register vs ~1.34 s before).
READ_WAIT_ADD = 0.10
READ_WAIT_UPDATE = 0.10


class Rs485Transport:
    """Serialized access to the controller end RS485 channel.

    ``rc_lock`` is the JakaDriver RC lock: it is held per SDK call only, never
    across the polling sleeps, so arm feedback can interleave with a slow
    end-effector register read.
    """

    def __init__(self, robot, rc_lock, motion_active=None, chn=1):
        self.robot = robot
        self._rc_lock = rc_lock if rc_lock is not None else threading.RLock()
        self._motion_active = motion_active or (lambda: False)
        self.chn = int(chn)
        self._bus_lock = threading.Lock()

    @contextmanager
    def _rc_call(self):
        with self._rc_lock:
            yield

    def configure(self, chn=1, slave_id=1, baudrate=115200):
        """Set the end channel to Modbus RTU master mode and clear the table."""
        self.chn = int(chn)
        with self._rc_call():
            self.robot.set_tio_pin_mode(2, 1)                # enable RS485L
            self.robot.set_rs485_chn_mode(self.chn, 0)       # Modbus RTU master
            self.robot.set_rs485_chn_comm({
                "chn_id": self.chn,
                "slave_id": int(slave_id),
                "baudrate": int(baudrate),
                "databit": 8,
                "stopbit": 1,
                "parity": 78,
            })
        self.clear_signals()

    def clear_signals(self):
        """Remove every entry from the controller-global RS485 signal table."""
        with self._bus_lock, self._rc_call():
            info = self.robot.get_rs485_signal_info()
            if info[0] == 0:
                for signal in info[1]:
                    try:
                        self.robot.del_tio_rs_signal(signal["sig_name"])
                    except Exception:
                        pass

    def write_frame(self, payload: bytes) -> int:
        """Send one raw frame on the end channel; return the SDK status code."""
        with self._bus_lock, self._rc_call():
            return self.robot.send_tio_rs_command(
                self.chn, bytearray(payload)
            )[0]

    # ---------- extended-IO analog channels ----------

    def extio_is_running(self) -> bool:
        """True when the controller's extended-IO Modbus slave is running."""
        with self._rc_call():
            ret = self.robot.is_extio_running()
        return len(ret) > 1 and ret[0] == 0 and bool(ret[1])

    def _extio_read_ai_raw(self, channel: int, submodule_id: int) -> tuple[int, int | None]:
        with self._rc_call():
            ret = self.robot.get_analog_input(2, int(channel), int(submodule_id))
        code = int(ret[0]) if ret else -1
        if code != 0 or len(ret) < 2 or ret[1] is None:
            return code, None
        return code, int(round(float(ret[1])))

    def extio_read_ai(self, channel: int, submodule_id: int = 1) -> int | None:
        """Read one extended-IO analog input; None when the SDK reports an error."""
        _code, value = self._extio_read_ai_raw(channel, submodule_id)
        return value

    def extio_write_ao(self, channel: int, value: float,
                       submodule_id: int = 1) -> int:
        """Write one extended-IO analog output; return the SDK status code."""
        with self._rc_call():
            ret = self.robot.set_analog_output(
                2, int(channel), float(value), int(submodule_id)
            )
        return int(ret[0]) if ret else -1

    def _add_signal(self, name: str, addr: int, sig_type: int) -> None:
        self.robot.add_tio_rs_signal({
            "sig_name": name,
            "chn_id": self.chn,
            "sig_type": sig_type,
            "sig_addr": int(addr),
            "value": 0,
            "frequency": 5,
        })

    def read_register(self, addr: int, sig_type: int = SIG_HOLDING,
                      retries: int = 2, wait_add_s: float | None = None,
                      wait_update_s: float | None = None):
        """Read one 16-bit register; None when motion is active or all reads fail.

        The table holds at most one entry (``_rd``) at any time, the entry is
        deleted after every attempt, and no new poll is issued while the arm
        is moving. ``_bus_lock`` keeps writes from interleaving with a read.
        ``wait_add_s`` / ``wait_update_s`` override the conservative controller
        timings for a faster end effector (e.g. the LinkerHand O6 sweep); the
        defaults stay the measured TG-9801-safe values.
        """
        add_s = READ_WAIT_ADD if wait_add_s is None else float(wait_add_s)
        update_s = READ_WAIT_UPDATE if wait_update_s is None else float(wait_update_s)
        if not (add_s >= 0.0 and update_s >= 0.0):
            raise ValueError("wait_add_s/wait_update_s must be nonnegative")
        with self._bus_lock:
            for _ in range(max(1, int(retries))):
                if self._motion_active():
                    return None
                added = False
                try:
                    with self._rc_call():
                        self._add_signal("_rd", addr, sig_type)
                        added = True
                    time.sleep(add_s)
                    if self._motion_active():
                        return None
                    with self._rc_call():
                        self.robot.update_tio_rs_signal({
                            "sig_name": "_rd", "frequency": 5,
                        })
                    time.sleep(update_s)
                    if self._motion_active():
                        return None
                    with self._rc_call():
                        info = self.robot.get_rs485_signal_info()
                    if info[0] == 0:
                        for signal in info[1]:
                            if signal["sig_name"] == "_rd":
                                return signal["value"]
                finally:
                    if added:
                        with self._rc_call():
                            try:
                                self.robot.del_tio_rs_signal("_rd")
                            except Exception:
                                pass
        return None


def handle_request(transport, request_json: str, motion_active: bool = False):
    """Execute one internal ``robonix/primitive/jaka/rs485`` JSON op.

    Returns ``(ok, message, payload)``; the gRPC handler serializes ``payload``
    into the response envelope. Kept free of ROS/gRPC so it is unit-testable.
    """
    try:
        command = json.loads(request_json or "{}")
        if not isinstance(command, dict):
            raise ValueError("request_json must decode to an object")
        op = command.get("op")
        if op == "configure":
            transport.configure(
                chn=int(command.get("chn", 1)),
                slave_id=int(command.get("slave_id", 1)),
                baudrate=int(command.get("baudrate", 115200)),
            )
            return True, "", {}
        if op == "clear_signals":
            transport.clear_signals()
            return True, "", {}
        if op == "write":
            payload_hex = command.get("payload_hex")
            if not isinstance(payload_hex, str):
                raise ValueError("write requires a payload_hex string")
            code = transport.write_frame(bytes.fromhex(payload_hex))
            return True, "", {"code": int(code)}
        if op == "read_register":
            addr = int(command["addr"])
            if not 0 <= addr <= 0xFFFF:
                raise ValueError("addr must be in 0..65535")
            sig_type = int(command.get("sig_type", 3))
            retries = int(command.get("retries", 2))
            wait_add_s = command.get("wait_add_s")
            wait_update_s = command.get("wait_update_s")
            if wait_add_s is not None:
                wait_add_s = float(wait_add_s)
            if wait_update_s is not None:
                wait_update_s = float(wait_update_s)
            if motion_active:
                return False, "BUSY: arm motion is active", {}
            value = transport.read_register(
                addr, sig_type=sig_type, retries=retries,
                wait_add_s=wait_add_s, wait_update_s=wait_update_s,
            )
            if value is None and (
                motion_active
                or (callable(getattr(transport, "_motion_active", None))
                    and transport._motion_active())
            ):
                return False, "BUSY: arm motion is active", {}
            return True, "", {"value": None if value is None else int(value)}
        if op == "extio_is_running":
            return True, "", {"running": bool(transport.extio_is_running())}
        if op == "extio_read_ai":
            channel = int(command["channel"])
            submodule_id = int(command.get("submodule_id", 1))
            code, value = transport._extio_read_ai_raw(channel, submodule_id)
            return True, "", {"code": int(code), "value": value}
        if op == "extio_write_ao":
            channel = int(command["channel"])
            value = float(command["value"])
            submodule_id = int(command.get("submodule_id", 1))
            code = transport.extio_write_ao(channel, value, submodule_id)
            return True, "", {"code": int(code)}
        raise ValueError(f"unsupported rs485 op {op!r}")
    except KeyError as exc:
        return False, f"missing field {exc}", {}
    except Exception as exc:  # noqa: BLE001
        return False, str(exc), {}
