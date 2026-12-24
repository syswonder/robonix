# SPDX-License-Identifier: MulanPSL-2.0
"""Jodell RG-series gripper over Modbus RTU (manual A.1, chapter 6).

Commands go to the block at 0x03E8 (FC16), status comes from 0x07D0 (FC04).
Positions run from 0 (fully open) to 255 (fully closed); speed and force are
0..255 device settings.
"""

from __future__ import annotations

import fcntl
import os
import struct
import termios
import threading
import time
from dataclasses import dataclass

COMMAND = 0x03E8
STATUS = 0x07D0
ACT, STOP, GTO = 0x01, 0x04, 0x08  # rACT, rSTOP, rGTO in the control byte
ACTIVATED = 3  # gSTA once the activation sweep has finished
COMMS_FAULT = 0x04  # set after 1 s without a request; clears on the next one
SETTLE_S = 0.2  # right after a move, gOBJ may still show the previous result

# gripper/msg/GraspState.msg and MotionState.msg
GRASP_UNKNOWN, NOT_HOLDING, HOLDING = 0, 1, 2
MOTION_UNKNOWN, MOVING, STOPPED = 0, 1, 2


class ModbusError(OSError):
    """The gripper did not answer as expected."""


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return struct.pack("<H", c)


class SerialBus:
    """A half-duplex RS-485 line. One request at a time; callers serialise."""

    def __init__(self, path, baud, timeout_s):
        self.timeout_s = timeout_s
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            # Exclusive: a second master on the bus (e.g. a bring-up script)
            # would interleave frames with ours.
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            a = termios.tcgetattr(self.fd)
            a[0] = a[1] = a[3] = 0
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            a[4] = a[5] = getattr(termios, f"B{baud}")
            termios.tcsetattr(self.fd, termios.TCSANOW, a)
        except Exception:
            os.close(self.fd)
            raise

    def transact(self, request, want):
        if self.fd is None:
            raise ModbusError("serial line is closed")
        try:
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except termios.error as exc:  # not an OSError; raised when the adapter is unplugged
            raise ModbusError(f"serial line failed: {exc}") from exc
        os.write(self.fd, request)
        deadline, reply = time.monotonic() + self.timeout_s, b""
        while time.monotonic() < deadline and len(reply) < want:
            try:
                reply += os.read(self.fd, 64)
            except BlockingIOError:
                time.sleep(0.005)
        return reply

    def close(self):
        os.close(self.fd)
        self.fd = None


@dataclass(frozen=True)
class Status:
    raw: int  # the gripper status byte
    position: int
    fault: int
    settling: bool = False  # within SETTLE_S of a move

    @property
    def gsta(self):
        return (self.raw >> 4) & 3

    @property
    def obj(self):
        return self.raw >> 6

    @property
    def activated(self):
        return self.gsta == ACTIVATED

    def grasp(self):
        """gOBJ 1 or 2: stopped on an object; 3: reached the target empty; 0: moving.
        The RG75-300 keeps gOBJ at rest, although the manual calls it invalid once gGTO is 0."""
        if not self.activated or self.obj == 0 or self.settling:
            return GRASP_UNKNOWN
        return NOT_HOLDING if self.obj == 3 else HOLDING

    def motion(self):
        if self.gsta == 1 or self.settling:  # 1 is the activation sweep
            return MOVING
        if not self.activated:
            return MOTION_UNKNOWN
        # gOBJ leaves 0 when the jaws stop; gGTO then drops back to 0 on its own.
        return MOVING if self.raw & GTO and self.obj == 0 else STOPPED


class Gripper:
    def __init__(self, bus, slave):
        self.bus, self.slave = bus, slave
        self.lock = threading.Lock()
        self.settle_until = 0.0

    def _call(self, body, want):
        with self.lock:
            reply = self.bus.transact(body + crc16(body), want)
        if len(reply) >= 5 and reply[1] == body[1] | 0x80 and crc16(reply[:3]) == reply[3:5]:
            raise ModbusError(f"gripper refused function 0x{body[1]:02x}: exception {reply[2]}")
        if len(reply) != want or reply[:2] != body[:2] or crc16(reply[:-2]) != reply[-2:]:
            raise ModbusError(f"no valid reply from slave {self.slave} ({reply.hex() or 'silence'})")
        return reply

    def status(self):
        r = self._call(struct.pack(">BBHH", self.slave, 0x04, STATUS, 3), 11)
        # Registers are big-endian, so each register's low byte comes second.
        # The manual calls gPR the set position; the RG75-300 reports where the jaws are.
        return Status(raw=r[4], position=r[5], fault=r[6],
                      settling=time.monotonic() < self.settle_until)

    def write(self, *words):
        body = struct.pack(">BBHHB", self.slave, 0x10, COMMAND, len(words), 2 * len(words))
        self._call(body + struct.pack(f">{len(words)}H", *words), 8)

    def go(self, position, speed, force):
        self.write(ACT | GTO, position << 8, force << 8 | speed)
        self.settle_until = time.monotonic() + SETTLE_S

    def stop(self):
        self.write(ACT | STOP)

    def activate(self, timeout_s):
        """Reset and activate. The jaws sweep fully open and closed; keep them clear."""
        self.write(0)
        time.sleep(0.1)
        self.write(ACT)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            time.sleep(0.1)
            s = self.status()
            if s.activated:
                return s
        raise ModbusError(f"activation did not finish within {timeout_s} s")
