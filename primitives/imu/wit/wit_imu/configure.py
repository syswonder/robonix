# SPDX-License-Identifier: MulanPSL-2.0
"""Bounded WIT RRATE/BAUD configuration; never calibrates, saves or resets."""

import argparse
import json
import os
from pathlib import Path
import struct
import sys
import time
import serial

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "vendor"))
from wit_ros2_imu.protocol import FrameParser

RATES = {10: 6, 100: 9}
BAUDS = {9600: 2, 115200: 6}


def ensure_unowned(port):
    target = os.path.realpath(port)
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit() or int(proc.name) == os.getpid():
            continue
        try:
            for fd in (proc / "fd").iterdir():
                try:
                    if os.readlink(fd) == target:
                        raise RuntimeError(
                            "Stop the existing IMU owner first: PID " + proc.name
                        )
                except (FileNotFoundError, PermissionError):
                    pass
        except (FileNotFoundError, PermissionError):
            pass


def query(stream, address):
    parser = FrameParser()
    stream.reset_input_buffer()
    stream.write(bytes((0xFF, 0xAA, 0x27, address, 0)))
    stream.flush()
    until = time.monotonic() + 0.6
    while time.monotonic() < until:
        for kind, data in parser.feed(
            stream.read(max(1, min(stream.in_waiting, 4096)))
        ):
            if kind == 0x5F:
                return list(struct.unpack("<HHHH", data))
    raise RuntimeError("No register response at %d baud" % stream.baudrate)


def write(stream, address, value):
    if address not in (3, 4):
        raise ValueError("Only output rate and baud may be changed")
    stream.write(bytes.fromhex("ff aa 69 88 b5"))
    stream.flush()
    time.sleep(0.03)
    stream.write(bytes((0xFF, 0xAA, address, value, 0)))
    stream.flush()
    time.sleep(0.07)


def configure(port, rate_hz=100, baud=115200):
    if rate_hz not in RATES or baud not in BAUDS or (rate_hz == 100 and baud != 115200):
        raise ValueError("Supported profiles: 100Hz/115200 or 10Hz/9600")
    ensure_unowned(port)
    with serial.Serial(
        port=None, baudrate=baud, timeout=0.03, exclusive=True
    ) as stream:
        stream.port = port
        stream.dtr = False
        stream.rts = False
        stream.open()
        original = None
        for candidate in dict.fromkeys((baud, 9600, 115200)):
            stream.baudrate = candidate
            try:
                before = query(stream, 0)
                baud_reg = query(stream, 4)
                original = (before[3], baud_reg[0], candidate)
                break
            except RuntimeError:
                continue
        if original is None:
            raise RuntimeError(
                "IMU did not respond at 9600 or 115200; no parameters changed"
            )
        try:
            if stream.baudrate != baud:
                write(stream, 4, BAUDS[baud])
                stream.baudrate = baud
                if query(stream, 4)[0] != BAUDS[baud]:
                    raise RuntimeError("Baud readback failed")
            if query(stream, 0)[3] != RATES[rate_hz]:
                write(stream, 3, RATES[rate_hz])
            after = query(stream, 0)
            actual_baud = query(stream, 4)[0]
            if after[3] != RATES[rate_hz] or actual_baud != BAUDS[baud]:
                raise RuntimeError("Rate/baud readback failed")
            if after[2] != before[2]:
                raise RuntimeError("Unexpected output mask change")
            return dict(
                rate_hz=rate_hz,
                baud=baud,
                output_mask=after[2],
                saved=False,
                previous_rate_register=original[0],
                previous_baud=original[2],
            )
        except Exception:
            # Reconnect at known baud and restore the exact original volatile profile.
            for candidate in dict.fromkeys((stream.baudrate, baud, original[2])):
                stream.baudrate = candidate
                try:
                    query(stream, 4)
                    write(stream, 3, original[0])
                    write(stream, 4, original[1])
                    stream.baudrate = original[2]
                    if (
                        query(stream, 0)[3] != original[0]
                        or query(stream, 4)[0] != original[1]
                    ):
                        raise RuntimeError("Rollback failed")
                    break
                except RuntimeError:
                    continue
            else:
                raise RuntimeError(
                    "IMU configuration failed and rollback could not be verified"
                )
            raise


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", required=True)
    p.add_argument("--profile", choices=("inertial", "legacy"), default="inertial")
    args = p.parse_args()
    print(
        json.dumps(
            configure(
                args.port,
                100 if args.profile == "inertial" else 10,
                115200 if args.profile == "inertial" else 9600,
            )
        )
    )


if __name__ == "__main__":
    main()
