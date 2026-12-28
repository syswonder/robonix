#!/usr/bin/env python3
"""Lynx S10 posture/navigation-mode setup over the plaintext UDP monitor
protocol (LYNX_ROBOT_IP, default port 30004).

Usage:
  python3 scripts/prepare_chassis.py            # read BasicStatus only
  python3 scripts/prepare_chassis.py --mode 1   # usage mode = navigation
  python3 scripts/prepare_chassis.py --gait flat  # navigation gait 0x3002
  python3 scripts/prepare_chassis.py --stand    # stand (MotionParam 1 -> 17)
  python3 scripts/prepare_chassis.py --apply    # mode + gait + stand, verified
"""
import argparse
import os
from lynx_chassis.chassis_status import NAV_GAITS
import json
import socket
import struct
import sys
import time

HOST = os.environ.get("LYNX_ROBOT_IP")
PORT = int(os.environ.get("LYNX_ROBOT_PORT", "30004"))
HEAD = b"\xeb\x91\xeb\x90"
DEADLINE = float("inf")


def frame(payload: dict) -> bytes:
    body = json.dumps(payload).encode()
    return (
        HEAD
        + struct.pack("<HH", len(body), 0)
        + bytes([1, 0, 1])
        + b"\0" * 5
        + body
    )


def request(payload: dict, timeout=5.0, *, expect_status=False):
    timeout = min(timeout, max(0.0, DEADLINE - time.monotonic()))
    if timeout <= 0:
        return {}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((HOST, PORT))
        sock.send(frame(payload))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            sock.settimeout(min(1.0, max(.001, deadline - time.monotonic())))
            try:
                raw = sock.recv(8192)
            except socket.timeout:
                continue
            if len(raw) < 16 or raw[:4] != HEAD:
                continue
            size = struct.unpack_from("<H", raw, 4)[0]
            if len(raw) < 16 + size:
                continue
            try:
                device = json.loads(raw[16 : 16 + size]).get("PatrolDevice", {})
                if expect_status:
                    # The ACK and unrelated telemetry can precede BasicStatus.
                    items = device.get("Items", {})
                    if items.get("ErrorCode", 0) != 0:
                        return {}
                    basic = items.get("BasicStatus")
                    if not isinstance(basic, dict) or not all(
                        type(basic.get(k)) is int for k in ("Gait", "MotionState", "ControlUsageMode")
                    ):
                        continue
                return device
            except (ValueError, TypeError, AttributeError):
                continue
    return {}


def now():
    return time.strftime("%Y-%m-%d %H:%M:%S")


def status():
    out = request(
        {"PatrolDevice": {
            "Type": 0x00100064,
            "Command": 5,
            "Time": now(),
            "Items": {},
        }}, timeout=1.5, expect_status=True
    )
    return out.get("Items", {}).get("BasicStatus", {})


def send(kind, items):
    table = {
        "mode": (0x00100002, 0x00500002),
        "gait": (0x00100001, 0x00300002),
        "motion": (0x00100001, 0x00200002),
    }
    ty, cmd = table[kind]
    return request(
        {"PatrolDevice": {
            "Type": ty,
            "Command": cmd,
            "Time": now(),
            "Items": items,
        }}, timeout=1.0
    )


def wait_state(want, key, timeout_s=8.0):
    deadline = min(time.monotonic() + timeout_s, DEADLINE)
    st = {}
    while time.monotonic() < deadline:
        st = status()
        if st.get(key) == want:
            return st
        time.sleep(0.2)
    return st


def main():
    global DEADLINE
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", type=int)
    ap.add_argument("--gait", choices=("flat", "stairs"))
    posture = ap.add_mutually_exclusive_group()
    posture.add_argument("--stand", action="store_true")
    posture.add_argument("--crouch", action="store_true")
    ap.add_argument("--apply", action="store_true")
    ap.add_argument("--timeout", type=float, default=15.0, help="Total seconds to wait for the preparation operation")
    args = ap.parse_args()
    if not HOST:
        ap.error("Set LYNX_ROBOT_IP to the chassis address")
    if not 0 < args.timeout <= 60:
        ap.error("--timeout must be between 0 and 60 seconds")
    DEADLINE = time.monotonic() + args.timeout
    if args.apply:
        args.mode, args.gait, args.stand = 1, "flat", True
    expected = {}
    if args.mode is not None:
        expected["ControlUsageMode"] = args.mode
    if args.gait:
        expected["Gait"] = NAV_GAITS[args.gait]
    if args.stand:
        expected["MotionState"] = 17
    if args.crouch:
        expected["MotionState"] = 4
    try:
        st = status()
        if not st:
            print("No chassis status received; check chassis power and network connection; no switch was applied")
            return 1
        if args.mode is not None and st.get("ControlUsageMode") != args.mode:
            send("mode", {"Mode": args.mode})
            st = wait_state(args.mode, "ControlUsageMode", timeout_s=2)
        if args.gait and st.get("Gait") != expected["Gait"]:
            send("gait", {"GaitParam": expected["Gait"], "ActionParam": 0})
            st = wait_state(expected["Gait"], "Gait", timeout_s=2)
        if args.crouch and st.get("MotionState") != 4:
            send("motion", {"MotionParam": 4})
            st = wait_state(4, "MotionState")
        if args.stand:
            if st.get("MotionState") not in (1, 17):
                send("motion", {"MotionParam": 1})
                st = wait_state(1, "MotionState")
            if st.get("MotionState") == 1:
                send("motion", {"MotionParam": 17})
                st = wait_state(17, "MotionState")
        print("Chassis feedback: " + json.dumps({key: st.get(key) for key in
              ("MotionState", "Gait", "ControlUsageMode")}, ensure_ascii=False))
        missing = [key for key, value in expected.items() if st.get(key) != value]
        if missing:
            print("Switch not yet confirmed: " + ", ".join(missing))
            return 1
        print("Operation confirmed" if expected else "Status read successfully")
        return 0
    except OSError as error:
        print("Chassis communication failed: " + str(error))
        return 1


if __name__ == "__main__":
    sys.exit(main())
