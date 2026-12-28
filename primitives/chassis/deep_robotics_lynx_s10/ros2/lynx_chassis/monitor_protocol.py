"""Lynx UDP monitor protocol shared by status polling and operator commands."""

import json
import socket
import struct
import time

HEAD = b"\xeb\x91\xeb\x90"


def frame(payload: dict) -> bytes:
    body = json.dumps(payload).encode()
    return (
        HEAD
        + struct.pack("<HH", len(body), 0)
        + bytes([1, 0, 1])
        + b"\0" * 5
        + body
    )


def replies(host, port, kind, command, items, timeout):
    """Send once. ACKs and periodic telemetry share the same socket."""
    if timeout <= 0:
        return
    deadline = time.monotonic() + timeout
    payload = {"PatrolDevice": {"Type": kind, "Command": command,
                                "Time": time.strftime("%Y-%m-%d %H:%M:%S"), "Items": items}}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        sock.send(frame(payload))
        while (remaining := deadline - time.monotonic()) > 0:
            sock.settimeout(remaining)
            try:
                raw = sock.recv(8192)
            except socket.timeout:
                return
            if len(raw) < 16 or raw[:4] != HEAD:
                continue
            size = struct.unpack_from("<H", raw, 4)[0]
            if len(raw) < 16 + size:
                continue
            try:
                device = json.loads(raw[16:16 + size]).get("PatrolDevice")
            except (ValueError, AttributeError):
                continue
            if isinstance(device, dict) and isinstance(device.get("Items"), dict):
                yield device


def basic_status(host, port, timeout):
    for device in replies(host, port, 0x00100064, 5, {}, timeout):
        items = device["Items"]
        if items.get("ErrorCode", 0) != 0:
            return {}
        status = items.get("BasicStatus")
        if isinstance(status, dict) and all(
            type(status.get(key)) is int for key in ("Gait", "MotionState", "ControlUsageMode")
        ):
            return status
    return {}
