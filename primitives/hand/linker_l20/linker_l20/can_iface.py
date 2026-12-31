# SPDX-License-Identifier: MulanPSL-2.0
"""SocketCAN interface bring-up for the CAN hand transport.

Prefer bringing the interface up out-of-band (systemd, or a one-off
`sudo ip link set can0 up type can bitrate 1000000`). When it is not up,
this module tries direct root, then `sudo -S` with PREFLIGHT_SUDO_PASS, then
passwordless `sudo -n`.
"""
from __future__ import annotations

import os
import re
import subprocess
import time

DEFAULT_BITRATE = 1_000_000

# `ip` is not on a non-login shell's PATH on every distro.
_IP = "/usr/sbin/ip"
_IFACE_RE = re.compile(r"^[A-Za-z0-9_.-]{1,15}$")
_IP_TIMEOUT_S = 10.0


def _validate_iface(iface: str) -> None:
    if not isinstance(iface, str) or not _IFACE_RE.match(iface):
        raise ValueError(
            f"invalid CAN interface name {iface!r} (expected 1-15 chars of "
            "[A-Za-z0-9_.-])"
        )


def _run(argv, *, stdin_text=None):
    try:
        proc = subprocess.run(
            argv, input=stdin_text, text=True,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            timeout=_IP_TIMEOUT_S,
        )
    except subprocess.TimeoutExpired:
        return 1, f"`{' '.join(argv)}` timed out after {_IP_TIMEOUT_S:g}s"
    return proc.returncode, (proc.stdout or "").strip()


def _run_privileged(argv):
    if os.geteuid() == 0:
        return _run(argv)
    password = os.environ.get("PREFLIGHT_SUDO_PASS", "")
    if password:
        return _run(["sudo", "-S", *argv], stdin_text=password + "\n")
    return _run(["sudo", "-n", *argv])


def _current_bitrate(iface: str) -> int | None:
    try:
        with open(f"/sys/class/net/{iface}/can_bittiming/bitrate", "r") as fh:
            return int(fh.read().strip())
    except (OSError, ValueError):
        return None


def is_up(iface: str) -> bool:
    """True when the interface exists and its operstate reads up/unknown."""
    _validate_iface(iface)
    try:
        with open(f"/sys/class/net/{iface}/operstate", "r") as fh:
            return fh.read().strip() in ("up", "unknown")
    except OSError:
        return False


def ensure_can_up(iface: str, bitrate: int = DEFAULT_BITRATE) -> None:
    """Bring `iface` up as a CAN device at `bitrate`, unless already up."""
    _validate_iface(iface)
    if is_up(iface):
        current = _current_bitrate(iface)
        if current is not None and current != bitrate:
            raise RuntimeError(
                f"{iface} is already up at {current} bps, expected {bitrate} bps "
                f"— reconfigure it or fix the manifest baudrate"
            )
        return
    if not os.path.exists(f"/sys/class/net/{iface}"):
        raise RuntimeError(
            f"CAN interface {iface!r} does not exist — is the USB-CAN adapter "
            f"plugged in and its driver loaded? (`ip -br link` to list)"
        )
    _run_privileged([_IP, "link", "set", iface, "down"])
    rc, out = _run_privileged(
        [_IP, "link", "set", iface, "type", "can", "bitrate", str(bitrate), "restart-ms", "100"]
    )
    if rc != 0:
        raise RuntimeError(f"configuring {iface} at {bitrate} bps failed: {out}")
    rc, out = _run_privileged([_IP, "link", "set", iface, "up"])
    if rc != 0:
        raise RuntimeError(f"bringing {iface} up failed: {out}")
    time.sleep(0.2)
    if not is_up(iface):
        raise RuntimeError(f"{iface} still not up after `ip link set {iface} up`")
