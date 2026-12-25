#!/usr/bin/env python3
"""Pilot-callable skill for executing the complete configured route."""
from __future__ import annotations

import json
import logging
import socket
import os
import struct
from pathlib import Path

from robonix_api import Err, Ok, Skill
from navigate_to_endpoint_mcp import NavigateRoute_Request, NavigateRoute_Response


skill = Skill(id="navigate_to_endpoint", namespace="robonix/skill/navigate_to_endpoint")
log = logging.getLogger("navigate_to_endpoint")
logging.basicConfig(level=logging.INFO, format="[navigate_to_endpoint] %(levelname)s %(message)s")
_active = False
_enabled = False
_socket_path = str(Path.home() / ".cache" / "robonix-y20w" / "route.sock")
_request_timeout = 30.0


def _request(action: str) -> dict:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        # The route service intentionally waits for localization to initialize
        # on the first request, so this must exceed its odometry-ready timeout.
        client.settimeout(_request_timeout)
        client.connect(_socket_path)
        peer = client.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize("3i"))
        if struct.unpack("3i", peer)[1] != os.getuid():
            raise PermissionError("Unexpected navigation service user")
        client.sendall((json.dumps({"action": action}) + "\n").encode("utf-8"))
        chunks = bytearray()
        while not chunks.endswith(b"\n"):
            data = client.recv(4096)
            if not data:
                break
            chunks.extend(data)
            if len(chunks) > 65536:
                raise ValueError("Oversized navigation response")
    return json.loads(chunks.decode("utf-8"))


@skill.mcp(
    "robonix/skill/navigate_to_endpoint/navigate_route",
    description=(
        "Use start to follow every configured waypoint through the final endpoint. "
        "Use status for progress or cancel to stop. The endpoint is the last entry "
        "in goals.yaml and does not require a camera observation."
    ),
)
def navigate_route(req: NavigateRoute_Request) -> NavigateRoute_Response:
    if not _active:
        return NavigateRoute_Response(accepted=False, state="INACTIVE", run_id="", message="navigation skill is inactive")
    action = (req.action or "start").strip().lower()
    if action not in {"start", "status", "cancel"}:
        return NavigateRoute_Response(accepted=False, state="ERROR", run_id="", message="action must be start, status or cancel")
    try:
        result = _request(action)
        return NavigateRoute_Response(
            accepted=bool(result.get("accepted", False)),
            state=str(result.get("state", "UNKNOWN")),
            run_id=str(result.get("run_id", "")),
            message=str(result.get("message", "")),
        )
    except Exception as exc:
        log.exception("route service call failed")
        return NavigateRoute_Response(accepted=False, state="ERROR", run_id="", message=f"route navigation service unavailable: {exc}")


@skill.on_init
def init(cfg: dict):
    global _socket_path, _request_timeout, _enabled
    _enabled = cfg.get("enabled") is True
    _socket_path = str(cfg.get("socket_path", _socket_path))
    _request_timeout = float(cfg.get("request_timeout", _request_timeout))
    if not _socket_path:
        return Err("socket_path cannot be empty")
    if _request_timeout <= 0:
        return Err("request_timeout must be greater than zero")
    return Ok()


@skill.on_activate
def activate():
    global _active
    _active = _enabled
    return Ok()


@skill.on_deactivate
def deactivate():
    global _active
    _active = False
    return Ok()


@skill.on_shutdown
def shutdown():
    global _active
    _active = False
    return Ok()


if __name__ == "__main__":
    skill.run()
