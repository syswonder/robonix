#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Control the JAKA controller's extended-IO slave and control source through the
CoboPi web UI backend.

Background: when the slave is stopped, `set_analog_output` returns -61 and the
controller last_error is `983126 Invalid access to extio since it's not
running!`; while the control source is local, all writes return `10007`
(gRPC Code 7 `please switch to in Remote control source by APP`). Neither the
SDK nor the legacy protocol exposes these two switches, only the CoboPi web UI
does, so this script reuses its endpoints:

    POST /webapp/api/user/login          {username, password, ip, ...}   -> token
    POST /webapp/api/user/logout         {ip, robot_index}               (+ token)
    POST /webapp/api/grpcRequest/handleRpc  {rpcKey: CaptureCtrl|TransCtrl, ...} (+ token)
    POST /webapp/api/grpcRequest/        {reqtype: MSGID_SETEXTIOMODE,
                                          extio_mode_req: {submod, tarmode}} (+ token)

Notes:
  * The request body must include `ip`; otherwise the gateway parses the
    backend address from `undefined` and returns
    `14 UNAVAILABLE: Name resolution failed for target dns:undefined:50053`.
  * `MSGID_SETEXTIOMODE` must carry `Authorization: <token>`, and the mode field
    must be **`tarmode`** (1=run, 0=stop); omitting the token or writing
    `intid`/`mode` returns errcode 0 while doing nothing.
  * The controller allows only one App session at a time: log out when done,
    otherwise the next login fails with
    `917508 Login failed:other app account already login`.
  * The slave can only be started/stopped while the control source is local
    (App); remote mode returns 917522 Permission denied.

Usage:
    python3 tools/extio_slave.py status
    python3 tools/extio_slave.py start|stop
    python3 tools/extio_slave.py ctrl remote|local

Credentials come from the environment or arguments:
JAKA_WEB_USER / JAKA_WEB_PASSWORD.
"""
from __future__ import annotations

import argparse
import json
import os
import ssl
import sys
import urllib.error
import urllib.request

DEFAULT_IP = "192.168.10.90"
DEFAULT_SUBMODULE = 54052
_CTX = ssl._create_unverified_context()  # the controller uses a self-signed certificate


def _post(ip: str, path: str, payload: dict, token: str | None = None) -> dict:
    headers = {"Content-Type": "application/json", "robotIp": ip, "jointNums": "6"}
    if token:
        headers["Authorization"] = token
    req = urllib.request.Request(
        f"https://{ip}/webapp/api{path}",
        data=json.dumps(payload).encode(),
        method="POST",
        headers=headers,
    )
    try:
        with urllib.request.urlopen(req, timeout=10, context=_CTX) as resp:
            return json.loads(resp.read().decode())
    except urllib.error.HTTPError as exc:  # HTTP 500 also carries a JSON description
        body = exc.read().decode(errors="replace")
        try:
            return json.loads(body)
        except json.JSONDecodeError:
            raise SystemExit(f"HTTP {exc.code}: {body[:300]}") from exc


def login(ip: str, user: str, password: str) -> str:
    reply = _post(ip, "/user/login", {
        "username": user, "password": password, "ip": ip,
        "ismanual": True, "robot_index": 0, "page": "login",
    })
    data = reply.get("data", {}).get("loginData", {})
    err = data.get("errinfo", {})
    if err.get("errcode"):
        raise SystemExit(f"login failed {err.get('errcode')}: {err.get('errormsg')}")
    token = data.get("token")
    if not token:
        raise SystemExit(f"login did not return a token: {reply}")
    return token


def logout(ip: str, token: str) -> None:
    try:
        _post(ip, "/user/logout", {"ip": ip, "robot_index": 0}, token)
    except SystemExit:
        pass


def rpc(ip: str, reqtype: str, **fields) -> tuple[int, str]:
    reply = _post(ip, "/grpcRequest/", {
        "reqtype": reqtype, "ip": ip, "robot_index": 0, **fields,
    })
    data = reply.get("data", {})
    return int(data.get("errcode", -1)), str(data.get("errormsg", ""))


def handle_rpc(ip: str, token: str, key: str, **fields) -> tuple[int, str]:
    reply = _post(ip, "/grpcRequest/handleRpc", {
        "rpcKey": key, "robot_index": 0, "ip": ip, **fields,
    }, token)
    data = reply.get("data", {})
    if not data and reply.get("errormsg"):
        return -1, str(reply["errormsg"])
    return int(data.get("errcode", 0)), str(data.get("errormsg") or "")


def status(ip: str, submodule: int) -> int:
    code, msg = rpc(ip, "MSGID_GETEXTIOMODCONFIG", intid=submodule)
    print(f"slave {submodule} config read: errcode={code} {msg}".rstrip())
    return 0 if code == 0 else 1


def set_mode(ip: str, token: str, submodule: int, run: bool) -> tuple[int, str]:
    """Start/stop the slave. Requires the token and the `tarmode` field; otherwise the controller silently ignores it."""
    reply = _post(ip, "/grpcRequest/", {
        "reqtype": "MSGID_SETEXTIOMODE",
        "robot_index": 0,
        "ip": ip,
        "controlVersion": "3.3.15_minicab",
        "extio_mode_req": {"submod": int(submodule), "tarmode": 1 if run else 0},
    }, token)
    data = reply.get("data", {})
    return int(data.get("errcode", -1)), str(data.get("errormsg") or "")


def set_ctrl(ip: str, token: str, to_remote: bool) -> int:
    if to_remote:
        code, msg = handle_rpc(ip, token, "TransCtrl", mode=3)
        label = "Transfer control source to external (remote)"
    else:
        code, msg = handle_rpc(ip, token, "CaptureCtrl")
        label = "Capture control source for the App (local)"
    if code == 0:
        print(f"{label}: ok")
        return 0
    print(f"{label} failed: errcode={code} {msg}")
    return 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("action", choices=["status", "start", "stop", "ctrl"])
    ap.add_argument("target", nargs="?", choices=["remote", "local"],
                    help="target control source for ctrl")
    ap.add_argument("--ip", default=DEFAULT_IP)
    ap.add_argument("--submodule", type=int, default=DEFAULT_SUBMODULE)
    ap.add_argument("--user", default=os.environ.get("JAKA_WEB_USER", "jakazu7admin"))
    ap.add_argument("--password", default=os.environ.get("JAKA_WEB_PASSWORD", ""))
    args = ap.parse_args()

    if args.action == "status":
        return status(args.ip, args.submodule)

    if args.action == "ctrl" and not args.target:
        print("ctrl requires remote or local", file=sys.stderr)
        return 2
    if not args.password:
        print("--password or JAKA_WEB_PASSWORD is required", file=sys.stderr)
        return 2

    token = login(args.ip, args.user, args.password)
    try:
        if args.action == "ctrl":
            return set_ctrl(args.ip, token, to_remote=args.target == "remote")
        run = args.action == "start"
        code, msg = set_mode(args.ip, token, args.submodule, run)
        label = "start" if run else "stop"
        if code == 0:
            print(f"{label} slave {args.submodule}: ok")
            return 0
        if code == 917522:
            print(f"{label} slave {args.submodule}: permission denied (917522). "
                  "Switch the control source to local (ctrl local) and retry.")
        else:
            print(f"{label} slave {args.submodule} failed: errcode={code} {msg}")
        return 1
    finally:
        logout(args.ip, token)


if __name__ == "__main__":
    raise SystemExit(main())
