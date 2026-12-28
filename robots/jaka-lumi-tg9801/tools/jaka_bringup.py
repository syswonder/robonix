#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Bring the Lumi arm and its extended-IO slave to the "SDK can read/write the gripper" state.

Order (verified on the real robot on 2026-11-04; every step is required):
  1. Power on the arm and wait about 5 s (the gripper is powered through the arm);
  2. **The arm must be disabled** -- starting the slave while enabled returns
     "please disable the robot before operating!";
  3. The control source must be local (App) to start/stop the slave, so capture
     it first, finish the operation, then hand it back to remote;
  4. `MSGID_SETEXTIOMODE` must carry the App session token and use the
     `extio_mode_req.tarmode` field (1=run, 0=stop); `intid`/`mode` or a
     missing token returns success while doing nothing.

Usage:
    python3 tools/jaka_bringup.py up        # run all the steps above in one command
    python3 tools/jaka_bringup.py status    # only show the current state (no changes)
    python3 tools/jaka_bringup.py stop      # stop the slave

Credentials: JAKA_WEB_USER / JAKA_WEB_PASSWORD (App admin account, default
jakazu7admin); SDK account from JAKA_SDK_USER / JAKA_SDK_PASSWORD
(default user jaka_sdk, matching the provider).
"""
from __future__ import annotations

import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
SDK_PKG = os.path.join(REPO_ROOT, "primitives", "arm", "jaka_mini")
IP = "192.168.10.90"
SUB = 54052
WEB_USER = os.environ.get("JAKA_WEB_USER", "jakazu7admin")
WEB_PASS = os.environ.get("JAKA_WEB_PASSWORD", "")
SDK_USER = os.environ.get("JAKA_SDK_USER", "jaka_sdk")
SDK_PASS = os.environ.get("JAKA_SDK_PASSWORD", "")

sys.path.insert(0, HERE)
sys.path.insert(0, SDK_PKG)

import extio_slave  # noqa: E402


def sdk_login():
    from jaka_arm import jaka_sdk  # noqa: F401  (loads jkrc)
    import jkrc
    if not SDK_PASS:
        raise SystemExit("JAKA_SDK_PASSWORD is required")
    rc = jkrc.RC(IP)
    ret = rc.login(1, SDK_USER, SDK_PASS)
    if ret[0] != 0:
        raise SystemExit(f"SDK login failed: {ret}")
    return rc


def state(rc) -> tuple:
    return tuple(rc.get_robot_state()[1])


def extio_running(rc) -> bool:
    ret = rc.is_extio_running()
    return ret[0] == 0 and bool(ret[1])


def web(action: str) -> int:
    if not WEB_PASS:
        raise SystemExit("JAKA_WEB_PASSWORD (App admin password) is required")
    token = extio_slave.login(IP, WEB_USER, WEB_PASS)
    try:
        if action == "remote":
            return extio_slave.handle_rpc(IP, token, "TransCtrl", mode=3)[0]
        return extio_slave.handle_rpc(IP, token, "CaptureCtrl")[0]
    finally:
        extio_slave.logout(IP, token)


def set_slave(rc, run: bool, timeout_s: float = 15.0) -> bool:
    """Capture the control source -> start/stop the slave -> wait for state -> hand back to remote."""
    token = extio_slave.login(IP, WEB_USER, WEB_PASS)
    try:
        code = extio_slave.handle_rpc(IP, token, "CaptureCtrl")[0]
        if code != 0:
            print(f"[slave] failed to capture the control source: {code}")
            return False
        code, msg = extio_slave.set_mode(IP, token, SUB, run=run)
        if code != 0:
            print(f"[slave] SETEXTIOMODE failed: {code} {msg}")
            return False
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if extio_running(rc) == run:
                print(f"[slave] slave {'started' if run else 'stopped'}")
                return True
            time.sleep(0.5)
        print(f"[slave] timed out waiting for the slave to {'start' if run else 'stop'}"
              " (is the robot powered on and disabled?)")
        return False
    finally:
        extio_slave.handle_rpc(IP, token, "TransCtrl", mode=3)
        extio_slave.logout(IP, token)


def cmd_status() -> int:
    rc = sdk_login()
    try:
        st = state(rc)
        print(f"robot state: powered_on={st[1]} enabled={st[2]}")
        print(f"extended IO: {rc.is_extio_running()}")
        print(f"AI position/current/status: {[rc.get_analog_input(2, i, SUB)[1] for i in range(3)]}")
        print(f"last_error : {rc.get_last_error()}")
    finally:
        rc.logout()
    if WEB_PASS:
        token = extio_slave.login(IP, WEB_USER, WEB_PASS)
        try:
            code, _ = extio_slave.rpc(IP, "MSGID_GETEXTIOMODCONFIG", intid=SUB)
            print(f"slave config read: errcode={code}")
        finally:
            extio_slave.logout(IP, token)
    return 0


def cmd_stop() -> int:
    if not WEB_PASS:
        raise SystemExit("JAKA_WEB_PASSWORD (App admin password) is required")
    rc = sdk_login()
    try:
        return 0 if set_slave(rc, run=False) else 1
    finally:
        rc.logout()


def cmd_up() -> int:
    if not WEB_PASS:
        raise SystemExit("JAKA_WEB_PASSWORD (App admin password) is required")
    rc = sdk_login()
    try:
        st = state(rc)
        print(f"[1] initial state: powered_on={st[1]} enabled={st[2]}")
        if st[1] == 0:
            print("    power_on:", rc.power_on())
            time.sleep(5)
        else:
            print("    already powered on, skipping")
        if state(rc)[2] == 1:
            print("    disable_robot:", rc.disable_robot())
            time.sleep(1)
        print(f"    current state: {state(rc)}")

        if extio_running(rc):
            print("[2] slave is already running")
        else:
            print("[2] starting the slave")
            if not set_slave(rc, run=True):
                return 1

        print(f"[3] is_extio_running = {rc.is_extio_running()}")
        print(f"    AI position/current/status = {[rc.get_analog_input(2, i, SUB)[1] for i in range(3)]}")
        print("    write probe:", rc.set_analog_output(2, 0, 1000.0, SUB))
        return 0
    finally:
        rc.logout()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("action", choices=["up", "status", "stop"])
    args = ap.parse_args()
    return {"up": cmd_up, "status": cmd_status, "stop": cmd_stop}[args.action]()


if __name__ == "__main__":
    raise SystemExit(main())
