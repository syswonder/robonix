#!/usr/bin/env python3
"""Manage one sequential goals.yaml navigation run over a local socket."""
from __future__ import annotations

import json
import logging
import os
import shlex
import signal
import socketserver
import subprocess
import threading
import time
import uuid
from pathlib import Path

import yaml
from robonix_api import Err, Ok, Service


service = Service(id="route_navigation", namespace="robonix/service/route_navigation")
log = logging.getLogger("route_navigation")
logging.basicConfig(level=logging.INFO, format="[route_navigation] %(levelname)s %(message)s")
_state = {"process": None, "run_id": "", "last_state": "IDLE", "detail": "ready"}
_cfg = {}
_lock = threading.RLock()
_server = None
_thread = None


def _goal_count() -> int:
    with open(_cfg["goals_path"], "r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    goals = data.get("goals", [])
    if not isinstance(goals, list) or not goals:
        raise ValueError("goals.yaml contains no goals")
    return len(goals)


def _ros_check(command: str, timeout: float = 4.0) -> tuple[bool, str]:
    shell = (
        "source /opt/ros/humble/setup.bash && "
        f"source {shlex.quote(_cfg['nav_setup'])} && "
        f"{command}"
    )
    try:
        result = subprocess.run(
            ["bash", "-lc", shell],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=timeout,
            check=False,
        )
        return result.returncode == 0, result.stdout.strip()
    except (OSError, subprocess.TimeoutExpired) as error:
        return False, type(error).__name__


def _navigation_ready() -> tuple[bool, str]:
    # Wait for localization to publish after the first lidar and IMU frames.
    odom = shlex.quote(_cfg["odom"])
    planner = shlex.quote(_cfg["planner_ready"])
    odom_ok, _ = _ros_check(
        f"ros2 topic echo {odom} --once",
        timeout=float(_cfg["odom_ready_timeout"]),
    )
    if not odom_ok:
        return False, f"No odometry on {odom}"
    ready_ok, ready_output = _ros_check(
        f"ros2 topic echo {planner} --once --qos-durability transient_local --qos-reliability reliable",
        timeout=4.0,
    )
    if not ready_ok or "data: true" not in ready_output.lower():
        return False, f"Planner not ready on {planner}"
    return True, "ready"


def _set_navigation_enabled(enabled: bool) -> tuple[bool, str]:
    value = "true" if enabled else "false"
    ok, output = _ros_check(
        "ros2 service call /nav_enable std_srvs/srv/SetBool "
        f'"{{data: {value}}}"',
        timeout=4.0,
    )
    if not ok or "success=true" not in output.replace(" ", "").lower():
        return False, output or "/nav_enable service unavailable"
    return True, output


_pending = None
_cancel_requested = threading.Event()
_output_uncertain = False
_closing = False


def _reply(accepted, message=None):
    return {"accepted": accepted, "run_id": _state["run_id"], "state": _state["last_state"],
            "message": message or _state["detail"]}


def _disable():
    global _output_uncertain
    stopped, detail = _set_navigation_enabled(False)
    _output_uncertain = not stopped
    if not stopped:
        _state.update(last_state="FAILED", detail=f"Cannot verify output disable: {detail}")
        log.error("%s", _state["detail"])
    return stopped


def _stop_group(proc):
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(proc.pid, sig)
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                proc.poll()
                os.killpg(proc.pid, 0)
                time.sleep(0.05)
        except ProcessLookupError:
            return proc.poll() is not None
    return False


def _wait_route(proc):
    code = proc.wait()
    with _lock:
        if _state["process"] is not proc:
            return
        stopped = _disable()
        if not _stop_group(proc):
            _state.update(last_state="FAILED", detail="Route processes still running")
            return
        _state["process"] = None
        if stopped:
            _state.update(last_state="SUCCEEDED" if code == 0 else "FAILED",
                          detail=f"Route exited with code {code}")


def _start_route() -> dict:
    global _pending
    with _lock:
        if _closing or _pending or _state["process"] is not None or _output_uncertain:
            return _reply(False, "Route busy or output disable unconfirmed")
        _cancel_requested.clear()
        _pending = run_id = str(uuid.uuid4())
        _state.update(run_id=run_id, last_state="NOT_READY", detail="Checking navigation")
    try:
        count = _goal_count()
        ready, detail = _navigation_ready()
    except Exception as exc:
        ready, detail = False, str(exc)
    with _lock:
        if _pending != run_id or _cancel_requested.is_set():
            return _reply(False, "Route start cancelled")
        _pending = None
        if not ready:
            _state["detail"] = detail
            return _reply(False)
        enabled, detail = _set_navigation_enabled(True)
        if not enabled or _cancel_requested.is_set():
            _state["detail"] = "Start cancelled" if enabled else f"Enable failed: {detail}"
            _disable()
            return _reply(False)
        command = (
            "source /opt/ros/humble/setup.bash && "
            f"source {shlex.quote(_cfg['nav_setup'])} && "
            "exec ros2 run ybt_nav goal.py --ros-args "
            f"-p config_path:={shlex.quote(_cfg['config_path'])} "
            f"-p goals_path:={shlex.quote(_cfg['goals_path'])} -p goal_mode:=auto"
        )
        try:
            proc = subprocess.Popen(["bash", "-lc", command], start_new_session=True)
        except OSError as exc:
            _state.update(last_state="FAILED", detail=str(exc))
            _disable()
            return _reply(False)
        _state.update(process=proc, last_state="RUNNING", detail=f"Executing {count} goals")
        threading.Thread(target=_wait_route, args=(proc,), daemon=True).start()
        return _reply(True)


def _status() -> dict:
    with _lock:
        return _reply(True)


def _cancel() -> dict:
    global _pending
    _cancel_requested.set()
    with _lock:
        _pending = None
        stopped = _disable()
        proc = _state["process"]
        if proc is not None:
            if not _stop_group(proc):
                _state.update(last_state="FAILED", detail="Route processes still running")
                return _reply(False)
            _state["process"] = None
        if stopped:
            _state.update(last_state="CANCELLED", detail="Route stopped and output disabled")
        return _reply(stopped)


class _Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.settimeout(5.0)
        try:
            request = json.loads(self.rfile.readline(4096).decode("utf-8"))
            action = request.get("action", "")
            handler = {"start": _start_route, "cancel": _cancel, "status": _status}.get(action)
            if handler is None:
                raise ValueError("Unknown navigation action")
            result = handler()
        except Exception as exc:
            log.exception("route request failed")
            result = {"accepted": False, "state": "ERROR", "message": str(exc)}
        self.wfile.write((json.dumps(result, ensure_ascii=False) + "\n").encode("utf-8"))


class _UnixServer(socketserver.ThreadingUnixStreamServer):
    daemon_threads = False


@service.on_init
def init(cfg: dict):
    global _cfg
    _cfg = {"enabled": False}
    if cfg.get("enabled", False) is False:
        return Ok()
    if cfg["enabled"] is not True:
        return Err("enabled must be a YAML boolean")
    _cfg = {
        "enabled": True,
        "socket_path": str(cfg.get("socket_path", Path.home() / ".cache" / "robonix-y20w" / "route.sock")),
        "nav_setup": str(cfg.get("nav_setup", "")),
        "config_path": str(cfg.get("config_path", "")),
        "goals_path": str(cfg.get("goals_path", "")),
        "odom_ready_timeout": float(cfg.get("odom_ready_timeout", 15.0)),
    }
    if _cfg["odom_ready_timeout"] <= 0:
        return Err("odom_ready_timeout must be greater than zero")
    for key in ("nav_setup", "config_path", "goals_path"):
        if not os.path.isabs(_cfg[key]) or not os.path.isfile(_cfg[key]):
            return Err(f"{key} does not exist: {_cfg[key]}")
    try:
        _goal_count()
        with open(_cfg["config_path"], encoding="utf-8") as stream:
            topics = yaml.safe_load(stream)["topics"]
        for key in ("odom", "planner_ready"):
            if not isinstance(topics[key], str) or not topics[key].startswith("/"):
                return Err(f"Invalid topic: {key}")
            _cfg[key] = topics[key]
    except Exception as exc:
        return Err(str(exc))
    return Ok()


@service.on_activate
def activate():
    global _server, _thread, _closing
    if not _cfg.get("enabled"):
        return Ok()
    server = None
    try:
        _closing = False
        directory = Path(_cfg["socket_path"]).parent
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        info = directory.stat()
        if directory.is_symlink() or info.st_uid != os.getuid() or info.st_mode & 0o077:
            return Err("Route socket requires a private directory owned by this user")
        server = _UnixServer(_cfg["socket_path"], _Handler)
        os.chmod(_cfg["socket_path"], 0o600)
        _thread = threading.Thread(target=server.serve_forever, name="route-navigation-socket", daemon=True)
        _thread.start()
        _server = server
        log.info("route control ready at %s", _cfg["socket_path"])
        return Ok()
    except Exception as exc:
        if server is not None:
            server.server_close()
            Path(_cfg["socket_path"]).unlink(missing_ok=True)
        return Err(f"cannot start route control socket: {exc}")


@service.on_deactivate
def deactivate():
    global _server, _closing
    if _server is None:
        if _output_uncertain or _state["process"] is not None:
            result = _cancel()
            return Ok() if result["accepted"] else Err(result["message"])
        return Ok()
    _closing = True
    _cancel_requested.set()
    _server.shutdown()
    result = _cancel()
    _server.server_close()
    _server = None
    if os.path.exists(_cfg["socket_path"]):
        os.unlink(_cfg["socket_path"])
    return Ok() if result["accepted"] else Err(result["message"])


@service.on_shutdown
def shutdown():
    return deactivate()


if __name__ == "__main__":
    service.run()
