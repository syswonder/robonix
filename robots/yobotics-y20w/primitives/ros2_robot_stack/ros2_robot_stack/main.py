#!/usr/bin/env python3
"""Supervise the ROS 2 lidar, localization and navigation processes."""
from __future__ import annotations

import logging
import os
import shlex
import signal
import subprocess
import threading
import time

from robonix_api import Err, Ok, Primitive


stack = Primitive(id="ros2_robot_stack", namespace="robonix/primitive/ros2_robot_stack")
log = logging.getLogger("ros2_robot_stack")
logging.basicConfig(level=logging.INFO, format="[ros2_robot_stack] %(levelname)s %(message)s")

_cfg = {}
_processes: dict[str, subprocess.Popen] = {}
_lock = threading.RLock()
_monitor_stop = threading.Event()
_monitor_thread = None


def _bool(name: str, default: bool) -> bool:
    value = _cfg.get(name, default)
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in {"1", "true", "yes", "on"}


def _ros_shell(command: str) -> str:
    setups = ["/opt/ros/humble/setup.bash", *_cfg["setups"]]
    source = " && ".join(f"source {shlex.quote(path)}" for path in setups)
    return f"{source} && exec {command}"


def _spawn(name: str, command: str) -> None:
    proc = subprocess.Popen(
        ["bash", "-lc", _ros_shell(command)],
        start_new_session=True,
    )
    _processes[name] = proc
    log.info("started %s pid=%d: %s", name, proc.pid, command)


def _stop_all() -> None:
    with _lock:
        processes = list(_processes.items())
        _processes.clear()
    for name, proc in reversed(processes):
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + 5.0
    for _, proc in processes:
        try:
            proc.wait(timeout=max(0.1, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass


def _monitor() -> None:
    while not _monitor_stop.wait(1.0):
        with _lock:
            items = list(_processes.items())
        for name, proc in items:
            code = proc.poll()
            if code is not None:
                log.error("managed process %s exited with code %s", name, code)


@stack.on_init
def init(cfg: dict):
    global _cfg
    _cfg = dict(cfg, setups=[], lio_mode=cfg.get("lio_mode", "relocation"))
    for flag, key in (("start_livox", "livox_setup"), ("start_lio", "lio_setup"),
                      ("start_navigation", "nav_setup")):
        if _bool(flag, flag != "start_navigation"):
            path = cfg.get(key, "")
            if not path or not os.path.isabs(path) or not os.path.isfile(path):
                return Err(f"{key} must point to an installed workspace setup file")
            _cfg["setups"].append(path)
    if _cfg["lio_mode"] not in {"relocation", "mapping"}:
        return Err("lio_mode must be relocation or mapping")
    return Ok()


@stack.on_activate
def activate():
    global _monitor_thread
    try:
        with _lock:
            if _processes:
                return Ok()
            if _bool("start_livox", True):
                _spawn("livox", "ros2 launch livox_ros_driver2 msg_MID360_launch.py")
            if _bool("start_lio", True):
                launch = "relocation.launch.py" if _cfg["lio_mode"] == "relocation" else "Livox_mid360.launch.py"
                _spawn("super_lio", f"ros2 launch super_lio {launch} rviz:=false")
            if _bool("start_navigation", False):
                rviz = "true" if _bool("start_rviz", False) else "false"
                _spawn(
                    "navigation",
                    "ros2 launch ybt_nav nav.launch.py "
                    "start_goal_publisher:=false "
                    f"start_rviz:={rviz}",
                )
        _monitor_stop.clear()
        _monitor_thread = threading.Thread(target=_monitor, name="ros2-stack-monitor", daemon=True)
        _monitor_thread.start()
        return Ok()
    except Exception as exc:
        _stop_all()
        return Err(f"failed to start ROS 2 stack: {exc}")


@stack.on_deactivate
def deactivate():
    _monitor_stop.set()
    _stop_all()
    return Ok()


@stack.on_shutdown
def shutdown():
    _monitor_stop.set()
    _stop_all()
    return Ok()


if __name__ == "__main__":
    stack.run()
