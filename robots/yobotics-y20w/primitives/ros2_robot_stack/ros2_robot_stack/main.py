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


def _reap_groups() -> None:
    for name, proc in list(_processes.items()):
        # Reap the leader before checking whether other group members survived.
        proc.poll()
        try:
            os.killpg(proc.pid, 0)
        except ProcessLookupError:
            if proc.poll() is not None:
                del _processes[name]
        except OSError as exc:
            log.warning("Cannot verify %s process group: %s", name, exc)


def _stop_all() -> str | None:
    # Share each deadline across groups so shutdown stays bounded.
    if not _processes:
        return None
    for sig, timeout in ((signal.SIGINT, 5.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
        for name, proc in reversed(list(_processes.items())):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                pass
            except OSError as exc:
                log.warning("Could not signal %s: %s", name, exc)
        deadline = time.monotonic() + timeout
        while _processes:
            _reap_groups()
            if not _processes:
                return None
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(0.05, remaining))
    return "Could not confirm exit of ROS process groups: " + ", ".join(_processes)


def _monitor(stop: threading.Event) -> None:
    while not stop.wait(1.0):
        with _lock:
            if stop.is_set():
                return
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
    global _monitor_stop
    with _lock:
        if _processes:
            return Err("Stop the previous ROS process groups before activating again")
        try:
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
            _monitor_stop.set()
            _monitor_stop = threading.Event()
            threading.Thread(target=_monitor, args=(_monitor_stop,),
                             name="ros2-stack-monitor", daemon=True).start()
            return Ok()
        except Exception as exc:
            _monitor_stop.set()
            cleanup = _stop_all()
            detail = f"failed to start ROS 2 stack: {exc}"
            return Err(f"{detail}. {cleanup}" if cleanup else detail)


@stack.on_deactivate
def deactivate():
    with _lock:
        _monitor_stop.set()
        error = _stop_all()
        return Err(error) if error else Ok()


@stack.on_shutdown
def shutdown():
    return deactivate()


if __name__ == "__main__":
    stack.run()
