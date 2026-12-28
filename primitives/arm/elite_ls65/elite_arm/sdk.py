# SPDX-License-Identifier: Apache-2.0
"""Elite CS SDK: RTSI feedback with EliteDriver or Primary motion."""

from __future__ import annotations

import importlib
import logging
import math
import os
import socket
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .settings import Settings

log = logging.getLogger("elite_arm")


def _import_cs():
    try:
        return importlib.import_module("elite_cs_sdk")
    except ImportError as exc:
        raise ImportError(
            "elite_cs_sdk is not on PYTHONPATH; build Elite_Robots_CS_SDK_Python "
            "and set ELITE_CS_SDK_PYTHON"
        ) from exc


def _detect_local_ip(peer: str) -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((peer, 9))
            return s.getsockname()[0]
    except OSError:
        return ""


def _sdk_script_path(cs) -> str:
    pkg = Path(cs.__file__).resolve().parent
    script = pkg / "external_control.script"
    if script.is_file():
        return str(script)
    raise FileNotFoundError(f"external_control.script not found beside elite_cs_sdk ({pkg})")


@dataclass
class Sample:
    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    tcp: tuple[float, ...]


class EliteSdkBackend:
    """One RTSI reader and optional EliteDriver writer for a single arm."""

    def __init__(self, settings: Settings):
        self.settings = settings
        self._cs = None
        self._rtsi = None
        self._out_recipe = None
        self._driver = None
        self._primary = None
        self._dashboard = None
        self._controller_exceptions: list[str] = []
        self._exception_lock = threading.Lock()
        self._rtsi_lock = threading.Lock()
        self._motion_lock = threading.Lock()
        self._last_positions: list[float] | None = None
        self._last_vel: list[float] | None = None
        self._rtsi_out_vars: tuple[str, ...] = ()

    def _setup_output_recipe(self, rtsi, hz: float):

        candidates = (
            ("actual_joint_positions", "actual_qd", "actual_TCP_pose"),
            ("actual_joint_positions", "actual_TCP_pose"),
        )
        last_exc: Exception | None = None
        for out_vars in candidates:
            try:
                recipe = rtsi.setupOutputRecipe(list(out_vars), hz)
                if recipe:
                    if "actual_qd" not in out_vars:
                        log.info(
                            "RTSI recipe without actual_qd (controller unsupported); velocities will be 0"
                        )
                    return recipe, out_vars
            except Exception as exc:
                last_exc = exc
                log.warning("RTSI output recipe %s: %s", list(out_vars), exc)
        raise ConnectionError(
            "RTSI output recipe setup failed"
        ) from last_exc

    def connect(self):
        cs = _import_cs()
        self._cs = cs
        last_err: Exception | None = None
        n = max(1, int(self.settings.connect_retries))
        interval = float(self.settings.connect_retry_interval_s)
        for attempt in range(1, n + 1):
            rtsi = cs.RtsiClientInterface()
            try:
                # SDK connect() is void in bindings — always returns None; use isConnected().
                rtsi.connect(self.settings.host, self.settings.rtsi_port)
                if not rtsi.isConnected():
                    raise ConnectionError(
                        f"RTSI connect failed: {self.settings.host}:{self.settings.rtsi_port}"
                    )
                if not rtsi.negotiateProtocolVersion():
                    raise ConnectionError("RTSI protocol negotiation failed")
                hz = min(self.settings.rtsi_hz, 250.0)
                self._out_recipe, self._rtsi_out_vars = self._setup_output_recipe(
                    rtsi, hz
                )
                if not rtsi.start():
                    raise ConnectionError("RTSI output recipe / start failed")
                self._rtsi = rtsi
                log.info(
                    "RTSI streaming @ %.1f Hz from %s (attempt %d/%d)",
                    hz,
                    self.settings.host,
                    attempt,
                    n,
                )
                break
            except Exception as exc:
                last_err = exc
                log.warning("RTSI attempt %d/%d failed: %s", attempt, n, exc)
                try:
                    rtsi.disconnect()
                except Exception:
                    pass
                if attempt < n:
                    time.sleep(interval)
        else:
            raise ConnectionError(str(last_err)) from last_err

        dash = cs.DashboardClientInterface()
        dash.connect(self.settings.host, self.settings.dashboard_port)
        self._dashboard = dash

        if self.settings.motion_enabled and self.settings.motion_backend == "primary":
            primary = cs.PrimaryClientInterface()
            if not primary.connect(self.settings.host, self.settings.primary_port):
                raise ConnectionError(
                    f"Primary connect failed: {self.settings.host}:{self.settings.primary_port}"
                )
            primary.registerRobotExceptionCallback(self._on_primary_exception)
            self._primary = primary
            if self.settings.auto_power_on:
                if not primary.powerOn():
                    raise RuntimeError("power on failed")
                if not primary.brakeRelease():
                    raise RuntimeError("brake release failed")
            robot_mode = getattr(dash.robotMode(), "name", str(dash.robotMode()))
            safety_mode = getattr(dash.safetyMode(), "name", str(dash.safetyMode()))
            if robot_mode != "RUNNING" or safety_mode != "NORMAL":
                raise RuntimeError(
                    f"robot not ready: robot={robot_mode} safety={safety_mode}"
                )
            log.info(
                "Primary motion ready on %s:%d (robot=%s safety=%s)",
                self.settings.host,
                self.settings.primary_port,
                robot_mode,
                safety_mode,
            )
        elif self.settings.motion_enabled:
            local = (
                self.settings.local_ip
                or os.environ.get("ELITE_ARM_LOCAL_IP", "").strip()
                or _detect_local_ip(self.settings.host)
            )
            log.info("EliteDriver local_ip for robot callback: %s", local or "(auto)")
            if local.startswith("127.") and self.settings.host.startswith("127."):
                raise RuntimeError(
                    f"local_ip={local!r} cannot receive the robot callback over SSH -R; "
                    "set the instance local_ip or ELITE_ARM_LOCAL_IP "
                    "to a robot-reachable address, e.g. 192.168.1.10"
                )
            cfg = cs.EliteDriverConfig()
            cfg.robot_ip = self.settings.host
            cfg.local_ip = local
            cfg.headless_mode = bool(self.settings.headless_mode)
            cfg.script_file_path = _sdk_script_path(cs)
            self._driver = cs.EliteDriver(cfg)
            if self.settings.auto_power_on:
                primary = self._driver.primaryPort()
                if not primary.powerOn():
                    raise RuntimeError("power on failed")
                if not primary.brakeRelease():
                    raise RuntimeError("brake release failed")
            if cfg.headless_mode:
                if not self._driver.sendExternalControlScript():
                    raise RuntimeError("sendExternalControlScript failed")
                wait_s = float(
                    os.environ.get(
                        "ELITE_MOTION_CONNECT_TIMEOUT_S",
                        self.settings.motion_connect_timeout_s,
                    )
                )
                deadline = time.monotonic() + max(15.0, wait_s)
                while not self._driver.isRobotConnected():
                    if time.monotonic() > deadline:
                        raise RuntimeError(
                            "external control script did not connect "
                            f"(local_ip={local!r}, waited {wait_s:.0f}s; "
                            "check robot callback routing and ELITE_ARM_LOCAL_IP)"
                        )
                    time.sleep(0.1)
            else:
                log.warning(
                    "headless_mode=false: start External Control on the teach pendant"
                )
            log.info("EliteDriver ready (motion enabled)")

    def close(self):
        if self._driver is not None:
            try:
                self._driver.stopControl()
            except Exception as exc:
                log.error("stopControl: %s", exc)
            self._driver = None
        if self._primary is not None:
            try:
                self._primary.disconnect()
            except Exception as exc:
                log.error("Primary disconnect: %s", exc)
            self._primary = None
        if self._rtsi is not None:
            try:
                self._rtsi.pause()
                self._rtsi.disconnect()
            except Exception as exc:
                log.error("RTSI disconnect: %s", exc)
            self._rtsi = None
        if self._dashboard is not None:
            try:
                self._dashboard.disconnect()
            except Exception as exc:
                log.error("dashboard disconnect: %s", exc)
            self._dashboard = None

    def _list6(self, value: Any) -> list[float]:
        if hasattr(value, "__iter__"):
            out = [float(v) for v in value]
            if len(out) != 6:
                raise ValueError(f"expected 6 values, got {len(out)}")
            return out
        raise TypeError(f"unexpected RTSI value type: {type(value)}")

    def read_sample(self) -> Sample:
        if self._rtsi is None or self._out_recipe is None:
            raise RuntimeError("RTSI not connected")
        with self._rtsi_lock:
            recipes = [self._out_recipe]


            for attempt in range(5):
                if self._rtsi.receiveData(recipes, read_newest=True) >= 0:
                    break
                if attempt < 4:
                    time.sleep(0.02)
            else:
                raise RuntimeError("RTSI receive failed after 5 attempts")
            sample = recipes[0]
            positions = self._list6(sample.getValue("actual_joint_positions"))
            if "actual_qd" in self._rtsi_out_vars:
                try:
                    velocities = self._list6(sample.getValue("actual_qd"))
                except Exception:
                    velocities = [0.0] * 6
            else:
                velocities = [0.0] * 6
            tcp = self._list6(sample.getValue("actual_TCP_pose"))
        return Sample(tuple(positions), tuple(velocities), tuple(tcp))

    @staticmethod
    def _numbers(values) -> str:
        return ", ".join(f"{float(value):.12g}" for value in values)

    def _on_primary_exception(self, exc) -> None:
        try:
            message = (
                f"{getattr(exc.getType(), 'name', exc.getType())}: {exc.getMessage()} "
                f"(line={exc.getLine()}, column={exc.getColumn()})"
            )
        except Exception:
            message = repr(exc)
        with self._exception_lock:
            self._controller_exceptions.append(message)
        log.error("Primary controller exception: %s", message)

    def _send_primary(self, statement: str) -> None:
        if self._primary is None:
            raise RuntimeError("Primary motion is not connected")
        with self._exception_lock:
            self._controller_exceptions.clear()
        script = f"def robonix_move():\n  {statement}\nend\n"
        if not self._primary.sendScript(script):
            raise RuntimeError(f"Primary sendScript failed: {statement}")

    def _raise_primary_exception(self) -> None:
        with self._exception_lock:
            errors = list(self._controller_exceptions)
        if errors:
            raise RuntimeError("; ".join(errors))

    def _speed_scale(self, move_time_s: float) -> float:
        # pick runtime expresses speed as base_move_time / speed_scale.
        if move_time_s <= 0:
            return 1.0
        return max(0.05, min(1.0, self.settings.move_time_s / move_time_s))

    def _wait_primary_joints(self, start, target, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        stable = 0
        while time.monotonic() < deadline:
            self._raise_primary_exception()
            sample = self.read_sample()
            error = max(abs(a - b) for a, b in zip(sample.positions, target))
            if error <= self.settings.joint_tolerance_rad:
                stable += 1
                if stable >= 3:
                    return
            else:
                stable = 0
            time.sleep(0.05)
        if max(abs(a - b) for a, b in zip(start, target)) <= self.settings.joint_tolerance_rad:
            return
        raise TimeoutError("Primary movej did not reach target")

    def _wait_primary_tcp(self, start, target, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        stable = 0
        while time.monotonic() < deadline:
            self._raise_primary_exception()
            sample = self.read_sample()
            error = math.dist(sample.tcp[:3], target[:3])
            if error <= self.settings.tcp_tolerance_m:
                stable += 1
                if stable >= 3:
                    return
            else:
                stable = 0
            time.sleep(0.05)
        if math.dist(start[:3], target[:3]) <= self.settings.tcp_tolerance_m:
            return
        raise TimeoutError("Primary movel did not reach target")

    def move_joints(self, joints: list[float], move_time_s: float) -> bool:
        if not self.settings.motion_enabled:
            raise RuntimeError("motion is disabled")
        if self.settings.motion_backend == "primary":
            with self._motion_lock:
                start = self.read_sample().positions
                target = [float(value) for value in joints]
                scale = self._speed_scale(move_time_s)
                speed = self.settings.joint_speed_rad_s * scale
                acceleration = self.settings.joint_accel_rad_s2 * scale
                delta = max(abs(a - b) for a, b in zip(start, target))
                timeout = max(20.0, delta / max(speed, 1e-6) + 20.0)
                self._send_primary(
                    f"movej([{self._numbers(target)}], a={acceleration:.12g}, "
                    f"v={speed:.12g}, r=0)"
                )
                self._wait_primary_joints(start, target, timeout)
                return True
        if self._driver is None:
            raise RuntimeError("EliteDriver motion is not connected")
        cs = self._cs
        with self._motion_lock:
            done = threading.Event()
            result_holder: list[Any] = []

            def cb(res):
                result_holder.append(res)
                done.set()

            self._driver.setTrajectoryResultCallback(cb)
            if not self._driver.writeTrajectoryControlAction(
                cs.TrajectoryControlAction.START, 1, 200
            ):
                raise RuntimeError("trajectory START failed")
            if not self._driver.writeTrajectoryPoint(joints, move_time_s, 0, False):
                raise RuntimeError("writeTrajectoryPoint failed")
            deadline = time.monotonic() + move_time_s + 15.0
            while not done.is_set():
                if time.monotonic() > deadline:
                    raise TimeoutError("joint motion timed out")
                self._driver.writeTrajectoryControlAction(
                    cs.TrajectoryControlAction.NOOP, 0, 200
                )
                time.sleep(0.01)
            self._driver.writeIdle(0)
            ok = result_holder and result_holder[-1] == cs.TrajectoryMotionResult.SUCCESS
            if not ok:
                raise RuntimeError(f"joint motion result: {result_holder[-1] if result_holder else 'none'}")
            return True

    def move_tcp_cartesian(self, tcp: list[float], move_time_s: float) -> bool:
        if not self.settings.motion_enabled:
            raise RuntimeError("motion is disabled")
        if self.settings.motion_backend == "primary":
            with self._motion_lock:
                start = self.read_sample().tcp
                target = [float(value) for value in tcp]
                scale = self._speed_scale(move_time_s)
                speed = self.settings.linear_speed_m_s * scale
                acceleration = self.settings.linear_accel_m_s2 * scale
                distance = math.dist(start[:3], target[:3])
                timeout = max(20.0, distance / max(speed, 1e-6) + 20.0)
                # Elite CS movel accepts a six-number list; p[...] is not valid here.
                self._send_primary(
                    f"movel([{self._numbers(target)}], a={acceleration:.12g}, "
                    f"v={speed:.12g}, r=0)"
                )
                self._wait_primary_tcp(start, target, timeout)
                return True
        if self._driver is None:
            raise RuntimeError("EliteDriver motion is not connected")
        cs = self._cs
        with self._motion_lock:
            done = threading.Event()
            result_holder: list[Any] = []

            def cb(res):
                result_holder.append(res)
                done.set()

            self._driver.setTrajectoryResultCallback(cb)
            if not self._driver.writeTrajectoryControlAction(
                cs.TrajectoryControlAction.START, 1, 200
            ):
                raise RuntimeError("trajectory START failed")
            if not self._driver.writeTrajectoryPoint(tcp, move_time_s, 0, True):
                raise RuntimeError("writeTrajectoryPoint (cartesian) failed")
            deadline = time.monotonic() + move_time_s + 15.0
            while not done.is_set():
                if time.monotonic() > deadline:
                    raise TimeoutError("cartesian motion timed out")
                self._driver.writeTrajectoryControlAction(
                    cs.TrajectoryControlAction.NOOP, 0, 200
                )
                time.sleep(0.01)
            self._driver.writeIdle(0)
            ok = result_holder and result_holder[-1] == cs.TrajectoryMotionResult.SUCCESS
            if not ok:
                raise RuntimeError(
                    f"cartesian motion result: {result_holder[-1] if result_holder else 'none'}"
                )
            return True

    def halt(self):
        if self._primary is not None:
            try:
                self._send_primary("stopj(2)")
            except Exception as exc:
                log.warning("Primary stopj during halt: %s", exc)
        if self._driver is not None:
            try:
                self._driver.writeIdle(0)
            except Exception as exc:
                log.warning("writeIdle during halt: %s", exc)
