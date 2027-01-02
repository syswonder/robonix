# SPDX-License-Identifier: MIT
# -*- coding: utf-8 -*-
# Adapted from AIIT-Roboarm (arm/jaka_ctrl_by_sdk.py), MIT License,
# Copyright (c) 2025 Xu Jinyang & Hou Yunlong. See NOTICE.
"""JakaDriver — minimal jkrc SDK adapter for the Robonix jaka_arm primitive.

Surface: connect/disconnect/stop_motion, joint & TCP feedback, joint move,
Cartesian move with controller-side IK fallback, and the serialized RS485
end-channel transport used by end-effector primitives.

Units: joints in rad (SDK native), TCP pose in m + rpy rad. Arm RC calls are
serialized by one RLock; RS485 reads take that lock per SDK call only, so
their ~1.3 s signal-table waits do not stall arm feedback.
"""
from __future__ import annotations

import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

from . import extio_bringup
from . import jaka_sdk  # noqa: F401  (platform loader; must precede jkrc)
import jkrc  # noqa: E402

from .rs485 import Rs485Transport

ABS = 0  # jkrc absolute motion

JOINT_COUNT = 6
JOINT_NAMES = [f"joint_{i}" for i in range(1, 7)]
# The controller needs a short settle wait after power_on before motion is
# enabled; end-effector RS485 setup happens afterwards in the gripper primitive.
POWER_ON_SETTLE_S = 2.0

# JAKA Mini soft limits (user manual table 5-1, degrees). Verified against
# the real arm before enabling motion; placeholder limits are from Zu3 docs.
JOINT_LIMITS_DEG = (
    (-360.0, 360.0), (-125.0, 125.0), (-130.0, 130.0),
    (-360.0, 360.0), (-120.0, 120.0), (-360.0, 360.0),
)
# j5 near 0 (wrist singularity) cannot start Cartesian moves; the controller
# enforces joint limits on linear_move itself.
SINGULAR_J5_EPS_DEG = 5.0


class JakaDriver:
    """Blocking, poll-to-wait adapter over jkrc.RC. Not thread-safe by itself;
    every RC call is guarded by the internal lock."""

    def __init__(
        self,
        ip: str,
        joint_speed_rad_s: float = 1.0,
        linear_speed_mm_s: float = 100.0,
        reach_mse_threshold_deg2: float = 1.0,
        move_timeout_s: float = 10.0,
        ik_seed_deg: list[float] | None = None,
        sdk_user: str = "jaka_sdk",
        sdk_password: str = "",
        web_user: str = "jakazu7admin",
        web_password: str = "",
        extio_submodule_id: int = 1,
        extio_autostart: bool = False,
        extio_start_timeout_s: float = 10.0,
    ):
        self._ip = ip
        self._joint_speed_rad_s = float(joint_speed_rad_s)
        self._linear_speed_mm_s = float(linear_speed_mm_s)
        self._reach_mse_threshold_deg2 = float(reach_mse_threshold_deg2)
        self._move_timeout_s = float(move_timeout_s)
        self._ik_seed_deg = (
            [float(a) for a in ik_seed_deg] if ik_seed_deg is not None else None
        )
        self._sdk_user = str(sdk_user)
        self._sdk_password = str(sdk_password)
        self._web_user = str(web_user)
        self._web_password = str(web_password)
        self._extio_submodule_id = int(extio_submodule_id)
        self._extio_autostart = bool(extio_autostart)
        self._extio_start_timeout_s = float(extio_start_timeout_s)
        self._lock = threading.RLock()
        self._rc = None
        self._rs485 = None
        # A move in flight (joint or Cartesian, plus its reach polling). RS485
        # register polling used to be suppressed meanwhile: the signal-table
        # churn competed with the controller's motion handling, and 2026-11-12
        # a concurrent poll ended in a jkrc SIGSEGV mid-move. On 2026-12-29
        # real-hardware concurrent stress testing passed under the current
        # _lock + _bus_lock + single-entry add/update/get/del protocol, so
        # RS485 reads are no longer suppressed while the arm moves.
        self._motion_lock = threading.Lock()
        self._motion_depth = 0
        self._connected = False
        # Serializes full motion sequences (issue + wait for arrival) across
        # the ROS command worker and the MCP motion tools. Reentrant because
        # move_pose falls back to move_joints_rad in the same thread.
        self._motion_exec_lock = threading.RLock()
        # Set by stop_motion() so an in-flight wait loop returns promptly.
        self._abort_event = threading.Event()
        # Reason for the most recent failed motion command ("" on success).
        self._last_error: str = ""

    @property
    def last_error(self) -> str:
        return self._last_error

    def _begin_motion(self) -> None:
        with self._motion_lock:
            self._motion_depth += 1

    def _end_motion(self) -> None:
        with self._motion_lock:
            self._motion_depth = max(0, self._motion_depth - 1)

    @property
    def motion_active(self) -> bool:
        with self._motion_lock:
            return self._motion_depth > 0

    # ---------- lifecycle ----------

    def connect(self) -> None:
        """Login, power on, optionally start the extended-IO slave, and enable.

        A non-empty ``sdk_password`` selects the gRPC session required by the
        controller's extended-IO calls; an empty password keeps the legacy
        ``login()`` session. When ``extio_autostart`` is enabled on a gRPC
        session, a stopped extended-IO slave is recovered while the arm is
        powered but still disarmed.

        The RS485 end channel is configured by the end-effector primitive
        through ``rs485_transport()`` after this method returns: power_on
        resets the channel configuration, so it must not be set up before.
        """
        with self._lock:
            if self._connected:
                return
            self._rc = jkrc.RC(self._ip)
            if self._sdk_password:
                ret = self._rc.login(1, self._sdk_user, self._sdk_password)
            else:
                ret = self._rc.login()
            if ret[0] != 0:
                raise ConnectionError(f"JAKA login failed ({self._ip}): {ret}")
            self._rs485 = Rs485Transport(self._rc, self._lock)
            power = self._rc.power_on()
            if power and power[0] != 0:
                print(f"[jaka_arm] power_on returned {power}", flush=True)
            time.sleep(POWER_ON_SETTLE_S)
            if (
                self._sdk_password
                and self._extio_autostart
                and not extio_bringup.running(self._rc)
            ):
                ok, reason = extio_bringup.ensure_running(
                    self._rc, self._ip, self._extio_submodule_id,
                    self._web_user, self._web_password,
                    self._extio_start_timeout_s,
                )
                if not ok:
                    raise ConnectionError(
                        f"extended-IO slave {self._extio_submodule_id} is not "
                        f"running and could not be started: {reason}"
                    )
                print(
                    f"[jaka_arm] extended-IO slave "
                    f"{self._extio_submodule_id} started by the provider",
                    flush=True,
                )
            self._rc.enable_robot()
            self._connected = True

    def disconnect(self) -> None:
        """Idempotent teardown: leave drag mode, stop motion, power off, logout.

        Mirrors AIIT disconnect_arm; every step is best-effort so a partially
        connected controller still releases cleanly.
        """
        with self._lock:
            if not self._connected:
                return
            for step in (
                lambda: self._rc.drag_mode_enable(False),
                lambda: self._rc.enable_robot(),
                lambda: self._rc.motion_abort(),
                lambda: self._rc.disable_robot(),
                lambda: self._rc.power_off(),
                lambda: self._rc.logout(),
            ):
                try:
                    step()
                except Exception as exc:  # noqa: BLE001
                    print(f"[jaka_arm] disconnect step failed: {exc}", flush=True)
            self._connected = False
            self._rs485 = None
            self._rc = None

    def rs485_transport(self) -> Rs485Transport | None:
        """RS485 end-channel transport bound to the live controller session."""
        if not self._connected or self._rs485 is None:
            return None
        return self._rs485

    def stop_motion(self) -> None:
        self._abort_event.set()
        with self._lock:
            if self._connected:
                try:
                    self._rc.motion_abort()
                except Exception as exc:  # noqa: BLE001
                    print(f"[jaka_arm] motion_abort failed: {exc}", flush=True)

    def get_robot_status(self) -> tuple[bool | None, list[str]]:
        """Query the controller's live enable/fault state.

        Returns ``(enabled, faults)``; ``enabled`` is None when the status
        query itself failed, so callers can tell "disabled" from "unknown".
        Never uses a cached acknowledgement from enable_robot().
        """
        with self._lock:
            if not self._connected or self._rc is None:
                return False, []
            try:
                ret = self._rc.get_robot_status()
            except Exception as exc:  # noqa: BLE001
                print(f"[jaka_arm] get_robot_status failed: {exc}", flush=True)
                return None, ["controller status query failed"]
            if not ret or ret[0] != 0:
                code = ret[0] if ret else None
                print(f"[jaka_arm] get_robot_status error {code}", flush=True)
                return None, ["controller status query failed"]
            status = ret[1]

            enabled = None
            faults: list[str] = []
            if isinstance(status, dict):
                for key in ("enabled", "enable", "is_enabled", "enable_state"):
                    if key in status:
                        enabled = bool(status[key])
                        break
                err = status.get("errcode",
                                 status.get("err_code",
                                            status.get("error_code", 0)))
                if err:
                    faults.append(f"controller error code {err}")
                if status.get("protective_stop"):
                    faults.append("protective stop")
                if status.get("emergency_stop") or status.get("isInEstop"):
                    faults.append("emergency stop")
            elif isinstance(status, (list, tuple)) and len(status) >= 4:
                # jkrc returns RobotStatus fields positionally:
                # [errcode, inpos, powered_on, enabled, rapidrate,
                #  protective_stop, emergency_stop, ...].
                if status[0]:
                    faults.append(f"controller error code {status[0]}")
                enabled = bool(status[3])
                if len(status) > 5 and status[5]:
                    faults.append("protective stop")
                if len(status) > 6 and status[6]:
                    faults.append("emergency stop")

            estop_fn = getattr(self._rc, "is_in_estop", None)
            if estop_fn is not None:
                try:
                    estop = estop_fn()
                    if (estop and estop[0] == 0 and len(estop) > 1
                            and estop[1] and "emergency stop" not in faults):
                        faults.append("emergency stop")
                except Exception:  # noqa: BLE001
                    pass

        if enabled is None:
            faults.append("controller enabled state unavailable")
        return enabled, faults

    def is_enabled(self) -> bool | None:
        """Measured controller enable state (None if unreadable)."""
        enabled, _ = self.get_robot_status()
        return enabled

    def _is_in_pos(self) -> bool | None:
        """Controller in-position flag (None if unavailable or unreadable)."""
        try:
            with self._lock:
                if not self._connected or self._rc is None:
                    return None
                ret = self._rc.get_robot_status()
            if not ret or ret[0] != 0:
                return None
            status = ret[1]
            if isinstance(status, dict):
                return bool(status["inpos"]) if "inpos" in status else None
            if isinstance(status, (list, tuple)) and len(status) >= 2:
                return bool(status[1])
        except Exception:  # noqa: BLE001
            return None
        return None

    def enable_once(self) -> bool:
        """Issue one enable request and report its acknowledgement."""
        with self._lock:
            if not self._connected or self._rc is None:
                return False
            ret = self._rc.enable_robot()
            return bool(ret and ret[0] == 0)

    def check_pose(self, pos_m: list[float], rpy_rad: list[float]) -> tuple[bool, str]:
        """Controller IK + limit check; never moves. Returns (ok, reason)."""
        if len(pos_m) != 3 or len(rpy_rad) != 3:
            return False, "pose must be [x, y, z] metres and [rx, ry, rz] radians"
        if not all(np.isfinite([*pos_m, *rpy_rad])):
            return False, "pose must be finite"
        joints = self.get_joint_positions_rad()
        if joints is None:
            return False, "no joint feedback from the controller"
        pose_mm_rpy = [pos_m[0] * 1000, pos_m[1] * 1000, pos_m[2] * 1000, *rpy_rad]
        if self._solve_ik_deg(pose_mm_rpy, joints) is None:
            return False, "no IK solution inside the joint limits"
        return True, ""

    def solve_ik_rad(
        self, pos_m: list[float], rpy_rad: list[float]
    ) -> list[float] | None:
        """Return controller IK joints in radians without commanding motion."""
        if len(pos_m) != 3 or len(rpy_rad) != 3:
            return None
        if not all(np.isfinite([*pos_m, *rpy_rad])):
            return None
        joints = self.get_joint_positions_rad()
        if joints is None:
            return None
        pose_mm_rpy = [pos_m[0] * 1000, pos_m[1] * 1000, pos_m[2] * 1000, *rpy_rad]
        solution = self._solve_ik_deg(pose_mm_rpy, joints)
        if solution is None:
            return None
        return [float(np.radians(a)) for a in solution]

    # ---------- feedback ----------

    def get_joint_positions_rad(self) -> list[float] | None:
        with self._lock:
            if not self._connected:
                return None
            ret = self._rc.get_actual_joint_position()
            if ret[0] != 0:
                print(f"[jaka_arm] get_actual_joint_position error {ret[0]}", flush=True)
                return None
            return [float(a) for a in ret[1]]

    def get_tcp_pose(self) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
        """TCP pose as ((x, y, z) m, (rx, ry, rz) rad, R = Rz·Ry·Rx order)."""
        with self._lock:
            if not self._connected:
                return None
            ret = self._rc.get_actual_tcp_position()
            if ret[0] != 0:
                print(f"[jaka_arm] get_actual_tcp_position error {ret[0]}", flush=True)
                return None
            x, y, z, rx, ry, rz = ret[1]
            return (x / 1000.0, y / 1000.0, z / 1000.0), (float(rx), float(ry), float(rz))

    # ---------- motion ----------

    @staticmethod
    def _within_limits(angles_rad: list[float]) -> bool:
        return all(
            lo - 1e-6 <= np.degrees(a) <= hi + 1e-6
            for a, (lo, hi) in zip(angles_rad, JOINT_LIMITS_DEG, strict=True)
        )

    def move_joints_rad(self, positions_rad: list[float], speed_scale: float = 1.0) -> bool:
        """Start a joint move (non-blocking SDK call) and wait until reached.

        State reads keep flowing between polls, so Soma's freshness window is
        not held up by a long blocking SDK call. `speed_scale` is the caller's
        0..1 fraction of the configured joint speed.
        """
        self._last_error = ""
        if len(positions_rad) != JOINT_COUNT:
            raise ValueError(f"expected {JOINT_COUNT} joint positions")
        if not all(np.isfinite(positions_rad)):
            raise ValueError("joint positions must be finite")
        if not self._within_limits(positions_rad):
            self._last_error = "joint target out of limits"
            print(f"[jaka_arm] joint target out of limits: "
                  f"{[round(np.degrees(a), 1) for a in positions_rad]}", flush=True)
            return False
        speed = max(self._joint_speed_rad_s * min(max(speed_scale, 0.01), 1.0), 0.01)
        with self._motion_exec_lock:
            if not self.motion_active:
                self._abort_event.clear()
            self._begin_motion()
            try:
                with self._lock:
                    if not self._connected:
                        self._last_error = "controller is not connected"
                        return False
                    if self._abort_event.is_set():
                        self._last_error = "motion aborted"
                        return False
                    ret = self._rc.joint_move(positions_rad, ABS, False, speed)
                    if ret[0] != 0:
                        self._last_error = f"joint_move failed ({ret[0]})"
                        print(f"[jaka_arm] joint_move error {ret[0]}", flush=True)
                        return False
                return self._wait_reached(positions_rad)
            finally:
                self._end_motion()

    def move_pose(
        self,
        pos_m: list[float],
        rpy_rad: list[float],
        speed_scale: float = 1.0,
        path: str | None = None,
    ) -> bool:
        """Cartesian move.

        ``path`` selects the motion semantics:
          * ``None``     - legacy hybrid: linear_move first, fall back to IK
          * ``"free"``   - controller IK plus a joint-space move (no linear)
          * ``"linear"`` - strict Cartesian linear_move, no IK fallback

        ``speed_scale`` is the caller's 0..1 fraction of the configured speed.
        """
        self._last_error = ""
        if path not in (None, "free", "linear"):
            raise ValueError(f"unsupported path {path!r}")
        with self._motion_exec_lock:
            if not self.motion_active:
                self._abort_event.clear()
            self._begin_motion()
            try:
                return self._move_pose_inner(pos_m, rpy_rad, speed_scale, path)
            finally:
                self._end_motion()

    def _move_pose_inner(
        self,
        pos_m: list[float],
        rpy_rad: list[float],
        speed_scale: float = 1.0,
        path: str | None = None,
    ) -> bool:
        pose = [pos_m[0] * 1000, pos_m[1] * 1000, pos_m[2] * 1000, *rpy_rad]
        speed_mm_s = max(
            self._linear_speed_mm_s * min(max(speed_scale, 0.01), 1.0), 1.0
        )

        joints = self.get_joint_positions_rad()
        if joints is None:
            self._last_error = "no joint feedback from the controller"
            return False
        if path != "free":
            j5_deg = np.degrees(joints[4])
            near_singular = abs(j5_deg) < SINGULAR_J5_EPS_DEG
            if near_singular:
                if path == "linear":
                    self._last_error = "linear path rejected: j5 near singularity"
                    print("[jaka_arm] linear path rejected: j5 near singularity",
                          flush=True)
                    return False
            else:
                with self._lock:
                    if not self._connected:
                        self._last_error = "controller is not connected"
                        return False
                    if self._abort_event.is_set():
                        self._last_error = "motion aborted"
                        return False
                    ret = self._rc.linear_move(pose, ABS, False, speed_mm_s)
                if ret[0] == 0:
                    if self._wait_pose_reached(tuple(pos_m), tuple(rpy_rad)):
                        return True
                    if self._abort_event.is_set():
                        return False
                    if path == "linear":
                        print("[jaka_arm] linear_move failed (0) on linear path",
                              flush=True)
                        return False
                    print("[jaka_arm] linear_move arrival not confirmed, "
                          "falling back to IK", flush=True)
                else:
                    if self._abort_event.is_set():
                        self._last_error = "motion aborted"
                        return False
                    if path == "linear":
                        self._last_error = (
                            f"linear_move failed ({ret[0]}) on linear path"
                        )
                        print(f"[jaka_arm] linear_move failed ({ret[0]}) on linear path",
                              flush=True)
                        return False
                    print(f"[jaka_arm] linear_move failed ({ret[0]}), falling back to IK",
                          flush=True)

        solution = self._solve_ik_deg(pose, joints)
        if solution is None:
            self._last_error = "no IK solution within limits"
            print(f"[jaka_arm] no IK solution within limits for pose "
                  f"{[round(v, 2) for v in pose]}", flush=True)
            return False
        return self.move_joints_rad(
            [float(np.radians(a)) for a in solution], speed_scale=speed_scale
        )

    # ---------- internals ----------

    def _wait_reached(self, target_rad: list[float]) -> bool:
        """Poll joint feedback until MSE vs target drops below threshold.

        The pick-stack status check also requires every joint within 0.5 deg,
        so the wait additionally caps the worst joint error at 0.4 deg. A
        result is only accepted after two consecutive stationary joint frames
        (<= 0.002 rad apart) and while the controller is not reporting
        in-position false.
        """
        deadline = time.monotonic() + self._move_timeout_s
        prev_joints: list[float] | None = None
        while time.monotonic() < deadline:
            if self._abort_event.is_set():
                print("[jaka_arm] wait_until_reached aborted", flush=True)
                self._last_error = "wait_until_reached aborted"
                return False
            current = self.get_joint_positions_rad()
            if current is not None and len(current) == len(target_rad):
                errors_deg = [
                    abs(np.degrees(c) - np.degrees(t))
                    for c, t in zip(current, target_rad, strict=True)
                ]
                mse_deg2 = sum(e * e for e in errors_deg) / len(errors_deg)
                if (
                    mse_deg2 <= self._reach_mse_threshold_deg2
                    and max(errors_deg) <= 0.4
                ):
                    stationary = (
                        prev_joints is not None
                        and len(prev_joints) == len(current)
                        and max(
                            abs(a - b)
                            for a, b in zip(current, prev_joints, strict=True)
                        ) <= 0.002
                    )
                    if stationary and self._is_in_pos() is not False:
                        return True
                prev_joints = current
            else:
                prev_joints = None
            time.sleep(0.05)
        print(f"[jaka_arm] wait_until_reached timeout ({self._move_timeout_s}s)",
              flush=True)
        self._last_error = "wait_until_reached timeout"
        return False

    def _wait_pose_reached(
        self,
        target_m: tuple[float, float, float],
        target_rpy: tuple[float, float, float] | None = None,
    ) -> bool:
        deadline = time.monotonic() + self._move_timeout_s
        prev_joints: list[float] | None = None
        while time.monotonic() < deadline:
            if self._abort_event.is_set():
                print("[jaka_arm] wait_pose_reached aborted", flush=True)
                self._last_error = "wait_pose_reached aborted"
                return False
            pose = self.get_tcp_pose()
            joints = self.get_joint_positions_rad()
            if pose is not None:
                pos = pose[0]
                dist = sum((p - t) ** 2 for p, t in zip(pos, target_m, strict=True)) ** 0.5
                pose_ok = dist <= 0.001  # 1 mm; the pick stack verifies at 1.5 mm
                if pose_ok and target_rpy is not None:
                    current_rot = Rotation.from_euler("xyz", pose[1])
                    target_rot = Rotation.from_euler("xyz", target_rpy)
                    angle_deg = np.degrees(
                        (current_rot.inv() * target_rot).magnitude()
                    )
                    pose_ok = angle_deg <= 1.0
                if pose_ok and joints is not None:
                    stationary = (
                        prev_joints is not None
                        and len(prev_joints) == len(joints)
                        and max(
                            abs(a - b)
                            for a, b in zip(joints, prev_joints, strict=True)
                        ) <= 0.002
                    )
                    if stationary and self._is_in_pos() is not False:
                        return True
            prev_joints = joints
            time.sleep(0.05)
        print(f"[jaka_arm] wait_pose_reached timeout ({self._move_timeout_s}s)",
              flush=True)
        self._last_error = "wait_pose_reached timeout"
        return False

    def _solve_ik_deg(self, pose_mm_rpy: list[float], ref_rad: list[float]) -> list[float] | None:
        """Controller IK with limit repair: nearest branch, then wrist flip,
        then the configured fallback seed when one is set (AIIT strategy)."""
        seeds = [ref_rad]
        if self._ik_seed_deg:
            seeds.append([float(np.radians(a)) for a in self._ik_seed_deg])
        for seed in seeds:
            with self._lock:
                if not self._connected:
                    return None
                ret = self._rc.kine_inverse(seed, pose_mm_rpy)
            if ret[0] != 0:
                continue
            solution = [float(np.degrees(a)) for a in ret[1]]
            if self._within_limits([float(np.radians(a)) for a in solution]):
                return solution
            flipped = self._wrist_flip(solution)
            if self._within_limits([float(np.radians(a)) for a in flipped]):
                return flipped
        return None

    @staticmethod
    def _wrist_flip(angles_deg: list[float]) -> list[float]:
        """Wrist-equivalent configuration (j4∓180, -j5, j6±180); same TCP pose."""
        flip = 180.0 if angles_deg[3] > 0 else -180.0
        return [
            angles_deg[0], angles_deg[1], angles_deg[2],
            angles_deg[3] - flip, -angles_deg[4], angles_deg[5] + flip,
        ]
