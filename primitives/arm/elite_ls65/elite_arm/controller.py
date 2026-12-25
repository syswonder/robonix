# SPDX-License-Identifier: Apache-2.0
"""Command validation and motion dispatch for one Elite arm."""

from __future__ import annotations

import logging
import math
import threading
import time

from .kinematics import pose_msg_to_tcp
from .settings import Settings

log = logging.getLogger("elite_arm")


class Arm:
    def __init__(self, settings: Settings, backend):
        self.settings = settings
        self.backend = backend
        self.active = False
        self._cmd_lock = threading.Lock()
        self._sample = None

    def connect(self):
        self.backend.connect()

    def activate(self):
        self.active = True

    def deactivate(self):
        if self.settings.motion_enabled:
            try:
                self.backend.halt()
            except Exception as exc:
                log.warning("halt on deactivate: %s", exc)
        self.active = False

    def refresh(self):
        self._sample = self.backend.read_sample()
        return self._sample

    def _in_workspace(self, xyz) -> bool:
        lo, hi = self.settings.workspace_min, self.settings.workspace_max
        return all(lo_i <= v <= hi_i for v, lo_i, hi_i in zip(xyz, lo, hi))

    def _check_joint_step(self, target):
        if self._sample is None:
            return
        for cur, tgt, lim in zip(
            self._sample.positions, target, [self.settings.max_joint_step_rad] * 6
        ):

            delta = (float(tgt) - float(cur) + math.pi) % (2 * math.pi) - math.pi
            if abs(delta) > lim:
                raise ValueError(
                    f"joint step {abs(delta):.3f} rad exceeds {lim} rad"
                )

    def command_joints(self, names, positions, stamp: float, move_time_s: float | None = None):
        del stamp
        s = self.settings
        if not s.motion_enabled:
            raise RuntimeError("motion_enabled is false")
        if set(names) != set(s.joint_names):
            raise ValueError(f"expected joints {s.joint_names}, got {names}")
        ordered = [float(positions[names.index(n)]) for n in s.joint_names]
        self._check_joint_step(ordered)
        with self._cmd_lock:
            self.backend.move_joints(
                ordered, s.move_time_s if move_time_s is None else move_time_s
            )

    def command_pose(self, msg):
        tcp = pose_msg_to_tcp(msg.position, msg.orientation)
        self.command_pose_via_tcp(list(tcp), self.settings.move_time_s, linear=True)

    def command_pose_via_tcp(self, tcp: list[float], move_time_s: float, *, linear: bool = True):
        s = self.settings
        if not s.motion_enabled:
            raise RuntimeError("motion_enabled is false")
        if len(tcp) != 6:
            raise ValueError("TCP must have 6 numbers")
        if not self._in_workspace(tcp[:3]):
            raise ValueError(f"TCP {tcp[:3]} outside workspace")
        if self._sample is not None:
            dist = math.sqrt(sum((a - b) ** 2 for a, b in zip(self._sample.tcp[:3], tcp[:3])))
            if dist > s.max_tcp_step_m:
                raise ValueError(f"TCP step {dist:.3f} m exceeds {s.max_tcp_step_m} m")
        with self._cmd_lock:
            if linear or s.cartesian_motion == "linear":
                self.backend.move_tcp_cartesian(list(tcp), move_time_s)
            else:
                raise NotImplementedError(
                    "cartesian_motion=joint is not implemented on Elite; use linear"
                )

    def halt_motion(self):
        if self.settings.motion_enabled:
            self.backend.halt()
