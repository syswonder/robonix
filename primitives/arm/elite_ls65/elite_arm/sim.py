# SPDX-License-Identifier: Apache-2.0
"""Offline stand-in for development without a controller."""

from __future__ import annotations

import copy
import threading
import time

from .sdk import Sample
from .settings import Settings


class SimBackend:
    def __init__(self, settings: Settings):
        self._settings = settings
        self._lock = threading.Lock()
        joints = list(settings.sim.initial_joints)
        self._joints = joints
        self._vels = [0.0] * 6
        self._tcp = list(settings.sim.tcp_pose)
        self._target_joints = copy.copy(joints)
        self._target_tcp = copy.copy(self._tcp)
        self._motion_deadline = 0.0

    def connect(self):
        return None

    def close(self):
        return None

    def activate(self):
        return None

    def deactivate(self):
        return None

    def _blend_motion(self):
        now = time.monotonic()
        if now >= self._motion_deadline:
            self._joints = copy.copy(self._target_joints)
            self._tcp = copy.copy(self._target_tcp)
            self._vels = [0.0] * 6
            return
        alpha = 0.5
        self._joints = [
            a + (b - a) * alpha for a, b in zip(self._joints, self._target_joints)
        ]
        self._tcp = [a + (b - a) * alpha for a, b in zip(self._tcp, self._target_tcp)]

    def read_sample(self) -> Sample:
        with self._lock:
            self._blend_motion()
            return Sample(
                tuple(self._joints),
                tuple(self._vels),
                tuple(self._tcp),
            )

    def move_joints(self, joints, move_time_s: float):
        with self._lock:
            self._target_joints = list(joints)
            self._motion_deadline = time.monotonic() + max(0.1, move_time_s)
        return True

    def move_tcp(self, tcp, move_time_s: float):
        with self._lock:
            self._target_tcp = list(tcp)
            self._motion_deadline = time.monotonic() + max(0.1, move_time_s)
        return True

    def move_tcp_cartesian(self, tcp, move_time_s: float):
        return self.move_tcp(tcp, move_time_s)

    def halt(self):
        with self._lock:
            self._target_joints = copy.copy(self._joints)
            self._target_tcp = copy.copy(self._tcp)
            self._motion_deadline = time.monotonic()
        return True
