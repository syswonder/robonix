# SPDX-License-Identifier: MulanPSL-2.0
"""Shared fixtures: a manual clock and simulator configurations for C3, i5H, i10H, and iS7."""

from __future__ import annotations

from aubo_arm.settings import Settings

# Table-facing ready joints on an aubo_C3 with zero TCP offset.
C3_JOINTS = [-1.5108235, 0.1564878, 1.9066051, 0.1793210, 1.5707963, -1.2100272]
C3_TCP = [-0.1000000, -0.3200000, 0.2800000, -3.1415926, 0.0, 1.2700000]

# Joints measured on an i5H_B0 with tool offset 0.16 m.
I5H_JOINTS = [-3.4002364055434917, -0.3420394917580794, 1.7277259340962225,
              0.516106216993623, 1.5716363052154927, 0.04948903428245083]
I5H_TCP = [-0.5241, 0.2641, 0.0522, 3.1245, -0.0017, -1.8789]

# Joints measured on an aubo_i10H (subtype B0) with zero TCP offset.
I10H_JOINTS = [-1.5100662, 0.2243520, 2.3012281, 0.5044755, 1.5703981, -1.2273453]
I10H_TCP = [-0.1705413, -0.4942979, 0.4075662, -3.1412470, -0.0004589, 1.2895294]

# Joints measured on an aubo_iS7 (subtype B1) with zero TCP offset.
IS7_JOINTS = [-0.0763, 0.4084, 1.2494, 0.1294, 1.5077, 1.5848]
IS7_TCP = [0.2622, -0.1493, 0.7491, 3.0946, -0.8599, -0.0977]

# Default fixture matches the i5H_B0 cell (exercises both arm and DO gripper).
CELL_JOINTS = I5H_JOINTS
CELL_TCP = I5H_TCP

JOINT_NAMES = [
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
]


class Clock:
    """Monotonic clock that only moves when a test advances it."""

    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def config(**overrides):
    """A valid i5H_B0 simulator configuration with motion and DO gripper enabled."""
    cfg = {
        "transport": "sim",
        "expected_model": "aubo_i5H_B0",
        "joint_names": list(JOINT_NAMES),
        "workspace": {"min": [-0.9, -0.2, 0.0], "max": [-0.2, 0.6, 0.5]},
        "motion_enabled": True,
        "linear_speed_m_s": 0.05,
        "gripper": {"joint_name": "gripper", "do_index": 5, "open_value": True},
        "sim": {"initial_joints": I5H_JOINTS},
        "max_sample_age_s": 5.0,
    }
    cfg.update(overrides)
    return cfg


def settings(**overrides):
    return Settings.parse(config(**overrides))


def c3_settings(**overrides):
    cfg = {
        "transport": "sim",
        "expected_model": "aubo_C3",
        "joint_names": list(JOINT_NAMES),
        "workspace": {"min": [-0.45, -0.55, 0.05], "max": [0.20, 0.0, 0.50]},
        "motion_enabled": True,
        "linear_speed_m_s": 0.05,
        "sim": {"initial_joints": C3_JOINTS},
        "max_sample_age_s": 5.0,
    }
    cfg.update(overrides)
    return Settings.parse(cfg)


def i10h_settings(**overrides):
    cfg = {
        "transport": "sim",
        "expected_model": "aubo_i10H",
        "joint_names": list(JOINT_NAMES),
        "workspace": {"min": [-0.7, -0.8, 0.05], "max": [0.2, 0.0, 0.7]},
        "motion_enabled": True,
        "linear_speed_m_s": 0.05,
        "sim": {"initial_joints": I10H_JOINTS},
        "max_sample_age_s": 5.0,
    }
    cfg.update(overrides)
    return Settings.parse(cfg)


def is7_settings(**overrides):
    cfg = {
        "transport": "sim",
        "expected_model": "aubo_iS7",
        "joint_names": list(JOINT_NAMES),
        "workspace": {"min": [0.0, -0.5, 0.3], "max": [0.6, 0.2, 0.9]},
        "motion_enabled": True,
        "linear_speed_m_s": 0.05,
        "sim": {"initial_joints": IS7_JOINTS},
        "max_sample_age_s": 5.0,
    }
    cfg.update(overrides)
    return Settings.parse(cfg)
