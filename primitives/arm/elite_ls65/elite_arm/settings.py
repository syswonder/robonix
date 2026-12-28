# SPDX-License-Identifier: Apache-2.0
"""Deployment settings for elite_ls65_arm (see config.spec)."""

from __future__ import annotations

from dataclasses import dataclass, fields
import math

from .kinematics import vector


@dataclass(frozen=True)
class SimConfig:
    initial_joints: tuple
    tcp_pose: tuple

    @classmethod
    def parse(cls, cfg):
        cfg = dict(cfg or {})
        unknown = set(cfg) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f"unknown sim keys: {sorted(unknown)}")
        return cls(
            vector(cfg.get("initial_joints", [0.0] * 6), 6, "sim.initial_joints"),
            vector(cfg.get("tcp_pose", [0.4, 0, 0.5, 0, 0, 0]), 6, "sim.tcp_pose"),
        )


@dataclass(frozen=True)
class Settings:
    transport: str
    host: str
    joint_names: tuple
    workspace_min: tuple
    workspace_max: tuple
    rtsi_port: int = 30004
    primary_port: int = 30001
    dashboard_port: int = 29999
    motion_backend: str = "elite_driver"
    local_ip: str = ""
    headless_mode: bool = True
    motion_enabled: bool = False
    base_frame: str = "base_link"
    tool_frame: str = "tool0"
    topic_prefix: str = "/elite_arm"
    poll_hz: float = 25.0
    rtsi_hz: float = 125.0
    cartesian_motion: str = "linear"
    move_time_s: float = 3.0
    joint_speed_rad_s: float = 0.5
    joint_accel_rad_s2: float = 1.0
    linear_speed_m_s: float = 0.1
    linear_accel_m_s2: float = 0.3
    max_joint_step_rad: float = 0.6
    max_tcp_step_m: float = 0.4
    joint_tolerance_rad: float = 0.01
    tcp_tolerance_m: float = 0.005
    auto_power_on: bool = False
    connect_retries: int = 10
    connect_retry_interval_s: float = 1.5
    motion_connect_timeout_s: float = 30.0
    pick_trial: bool = False
    sim: SimConfig | None = None

    @classmethod
    def parse(cls, cfg):
        cfg = dict(cfg or {})
        workspace = cfg.pop("workspace", None)
        if not isinstance(workspace, dict) or set(workspace) != {"min", "max"}:
            raise ValueError("workspace must have min and max")
        cfg["workspace_min"] = vector(workspace["min"], 3, "workspace.min")
        cfg["workspace_max"] = vector(workspace["max"], 3, "workspace.max")
        if cfg.get("sim") is not None:
            cfg["sim"] = SimConfig.parse(cfg["sim"])
        if not isinstance(cfg.get("joint_names"), (list, tuple)):
            raise ValueError("joint_names required")
        cfg["joint_names"] = tuple(cfg["joint_names"])
        unknown = set(cfg) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f"unknown config keys: {sorted(unknown)}")
        s = cls(**cfg)
        s._validate()
        return s

    def _validate(self):
        if len(self.joint_names) != 6 or len(set(self.joint_names)) != 6:
            raise ValueError("six unique joint_names required")
        if self.transport not in {"sdk", "sim"}:
            raise ValueError("transport must be sdk or sim")
        if self.transport == "sdk" and not self.host:
            raise ValueError("host required for sdk transport")
        if self.motion_backend not in {"elite_driver", "primary"}:
            raise ValueError("motion_backend must be elite_driver or primary")
        if self.transport == "sim" and self.sim is None:
            raise ValueError("sim mapping required for sim transport")
        if not self.topic_prefix.startswith("/") or self.topic_prefix.endswith("/"):
            raise ValueError("topic_prefix must be absolute without trailing slash")
        if self.cartesian_motion not in {"linear", "joint"}:
            raise ValueError("cartesian_motion must be linear or joint")
        if not 1.0 <= self.poll_hz <= self.rtsi_hz:
            raise ValueError("poll_hz must be within [1, rtsi_hz]")
        if any(lo >= hi for lo, hi in zip(self.workspace_min, self.workspace_max)):
            raise ValueError("workspace min must be below max on each axis")

    def topic(self, leaf: str) -> str:
        return f"{self.topic_prefix}/{leaf}"
