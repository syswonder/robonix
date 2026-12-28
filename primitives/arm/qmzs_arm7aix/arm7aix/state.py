# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Tuple


class TaskState(str, Enum):
    """Unified task lifecycle states."""

    IDLE = "IDLE"
    PLANNING = "PLANNING"
    READY = "READY"
    EXECUTING = "EXECUTING"
    SETTLING = "SETTLING"
    PAUSED = "PAUSED"
    CANCELLING = "CANCELLING"
    MODE_TRANSITION = "MODE_TRANSITION"
    FAULT = "FAULT"


@dataclass(frozen=True)
class JointState:
    names: Tuple[str, ...]
    positions: Tuple[float, ...]
    velocities: Tuple[float, ...]
    torques: Tuple[float, ...]
    motor_errors: Tuple[int, ...]
    feedback_age_s: Tuple[float, ...]
    stamp_monotonic: float
    # None means no motor status packet has been received in this session.
    motor_enabled: Tuple[Optional[bool], ...] = ()
    motor_status: Tuple[Optional[int], ...] = ()
    mos_temperature_c: Tuple[Optional[float], ...] = ()
    coil_temperature_c: Tuple[Optional[float], ...] = ()


@dataclass(frozen=True)
class RuntimeDiagnostics:
    feedback_ticks: int = 0
    feedback_errors: int = 0
    feedback_overruns: int = 0
    feedback_max_jitter_s: float = 0.0
    feedback_recent_max_jitter_s: float = 0.0
    feedback_recent_max_interval_s: float = 0.0
    mit_tx_ticks: int = 0
    mit_tx_frames: int = 0
    mit_tx_failures: int = 0
    mit_tx_worker_errors: int = 0
    mit_tx_overruns: int = 0
    mit_tx_max_jitter_s: float = 0.0
    mit_tx_recent_max_jitter_s: float = 0.0
    mit_tx_recent_max_interval_s: float = 0.0
    mit_tx_last_interval_s: Optional[float] = None
    mit_tx_age_s: Optional[float] = None
    pos_vel_tx_frames: int = 0
    pos_vel_tx_failures: int = 0
    pos_vel_tx_age_s: Optional[float] = None
    feedforward_ticks: int = 0
    feedforward_errors: int = 0
    feedforward_overruns: int = 0
    feedforward_max_jitter_s: float = 0.0
    feedforward_recent_max_jitter_s: float = 0.0
    feedforward_recent_max_interval_s: float = 0.0
    feedforward_age_s: Optional[float] = None
    watchdog_trips: int = 0
    temperature_warning_joints: Tuple[str, ...] = ()
    max_feedback_velocity_rad_s: float = 0.0
    max_following_error_rad: float = 0.0
    max_torque_nm: float = 0.0
    max_motor_temperature_c: Optional[float] = None
    feedback_timeout_streak: int = 0
    feedback_timeout_streaks: Tuple[Tuple[str, int], ...] = ()
    active_task_id: Optional[int] = None
    task_state: str = TaskState.IDLE.value


@dataclass(frozen=True)
class ArmState:
    connected: bool
    enabled: bool
    enabled_joints: Tuple[str, ...]
    motor_enabled_joints: Tuple[str, ...]
    motor_state_unknown_joints: Tuple[str, ...]
    mode: str
    phase: str
    joints: Optional[JointState]
    fault: Optional[str]
    last_command_monotonic: Optional[float]
    diagnostics: RuntimeDiagnostics = field(default_factory=RuntimeDiagnostics)
    task_state: str = TaskState.IDLE.value
    active_task_id: Optional[int] = None
