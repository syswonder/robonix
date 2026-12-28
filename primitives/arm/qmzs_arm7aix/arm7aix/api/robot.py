# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import copy
import logging
import math
import os
import pickle
import struct
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from functools import wraps
from pathlib import Path
from typing import Callable, Mapping, Optional

import numpy as np

from ..config import ConfigStore
from ..errors import (
    CommunicationError,
    ConfigurationError,
    MotionError,
    MotorFaultError,
    PathPlanningError,
    StateError,
)
from ..hardware.controller import (
    MITControlLoop,
    MITFeedforwardLoop,
    MITTransmitLoop,
    MITWatchdogLoop,
    acquire_windows_timer_resolution,
    release_windows_timer_resolution,
)
from ..kinematics.dynamics import URDFDynamics
from ..kinematics.ik import DampedLeastSquaresIK
from ..kinematics.pose import Pose, matrix_to_quaternion, pose_to_matrix
from ..kinematics.urdf_model import URDFKinematics
from ..motion.planner import MotionPlanner
from ..motion.program import (
    MotionProgram,
    PreparedMotionProgram,
    _CompositeJointTrajectory,
    _ConstantJointTrajectory,
    _RepeatingJointTrajectory,
)
from ..motion.trajectory import make_serializable_joint_sampler
from ..motor.damiao import MotorJointMap, motor_status_name
from ..state import ArmState, JointState, RuntimeDiagnostics, TaskState
from ..transport.u2can import (
    U2CanTransport,
    available_serial_ports,
    is_reported_unknown_motor_mode,
)

# Preserve the old internal symbol for applications that previously replaced the transport constructor;
# the current implementation uses U2CAN serial communication.
U2CanFdTransport = U2CanTransport


def _serialize_task_transition(method):
    """Serialize API operations that change motor modes or release communication resources."""
    @wraps(method)
    def wrapped(self, *args, **kwargs):
        with self._task_transition_lock:
            return method(self, *args, **kwargs)

    return wrapped


def _format_joint_limit_violations(config, names, positions):
    """List joints outside configured joint-angle limits, with measured values and allowed ranges."""
    details = []
    for name, value in zip(names, positions):
        limits = config["motors"][name]["limits"]
        lower = float(limits["q_min"])
        upper = float(limits["q_max"])
        measured = float(value)
        if measured < lower:
            boundary = f"< q_min={lower:+.6f} rad"
            exceeded_by = lower - measured
        elif measured > upper:
            boundary = f"> q_max={upper:+.6f} rad"
            exceeded_by = measured - upper
        else:
            continue
        details.append(
            f"{name}={measured:+.6f} rad {boundary} "
            f"(allowed [{lower:+.6f}, {upper:+.6f}] rad; "
            f"exceeded by {exceeded_by:.6f} rad)"
        )
    return "; ".join(details)


def _format_motor_status_faults(names, errors, statuses=(), mos_temperatures=(), coil_temperatures=()):
    """Describe per-joint Damiao fault status, including available temperatures."""
    details = []
    for index, name in enumerate(names):
        error = int(errors[index]) if index < len(errors) else 0
        status = (
            int(statuses[index])
            if index < len(statuses) and statuses[index] is not None
            else error
        )
        if error == 0 and status in (0x0, 0x1):
            continue

        parts = [f"{name}: status=0x{status:X} ({motor_status_name(status)})"]
        if status in (0x8, 0x9):
            parts.append("bus-voltage value is not present in the motor feedback frame")
        temperatures = []
        if index < len(mos_temperatures) and mos_temperatures[index] is not None:
            temperatures.append(f"MOS={float(mos_temperatures[index]):.1f}°C")
        if index < len(coil_temperatures) and coil_temperatures[index] is not None:
            temperatures.append(f"coil={float(coil_temperatures[index]):.1f}°C")
        if temperatures:
            parts.append("temperature " + ", ".join(temperatures))
        details.append("; ".join(parts))
    return "; ".join(details)


class MotionHandle:
    def __init__(self, robot: "Arm7Aix"):
        self._robot = robot
        self.motion_id: Optional[int] = None
        self.task_version: Optional[int] = None
        self._done = threading.Event()
        self._cycle_condition = threading.Condition()
        self._completed_cycles = 0
        self._stop_after_cycle_target: Optional[int] = None
        self._stop_after_cycle_scheduled = False
        self._paused = threading.Event()
        self._resume = threading.Event()
        self._pause_requested = threading.Event()
        self._cancel_requested = threading.Event()
        self._cancel_hold_sent = False
        self.cancelled = False
        self._paused_elapsed_s: Optional[float] = None
        self._thread: Optional[threading.Thread] = None
        self._error: Optional[BaseException] = None
        self.duration_s: Optional[float] = None
        self.source_duration_s: Optional[float] = None
        self.playback_time_scale: Optional[float] = None
        self.playback_limit_diagnostics = None
        self.local_speed_scale_min: Optional[float] = None
        self.global_fallback_ratio: Optional[float] = None
        self.repeat_period_s: Optional[float] = None
        self.repeats_forever = False
        self.endpoint_ramp_s: Optional[float] = None
        self.raw_sample_count: Optional[int] = None
        self.hermite_knot_count: Optional[int] = None
        self.recording_quality = None
        self._trajectory_samples = None
        self._trajectory_clock = None
        self._start_monotonic: Optional[float] = None
        self._pause_transition_duration_s = 1.0
        self.target_pose_reached: Optional[bool] = None
        self.target_pose_error: Optional[str] = None
        self._completion_check = None

    @property
    def done(self) -> bool:
        return self._done.is_set()

    def wait(self, timeout: Optional[float] = None):
        if timeout is None:
            while not self._done.wait(0.05):
                pass
        else:
            deadline = time.monotonic() + float(timeout)
            while not self._done.is_set():
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    break
                self._done.wait(min(0.05, remaining))
            if not self._done.is_set():
                raise TimeoutError("motion has not completed")
        if self._error is not None:
            raise self._error
        if self.target_pose_reached is False:
            raise MotionError(
                self.target_pose_error or "motion ended, but TCP did not reach the target-pose tolerance"
            )
        return self

    @property
    def completed_cycles(self) -> int:
        """Return the number of cycles a periodic motion has fully completed."""
        with self._cycle_condition:
            return self._completed_cycles

    def wait_cycle(self, timeout: Optional[float] = None) -> bool:
        """Wait for the next completed cycle; return True before motion ends, otherwise False."""
        if not self.repeats_forever:
            raise StateError("current motion is not a periodic repeating motion")
        deadline = None if timeout is None else time.monotonic() + float(timeout)
        with self._cycle_condition:
            target = self._completed_cycles + 1
            while self._completed_cycles < target:
                if self._done.is_set():
                    if self._error is not None:
                        raise self._error
                    return False
                remaining = None if deadline is None else deadline - time.monotonic()
                if remaining is not None and remaining <= 0.0:
                    raise TimeoutError("periodic motion has not completed the next cycle")
                self._cycle_condition.wait(
                    0.05 if remaining is None else min(0.05, remaining),
                )
            return True

    def stop_after_cycle(self):
        """Complete a stop ramp at a full-cycle boundary while keeping motors enabled."""
        return self._robot.stop_motion_after_cycle(self)

    def cancel(self):
        return self._robot.cancel_motion(self)

    def resume(self):
        """Resume this handle's motion after stop() paused it."""
        return self._robot.resume(self)

    def _finish(self, error: Optional[BaseException] = None):
        self._error = error
        self._done.set()
        self._paused.clear()
        with self._cycle_condition:
            self._cycle_condition.notify_all()

    def _update_completed_cycles(self, completed_cycles: int):
        with self._cycle_condition:
            if completed_cycles > self._completed_cycles:
                self._completed_cycles = completed_cycles
                self._cycle_condition.notify_all()


class _ScaledMotionSamples:
    """Apply POS_VEL time scaling without materializing a trajectory copy."""

    def __init__(self, samples, speed_scale):
        self._samples = samples
        self._speed_scale = float(speed_scale)
        self.source_duration_s = getattr(samples, "source_duration_s", None)
        source_scale = getattr(samples, "time_scale", None)
        self.time_scale = None if source_scale is None else float(source_scale) * self._speed_scale
        source_repeat_period = getattr(samples, "repeat_period_s", None)
        self.repeat_period_s = (
            None if source_repeat_period is None else float(source_repeat_period) / self._speed_scale
        )
        source_ramp = getattr(
            samples, "actual_endpoint_ramp_s", getattr(samples, "endpoint_ramp_s", None),
        )
        self.endpoint_ramp_s = (
            None if source_ramp is None else float(source_ramp) / self._speed_scale
        )
        source_diagnostics = getattr(samples, "limit_diagnostics", None)
        self.limit_diagnostics = None
        if source_diagnostics is not None:
            powers = {"velocity": 1, "acceleration": 2, "jerk": 3}
            self.limit_diagnostics = {}
            for name, details in source_diagnostics.items():
                scaled_details = dict(details)
                if name in powers and "actual_peak" in scaled_details:
                    scaled_details["actual_peak"] = (
                        float(scaled_details["actual_peak"])
                        * self._speed_scale**powers[name]
                    )
                self.limit_diagnostics[name] = scaled_details
        self.raw_sample_count = getattr(samples, "raw_sample_count", None)
        self.knot_count = getattr(samples, "knot_count", None)
        self.recording_quality = getattr(samples, "recording_quality", None)
        self.local_speed_scale_min = getattr(samples, "local_speed_scale_min", None)
        self.global_fallback_ratio = getattr(samples, "global_fallback_ratio", None)
        self.repeats_forever = bool(getattr(samples, "repeats_forever", False))
        self.duration_s = float(getattr(samples, "duration_s", math.inf)) / self._speed_scale

    def completed_cycles_at(self, elapsed_s):
        """Query the cycle count using execution time scaled for POS_VEL."""
        counter = getattr(self._samples, "completed_cycles_at", None)
        if not callable(counter):
            return int(max(0.0, float(elapsed_s)) / self.repeat_period_s)
        return int(counter(float(elapsed_s) * self._speed_scale))

    @property
    def supports_stop_after_cycle(self):
        """Report whether the underlying sampler can generate a smooth stop segment at cycle end."""
        return callable(getattr(self._samples, "request_stop_after_cycle", None))

    def request_stop_after_cycle(self, cycle_count):
        """Forward the cycle-stop request to the underlying sampler and synchronize the stop time."""
        request = getattr(self._samples, "request_stop_after_cycle", None)
        if not callable(request):
            raise StateError("current periodic trajectory does not support smooth stop at cycle end")
        duration = float(request(cycle_count)) / self._speed_scale
        self.duration_s = duration
        return duration

    def __len__(self):
        return len(self._samples)

    def __getitem__(self, index):
        q, dq, ddq = self._samples[index]
        return (
            q,
            np.asarray(dq, dtype=float) * self._speed_scale,
            np.asarray(ddq, dtype=float) * self._speed_scale * self._speed_scale,
        )

    def sample_at(self, execution_time_s):
        """Sample the trajectory after scaling its execution time."""
        sampler = getattr(self._samples, "sample_at", None)
        if sampler is None:
            raise TypeError("motion trajectory does not support time-based sampling")
        q, dq, ddq = sampler(float(execution_time_s) * self._speed_scale)
        return (
            q,
            np.asarray(dq, dtype=float) * self._speed_scale,
            np.asarray(ddq, dtype=float) * self._speed_scale * self._speed_scale,
        )

    def __iter__(self):
        for index in range(len(self)):
            yield self[index]


class _TrajectoryClock:
    """Provide a continuous pause-and-resume time mapping for a trajectory."""

    def __init__(self, started_at):
        self._lock = threading.Lock()
        self._state = "running"
        self._anchor_source = 0.0
        self._anchor_wall = float(started_at)
        self._transition_start = 0.0
        self._transition_source = 0.0
        self._transition_duration = 0.0
        self._transition_from = 0.0
        self._transition_to = 0.0

    @staticmethod
    def _shape(value):
        value = min(1.0, max(0.0, float(value)))
        return 35.0 * value**4 - 84.0 * value**5 + 70.0 * value**6 - 20.0 * value**7

    @staticmethod
    def _shape_integral(value):
        value = min(1.0, max(0.0, float(value)))
        return (
            7.0 * value**5 - 14.0 * value**6 + 10.0 * value**7
            - 2.5 * value**8
        )

    @staticmethod
    def _shape_derivative(value):
        value = min(1.0, max(0.0, float(value)))
        return 140.0 * value**3 * (1.0 - value) ** 3

    def _evaluate_locked(self, now):
        now = float(now)
        if self._state == "running":
            return self._anchor_source + max(0.0, now - self._anchor_wall), 1.0, 0.0
        if self._state == "paused":
            return self._anchor_source, 0.0, 0.0

        duration = self._transition_duration
        u = min(1.0, max(0.0, (now - self._transition_start) / duration))
        shape = self._shape(u)
        shape_integral = self._shape_integral(u)
        rate_delta = self._transition_to - self._transition_from
        source_time = self._transition_source + duration * (
            self._transition_from * u + rate_delta * shape_integral
        )
        rate = self._transition_from + rate_delta * shape
        rate_derivative = rate_delta * self._shape_derivative(u) / duration

        if u >= 1.0:
            self._anchor_source = self._transition_source + duration * (
                self._transition_from + 0.5 * rate_delta
            )
            self._anchor_wall = self._transition_start + duration
            self._state = "paused" if self._transition_to == 0.0 else "running"
            return self._evaluate_locked(now)
        return source_time, rate, rate_derivative

    def sample(self, now):
        with self._lock:
            source_time, rate, rate_derivative = self._evaluate_locked(now)
            return source_time, rate, rate_derivative, self._state == "paused"

    def elapsed(self, now):
        return self.sample(now)[0]

    def state(self, now):
        self.sample(now)
        with self._lock:
            return self._state

    def request_pause(self, duration, now):
        with self._lock:
            source_time, rate, _ = self._evaluate_locked(now)
            if self._state in {"paused", "stopping"}:
                return False
            self._transition_start = float(now)
            self._transition_source = source_time
            self._transition_duration = max(0.05, float(duration))
            self._transition_from = rate
            self._transition_to = 0.0
            self._state = "stopping"
            return True

    def request_resume(self, duration, now):
        with self._lock:
            self._evaluate_locked(now)
            if self._state != "paused":
                return False
            self._transition_start = float(now)
            self._transition_source = self._anchor_source
            self._transition_duration = max(0.05, float(duration))
            self._transition_from = 0.0
            self._transition_to = 1.0
            self._state = "resuming"
            return True


class Arm7Aix:
    """Seven-axis Damiao arm SDK. All motion tuning is read from one YAML file."""

    def __init__(self, config_path=None):
        self._store = ConfigStore() if config_path is None else ConfigStore(Path(config_path))
        self._config = self._store.get()
        self._logger = logging.getLogger("arm7aix")
        self._logger.setLevel(getattr(logging, self._config["safety"]["log_level"]))
        self._root = self._store.path.parent.parent
        self._lock = threading.RLock()
        self._command_send_lock = threading.Lock()
        self._tx_tick_lock = threading.Lock()
        self._mit_tx_trace_condition = threading.Condition(self._lock)
        self._feedback_event = threading.Event()
        self._transport: Optional[U2CanTransport] = None
        self._loop: Optional[MITControlLoop] = None
        self._feedforward_loop: Optional[MITFeedforwardLoop] = None
        self._tx_loop: Optional[MITTransmitLoop] = None
        self._watchdog_loop: Optional[MITWatchdogLoop] = None
        self._windows_timer_resolution_acquired = False
        self._mit_tx_frames = 0
        self._mit_tx_failures = 0
        # Optional MIT TX trace; disabled by default, with a bounded queue limiting memory use.
        self._mit_tx_trace_active = False
        self._mit_tx_trace_frames = deque()
        self._mit_tx_trace_capacity = 0
        self._mit_tx_trace_dropped = 0
        self._mit_tx_trace_cycle = 0
        self._mit_tx_trace_inflight = 0
        self._mit_tx_trace_generation = 0
        self._pos_vel_tx_frames = 0
        self._pos_vel_tx_failures = 0
        self._feedback_failures = 0
        self._mit_tx_last_success: Optional[float] = None
        self._pos_vel_tx_last_success: Optional[float] = None
        self._watchdog_trips = 0
        self._watchdog_latched = False
        self._feedforward_watchdog_latched = False
        self._temperature_warning_joints = ()
        self._torque_warning_joints = ()
        self._max_feedback_velocity = 0.0
        self._max_following_error = 0.0
        self._max_measured_torque = 0.0
        self._max_motor_temperature: Optional[float] = None
        self._connected = False
        self._enabled = False
        self._enabled_since: Optional[float] = None
        self._enabled_joints = set()
        self._disabling_joints = set()
        self._mode_transitioning_joints = set()
        self._tx_suppressed_joints = set()
        self._pos_vel_parking = False
        self._mode = "UNKNOWN"
        self._disable_confirmed = False
        self._send_paused = False
        self._phase = "DISCONNECTED"
        self._fault: Optional[str] = None
        self._last_joints: Optional[JointState] = None
        self._last_ik_joint_angles: Optional[tuple[float, ...]] = None
        self._reference_q = np.zeros(7, dtype=float)
        self._reference_dq = np.zeros(7, dtype=float)
        self._reference_ddq = np.zeros(7, dtype=float)
        self._motion_joint_speed_limits = np.full(7, np.inf, dtype=float)
        self._zero_gravity_active = False
        self._feedforward_last_tau = np.zeros(7, dtype=float)
        self._feedforward_last_tick: Optional[float] = None
        self._feedforward_failed = False
        self._last_feedforward_terms = {
            name: tuple(0.0 for _ in range(7))
            for name in (
                "gravity", "inertia", "coriolis", "friction", "configured",
                "zero_gravity_damping", "zero_gravity_spring", "unsaturated", "sent",
            )
        }
        self._last_command_monotonic: Optional[float] = None
        self._active_motion: Optional[MotionHandle] = None
        self._motion_abort = threading.Event()
        self._stop_kind: Optional[str] = None
        self._task_state = TaskState.IDLE
        self._task_version = 0
        self._next_task_id = 1
        self._config_generation = 0
        self._planning_task = None
        self._planning_worker_process = None
        self._planning_worker_log = None
        self._planning_worker_config_version = None
        self._planning_worker_lock = threading.RLock()
        self._pos_vel_program_repeat_precheck = False
        self._pos_vel_keepalive_next = 0.0
        self._pending_plan = None
        self._feedback_timeout_streak = 0
        self._feedback_timeout_streaks = {
            name: 0 for name in self._config["motors"]
        }
        self._task_transition_lock = threading.RLock()
        self._configure_model(self._config)
        self._ensure_planning_worker(
            copy.deepcopy(self._config),
            self._config_generation,
        )

    def _configure_model(self, config):
        self._kinematics, self._ik, self._planner, self._motor_maps, self._dynamics = self._build_model(config)

    def _build_model(self, config):
        kcfg = config["kinematics"]
        urdf_path = Path(kcfg["urdf"])
        if not urdf_path.is_absolute():
            urdf_path = self._root / urdf_path
        kinematics = URDFKinematics(
            urdf_path, kcfg["base_link"], kcfg["tool_link"], kcfg["joint_names"], kcfg["tool_offset"],
        )
        joint_limits = [(m["limits"]["q_min"], m["limits"]["q_max"]) for m in config["motors"].values()]
        ik = DampedLeastSquaresIK(kinematics, joint_limits, kcfg["ik"])
        planner = MotionPlanner(kinematics, ik, config)
        motor_maps = tuple(MotorJointMap.from_config(name, item) for name, item in config["motors"].items())
        dynamics = URDFDynamics(kinematics, config["dynamics"], config["installation"]["base_rpy"])
        return kinematics, ik, planner, motor_maps, dynamics

    @staticmethod
    def _topology_signature(config):
        transport = config["transport"]
        hardware = tuple(transport[k] for k in (
            "port", "serial_baudrate", "serial_data_bits", "serial_parity", "serial_stop_bits",
            "can_bitrate", "read_timeout_s", "command_repeat_count", "command_interval_s", "mode_settle_s",
        ))
        motors = tuple(tuple(config["motors"][k][field] for field in (
            "can_id", "master_id", "channel", "model", "sdk_motor_type", "direction", "zero_offset_rad", "gear_ratio",
        )) for k in config["motors"])
        kinematics = tuple(config["kinematics"][k] for k in (
            "urdf", "base_link", "tool_link", "tool_offset", "joint_names", "self_collision",
        ))
        return hardware, motors, kinematics

    def connect(self):
        with self._lock:
            if self._connected:
                return self
            if self._enabled:
                raise StateError("internal state error: cannot connect while enabled")
            self._transport = U2CanFdTransport(self._root, self._config["transport"], self._motor_maps)
            self._transport.set_tx_callbacks(
                self._transport_tx_result,
                self._transport_tx_task_is_current,
            )
            self._windows_timer_resolution_acquired = acquire_windows_timer_resolution()
            self._connected = True
            self._disable_confirmed = False
            self._enabled = False
            self._enabled_since = None
            self._enabled_joints.clear()
            self._mode_transitioning_joints.clear()
            self._tx_suppressed_joints.clear()
            self._pos_vel_parking = False
            self._mode = "UNKNOWN"
            self._last_joints = None
            self._last_ik_joint_angles = None
            self._feedback_event.clear()
            self._last_command_monotonic = None
            self._stop_kind = None
            self._motion_abort.clear()
            self._phase = "CONNECTED_DISABLED"
            self._task_state = TaskState.IDLE
            self._task_version += 1
            self._planning_task = None
            self._pending_plan = None
            self._feedback_timeout_streak = 0
            self._feedback_timeout_streaks = {
                name: 0 for name in self._config["motors"]
            }
            self._task_state = TaskState.IDLE
            self._task_version += 1
            self._planning_task = None
            self._pending_plan = None
            self._fault = None
            self._send_paused = False
            self._watchdog_latched = False
            self._mit_tx_last_success = None
            self._mit_tx_frames = 0
            self._mit_tx_failures = 0
            self._pos_vel_tx_last_success = None
            self._pos_vel_tx_frames = 0
            self._pos_vel_tx_failures = 0
            self._feedback_failures = 0
            self._watchdog_trips = 0
            self._feedforward_watchdog_latched = False
            self._temperature_warning_joints = ()
            self._torque_warning_joints = ()
            self._max_feedback_velocity = 0.0
            self._max_following_error = 0.0
            self._max_measured_torque = 0.0
            self._max_motor_temperature = None
            self._feedforward_last_tau[:] = 0.0
            self._feedforward_last_tick = None
            self._feedforward_failed = False
            self._zero_gravity_active = False
            self._last_feedforward_terms = {
                name: tuple(0.0 for _ in range(7))
                for name in (
                    "gravity", "inertia", "coriolis", "friction", "configured",
                    "zero_gravity_damping", "zero_gravity_spring", "unsaturated", "sent",
                )
            }
            self._loop = MITControlLoop(self._control_period, self._control_tick, self._control_loop_failure)
            self._feedforward_loop = MITFeedforwardLoop(
                self._feedforward_period, self._feedforward_tick, self._feedforward_loop_failure,
            )
            self._tx_loop = MITTransmitLoop(self._control_period, self._mit_transmit_tick, self._tx_loop_failure)
            self._watchdog_loop = MITWatchdogLoop(self._watchdog_period, self._watchdog_tick, self._watchdog_failure)
            self._loop.start()
            self._feedforward_loop.start()
            self._tx_loop.start()
            self._watchdog_loop.start()
        try:
            modes = self.read_motor_modes()
        except (CommunicationError, StateError) as exc:
            self._logger.warning("[Motor mode] Read after connection failed; mode remains UNKNOWN: %s", exc)
        else:
            self._logger.info("[Motor mode] Confirmed online: %s", modes)
        return self

    def _control_period(self):
        with self._lock:
            return 1.0 / float(self._config["transport"]["loop_hz"])

    @staticmethod
    def list_serial_ports():
        """List detected serial ports for selecting the U2CAN COM/TTY device."""
        return available_serial_ports()

    def _feedforward_period(self):
        with self._lock:
            return 1.0 / float(self._config["dynamics"]["update_hz"])

    def _watchdog_period(self):
        with self._lock:
            return min(self._control_period(), float(self._config["transport"]["tx_watchdog_timeout_s"]) / 4.0)

    def _freshness_limit(self, mode=None):
        transport = self._config["transport"]
        active_mode = self._mode if mode is None else mode
        key = "pos_vel_feedback_timeout_s" if active_mode == "POS_VEL" else "feedback_timeout_s"
        return float(transport[key])

    def _feedback_timeout_diagnostics(self, ages=None, detail=None):
        """Summarize key diagnostics only on feedback faults to identify disconnected axes and communication latency quickly."""
        now = time.monotonic()
        with self._lock:
            mode = self._mode
            phase = self._phase
            joint_names = tuple(mapping.name for mapping in self._motor_maps)
            freshness_key = (
                "pos_vel_feedback_timeout_s"
                if mode == "POS_VEL"
                else "feedback_timeout_s"
            )
            freshness_limit = float(self._config["transport"][freshness_key])
            task = self._planning_task
            task_id = task["task_id"] if task is not None else None
            task_name = task["motion_name"] if task is not None else None
            task_started = (
                task.get("started_monotonic") if task is not None else None
            )
            planning_process = (
                task.get("planning_process") if task is not None else None
            )
            planning_age = (
                None if task_started is None
                else max(0.0, now - task_started)
            )
            planning_pid = (
                None if planning_process is None else planning_process.pid
            )
            transport = self._transport
            feedback_loop = self._loop
            transmit_loop = self._tx_loop
            tx_age = self._pos_vel_tx_last_success
            if mode == "MIT":
                tx_age = self._mit_tx_last_success
            tx_age = (
                None if tx_age is None
                else max(0.0, now - tx_age)
            )
        feedback_stats = feedback_loop.stats() if feedback_loop is not None else {}
        transmit_stats = transmit_loop.stats() if transmit_loop is not None else {}
        try:
            transport_stats = transport.diagnostics() if transport is not None else {}
        except Exception as exc:
            transport_stats = {"diagnostic_error": str(exc)}

        details = []
        if ages is not None:
            stale_axes = tuple(
                (name, float(age))
                for name, age in zip(joint_names, ages)
                if float(age) > freshness_limit
            )
            if stale_axes:
                axes = ", ".join(
                    f"{name}={age:.3f}s" for name, age in stale_axes
                )
                details.append(
                    f"feedback stale for {axes} (threshold {freshness_limit:.3f}s)"
                )
            elif ages:
                details.append(f"max feedback age {max(float(age) for age in ages):.3f}s")
        if detail:
            if detail.startswith("absolute per-joint feedback age exceeded"):
                pass
            elif detail.startswith("expected states"):
                details.append("seven-axis feedback data is incomplete")
            elif detail.startswith("per-joint status query timed out"):
                joints = detail.rsplit(": ", 1)[-1][:80]
                details.append(f"motor status query received no timely reply: {joints}")
            elif detail.startswith("feedback snapshot failed:"):
                details.append(f"feedback read error: {detail.split(': ', 1)[-1][:100]}")
            else:
                details.append(detail[:120])

        details.append(f"mode={mode}, phase={phase}")
        if task_name:
            task_summary = f"task={task_name}#{task_id}"
            if planning_age is not None:
                task_summary += f", elapsed={planning_age:.1f}s"
            task_summary += (
                f", planning PID={planning_pid}"
                if planning_pid is not None
                else ", planning in main process"
            )
            details.append(task_summary)

        feedback_interval_ms = 1000.0 * float(
            feedback_stats.get("recent_max_interval_s", 0.0)
        )
        transmit_interval_ms = 1000.0 * float(
            transmit_stats.get("recent_max_interval_s", 0.0)
        )
        feedback_overruns = int(feedback_stats.get("overrun_count", 0))
        transmit_overruns = int(transmit_stats.get("overrun_count", 0))
        details.append(
            f"max RX/TX interval={feedback_interval_ms:.0f}/{transmit_interval_ms:.0f}ms, "
            f"overruns={feedback_overruns}/{transmit_overruns}"
        )
        if tx_age is not None:
            details.append(f"last transmit={tx_age * 1000.0:.0f}ms ago")

        tx_failures = int(transport_stats.get("serial_tx_failures", 0) or 0)
        parse_errors = int(transport_stats.get("rx_parse_errors", 0) or 0)
        if tx_failures or parse_errors:
            details.append(
                f"serial transmit failures={tx_failures}, feedback parse errors={parse_errors}"
            )
        if transport_stats.get("serial_open") is False:
            details.append("serial port closed")
        for label, key in (
            ("receive error", "receive_error"),
            ("status query error", "status_refresh_error"),
            ("transmit error", "serial_tx_last_error"),
            ("diagnostic error", "diagnostic_error"),
        ):
            error = transport_stats.get(key)
            if error:
                details.append(f"{label}={str(error)[:80]}")
        return "feedback timeout: " + "; ".join(details)

    def _control_tick(self):
        with self._lock:
            transport = self._transport
            connected = self._connected
        if not connected or transport is None:
            return
        try:
            raw = transport.snapshot()
        except Exception as exc:
            with self._lock:
                self._feedback_failures += 1
                enabled = self._enabled
            if enabled:
                self._mark_fault(
                    self._feedback_timeout_diagnostics(
                        detail=f"feedback snapshot failed: {type(exc).__name__}: {exc}"
                    )
                )
            return

        now = time.monotonic()
        names = tuple(item["name"] for item in raw)
        expected_names = tuple(mapping.name for mapping in self._motor_maps)
        snapshot_complete = names == expected_names
        positions = tuple(float(item["position"]) for item in raw)
        velocities = tuple(float(item["velocity"]) for item in raw)
        torques = tuple(float(item["torque"]) for item in raw)
        errors = tuple(int(item["error"]) for item in raw)
        motor_enabled = tuple(item["enabled"] for item in raw)
        motor_status = tuple(item["status"] for item in raw)
        mos_temperatures = tuple(item.get("mos_temperature_c") for item in raw)
        coil_temperatures = tuple(item.get("coil_temperature_c") for item in raw)
        ages = tuple(float(item["age_s"]) for item in raw)
        joint_state = JointState(names, positions, velocities, torques, errors, ages, now,
                                 motor_enabled, motor_status, mos_temperatures, coil_temperatures)
        with self._lock:
            self._last_joints = joint_state
            self._feedback_event.set()
            if self._zero_gravity_active and self._enabled and len(positions) == 7:
                # The safety monitor keeps its reference position at the measured position;
                # manual drag mode does not track a fixed waypoint.
                self._reference_q = np.asarray(positions, dtype=float)
                self._reference_dq = np.zeros(7, dtype=float)
                self._reference_ddq = np.zeros(7, dtype=float)
            enabled = self._enabled
            enabled_joints = set(self._enabled_joints)
            disabling_joints = set(self._disabling_joints)
            transitioning_joints = set(self._mode_transitioning_joints)
            reference_q = self._reference_q.copy()
            config = self._config
            zero_gravity_active = self._zero_gravity_active
            control_mode = self._mode

        freshness_limit = self._freshness_limit(control_mode)
        timeout_attempts = int(config["safety"]["feedback_timeout_consecutive_cycles"])
        with self._lock:
            enabled_since = self._enabled_since
            for item in raw:
                name = item["name"]
                if name in self._feedback_timeout_streaks:
                    self._feedback_timeout_streaks[name] = int(
                        item.get("status_query_consecutive_failures", 0)
                    )
            self._feedback_timeout_streak = max(
                self._feedback_timeout_streaks.values(),
                default=0,
            )
            feedback_timeout_streaks = dict(self._feedback_timeout_streaks)
        feedback_age_by_name = {}
        for name, age in zip(names, ages):
            effective_age = age
            if not math.isfinite(effective_age):
                effective_age = (
                    0.0 if enabled_since is None
                    else max(0.0, now - enabled_since)
                )
            feedback_age_by_name[name] = effective_age
        stale_feedback = tuple(
            (name, feedback_age_by_name[name])
            for name in expected_names
            if name in feedback_age_by_name
            and name not in transitioning_joints
            and feedback_age_by_name[name] > freshness_limit
        )
        query_timeout_joints = tuple(
            name for name, count in feedback_timeout_streaks.items()
            if count >= timeout_attempts
        )
        motor_error = any(errors)
        motor_fault_details = _format_motor_status_faults(
            names,
            errors,
            motor_status,
            mos_temperatures,
            coil_temperatures,
        )
        values_finite = all(np.all(np.isfinite(values)) for values in (positions, velocities, torques))
        non_finite_details = []
        for item in raw:
            invalid_fields = [
                f"{field}={float(item[field])!r}"
                for field in ("position", "velocity", "torque")
                if not math.isfinite(float(item[field]))
            ]
            if invalid_fields:
                non_finite_details.append(f"{item['name']}: {', '.join(invalid_fields)}")
        limit_violation_details = (
            _format_joint_limit_violations(config, names, positions)
            if len(positions) == 7 and values_finite
            else ""
        )
        outside_limits = bool(limit_violation_details)
        feedback_velocity_exceeded = False
        following_error_exceeded = False
        torque_exceeded = False
        unexpected_disable = False
        temperature_critical = []
        temperature_warning = []
        feedback_velocity_details = []
        following_error_details = []
        unexpected_disable_details = []
        temperature_critical_details = []
        observed_temperatures = []
        torque_exceeded_details = []
        observed_velocity = 0.0
        observed_following_error = 0.0
        observed_torque = 0.0
        if len(raw) == 7 and values_finite:
            for i, (mapping, item) in enumerate(zip(self._motor_maps, raw)):
                limits = mapping.limits
                if mapping.name in enabled_joints:
                    measured_velocity = abs(float(item["velocity"]))
                    observed_velocity = max(observed_velocity, measured_velocity)
                    following_error = abs(float(item["position"]) - float(reference_q[i]))
                    observed_following_error = max(observed_following_error, following_error)
                    observed_torque = max(observed_torque, abs(float(item["torque"])))
                    velocity_limit = float(limits["velocity"])
                    velocity_exceeded = measured_velocity > velocity_limit
                    feedback_velocity_exceeded |= velocity_exceeded
                    if velocity_exceeded:
                        feedback_velocity_details.append(
                            f"{mapping.name}={float(item['velocity']):+.6f} rad/s, "
                            f"limit=±{velocity_limit:.6f} rad/s"
                        )
                    following_error_limit = float(
                        limits["pos_vel_following_error"]
                        if control_mode == "POS_VEL"
                        else limits["following_error"]
                    )
                    following_error_exceeded |= following_error > following_error_limit
                    if following_error > following_error_limit:
                        following_error_details.append(
                            f"{mapping.name} measured={float(item['position']):+.6f} rad, "
                            f"reference={float(reference_q[i]):+.6f} rad, "
                            f"error={following_error:.6f} rad, limit={following_error_limit:.6f} rad"
                        )
                    measured_torque = float(item["torque"])
                    protocol_torque_limit = (
                        float(mapping.protocol["tau_max"])
                        * float(mapping.gear_ratio)
                    )
                    peak_torque_limit = min(
                        float(limits["peak_torque_nm"]),
                        protocol_torque_limit,
                    )
                    measured_torque_abs = abs(measured_torque)
                    # When the feedback range is below the rated peak, reaching the range edge is also treated as a fault,
                    # so saturation cannot hide an actual torque that continues to increase.
                    protocol_limited = protocol_torque_limit < float(
                        limits["peak_torque_nm"]
                    )
                    torque_limit_reached = (
                        measured_torque_abs >= protocol_torque_limit * 0.999
                        if protocol_limited
                        else measured_torque_abs > peak_torque_limit
                    )
                    if torque_limit_reached:
                        torque_exceeded = True
                        torque_exceeded_details.append(
                            f"{mapping.name}={measured_torque:+.2f}/"
                            f"{peak_torque_limit:.2f} Nm peak/effective feedback threshold"
                        )
                    motor_unexpectedly_disabled = (
                        item["enabled"] is False
                        and mapping.name not in disabling_joints
                        and mapping.name not in transitioning_joints
                    )
                    unexpected_disable |= motor_unexpectedly_disabled
                    if motor_unexpectedly_disabled:
                        status = int(item["status"])
                        unexpected_disable_details.append(
                            f"{mapping.name} status=0x{status:X} ({motor_status_name(status)})"
                        )
                temperatures = (item.get("mos_temperature_c"), item.get("coil_temperature_c"))
                sensor_readings = [
                    (sensor, float(value))
                    for sensor, value in zip(("MOS", "coil"), temperatures)
                    if value is not None
                ]
                present = [value for _, value in sensor_readings]
                if present and max(present) >= float(config["safety"]["motor_temperature_warning_c"]):
                    temperature_warning.append(mapping.name)
                if present and max(present) >= float(config["safety"]["motor_temperature_critical_c"]):
                    temperature_critical.append(mapping.name)
                    temperature_critical_details.extend(
                        f"{mapping.name} {sensor}={value:.1f}°C "
                        f"(critical threshold={float(config['safety']['motor_temperature_critical_c']):.1f}°C)"
                        for sensor, value in sensor_readings
                        if value >= float(config["safety"]["motor_temperature_critical_c"])
                    )
                observed_temperatures.extend(present)
        with self._lock:
            self._temperature_warning_joints = tuple(temperature_warning)
            self._torque_warning_joints = ()
            self._max_feedback_velocity = max(self._max_feedback_velocity, observed_velocity)
            self._max_following_error = max(self._max_following_error, observed_following_error)
            self._max_measured_torque = max(self._max_measured_torque, observed_torque)
            if observed_temperatures:
                peak = max(observed_temperatures)
                self._max_motor_temperature = peak if self._max_motor_temperature is None else max(self._max_motor_temperature, peak)
        if not snapshot_complete:
            self._mark_fault(
                self._feedback_timeout_diagnostics(
                    ages,
                    detail=f"expected states {expected_names}, received {names}",
                ),
                raw,
            )
            return

        fault_reasons = []
        if not values_finite:
            fault_reasons.append(
                "non-finite motor feedback: "
                + ("; ".join(non_finite_details) or "one or more values are not finite")
            )
        if enabled and stale_feedback:
            fault_reasons.append(
                self._feedback_timeout_diagnostics(
                    ages,
                    detail=(
                        "absolute per-joint feedback age exceeded "
                        f"{freshness_limit:.3f}s: {stale_feedback}"
                    ),
                )
            )
        if enabled and query_timeout_joints:
            query_timeout_details = tuple(
                (name, feedback_timeout_streaks.get(name, 0))
                for name in query_timeout_joints
            )
            fault_reasons.append(
                self._feedback_timeout_diagnostics(
                    ages,
                    detail=(
                        f"per-joint status query failed for {timeout_attempts} or more "
                        f"consecutive independent attempts: {query_timeout_details}"
                    ),
                )
            )
        if motor_error:
            fault_reasons.append(
                "motor-reported fault status: "
                + (motor_fault_details or f"raw error codes={errors}")
            )
        if enabled and outside_limits:
            fault_reasons.append(
                "measured joint position exceeded configured limits: "
                + limit_violation_details
            )
        if enabled and unexpected_disable:
            fault_reasons.append(
                "motor feedback reports disabled while enabled intent is active: "
                + "; ".join(unexpected_disable_details)
            )
        # Manual drag allows the operator to drive joints beyond the normal feedback velocity fault threshold.
        # Velocity telemetry is still collected, but zero-gravity mode does not trigger a fault on this threshold.
        if enabled and not zero_gravity_active and feedback_velocity_exceeded:
            fault_reasons.append(
                "measured joint velocity exceeded configured limit: "
                + "; ".join(feedback_velocity_details)
            )
        if enabled and following_error_exceeded:
            fault_reasons.append(
                "joint following error exceeded configured threshold: "
                + "; ".join(following_error_details)
            )
        if enabled and torque_exceeded:
            fault_reasons.append(
                "measured joint torque exceeded peak/effective feedback limit: "
                + ", ".join(torque_exceeded_details)
            )
        if temperature_critical:
            fault_reasons.append(
                "motor critical temperature: " + "; ".join(temperature_critical_details)
            )
        if fault_reasons:
            self._mark_fault("; ".join(fault_reasons), raw)

    def _mit_transmit_tick(self):
        """Serialize synchronous hold transmissions on the periodic transmission and cancellation paths."""
        with self._tx_tick_lock:
            self._mit_transmit_tick_locked()

    def _pos_vel_keepalive_active_locked(self):
        return (
            self._connected
            and self._enabled
            and self._mode == "POS_VEL"
            and self._phase == "PARKED_POS_VEL"
            and not self._pos_vel_parking
            and not self._mode_transitioning_joints
            and self._fault is None
        )

    def _mit_transmit_tick_locked(self):
        with self._lock:
            transport = self._transport
            # During POS_VEL planning, resend the original hold target so control-frame replies keep refreshing feedback.
            pos_vel_keepalive = self._pos_vel_keepalive_active_locked()
            if pos_vel_keepalive:
                now = time.monotonic()
                if now < self._pos_vel_keepalive_next:
                    return
                refresh_period = min(
                    0.05,
                    max(0.01, self._freshness_limit("POS_VEL") / 4.0),
                )
                self._pos_vel_keepalive_next = now + refresh_period
            else:
                self._pos_vel_keepalive_next = 0.0
            if (
                not self._connected
                or transport is None
                or not self._enabled
                or (self._send_paused and not pos_vel_keepalive)
                # While parked in POS_VEL, motor firmware holds the last target, so the periodic TX thread need not spin.
                or (
                    self._mode == "POS_VEL"
                    and self._phase == "PARKED_POS_VEL"
                    and not pos_vel_keepalive
                )
            ):
                return
            motion_handle = self._active_motion
            command_version = self._task_version
            trajectory_samples = (
                motion_handle._trajectory_samples
                if motion_handle is not None
                and self._phase in {"MOVING", "MOVING_POS_VEL"}
                and self._stop_kind is None
                and self._fault is None
                and motion_handle._trajectory_clock is not None
                and not motion_handle._trajectory_clock.sample(time.monotonic())[3]
                else None
            )
            trajectory_clock = (
                motion_handle._trajectory_clock
                if trajectory_samples is not None else None
            )

        # Compute trajectory progress from the moment sampling actually starts in this transmission cycle.
        now = time.monotonic()
        if trajectory_samples is not None:
            try:
                elapsed, playback_rate, rate_derivative, paused = trajectory_clock.sample(now)
                if paused:
                    sample_q = sample_dq = sample_ddq = None
                else:
                    reference_sample = trajectory_samples.sample_at(max(0.0, elapsed))
                    sample_q, source_dq, source_ddq = (
                        np.asarray(value, dtype=float) for value in reference_sample
                    )
                    sample_dq = source_dq * playback_rate
                    sample_ddq = (
                        source_ddq * playback_rate * playback_rate
                        + source_dq * rate_derivative
                    )
                    if any(
                        value.shape != (7,) or not np.all(np.isfinite(value))
                        for value in (sample_q, sample_dq, sample_ddq)
                    ):
                        raise ValueError(
                            "trajectory sample must contain finite seven-joint q/dq/ddq"
                        )
            except Exception as exc:
                self._mark_fault(f"trajectory sampling failed: {exc}")
                return
            if sample_q is not None:
                with self._lock:
                    if (
                        self._active_motion is motion_handle
                        and motion_handle._trajectory_samples is trajectory_samples
                        and self._phase in {"MOVING", "MOVING_POS_VEL"}
                        and self._stop_kind is None
                        and self._fault is None
                    ):
                        lower = np.asarray([mapping.limits["q_min"] for mapping in self._motor_maps])
                        upper = np.asarray([mapping.limits["q_max"] for mapping in self._motor_maps])
                        self._reference_q = np.clip(sample_q, lower, upper)
                        self._reference_dq = sample_dq.copy()
                        self._reference_ddq = sample_ddq.copy()

        try:
            motor_modes = tuple(transport.motor_mode(mapping.name) for mapping in self._motor_maps)
        except Exception as exc:
            self._mark_fault(f"motor mode query failed during command update: {exc}")
            return

        with self._lock:
            transport = self._transport
            pos_vel_keepalive = self._pos_vel_keepalive_active_locked()
            if (
                not self._connected
                or transport is None
                or not self._enabled
                or (self._send_paused and not pos_vel_keepalive)
                or (
                    self._mode == "POS_VEL"
                    and self._phase == "PARKED_POS_VEL"
                    and not pos_vel_keepalive
                )
            ):
                return
            enabled_joints = set(self._enabled_joints)
            tx_suppressed_joints = set(self._tx_suppressed_joints)
            reference_q = self._reference_q.copy()
            reference_dq = self._reference_dq.copy()
            motor_maps = self._motor_maps
            measured_q = None
            measured_dq = None
            if self._last_joints is not None:
                joints = self._last_joints
                feedback_ages = tuple(
                    age + max(0.0, now - joints.stamp_monotonic)
                    for age in joints.feedback_age_s
                )
                if (
                    len(joints.positions) == 7
                    and len(feedback_ages) == 7
                    and np.all(np.isfinite(joints.positions))
                    and all(
                        age <= self._freshness_limit(self._mode)
                        for age in feedback_ages
                    )
                ):
                    measured_q = np.asarray(joints.positions, dtype=float)
                    measured_dq = np.asarray(joints.velocities, dtype=float)
            sent_tau = self._feedforward_last_tau.copy()
            phase = self._phase
            config = self._config
            zero_gravity_active = self._zero_gravity_active
            trace_mit_tx = self._mit_tx_trace_active and phase == "MOVING"
            if trace_mit_tx:
                self._mit_tx_trace_cycle += 1
                trace_cycle = self._mit_tx_trace_cycle
                self._mit_tx_trace_inflight += 1
                trace_generation = self._mit_tx_trace_generation
            else:
                trace_cycle = 0
                trace_generation = 0
            motion_joint_speed_limits = self._motion_joint_speed_limits.copy()
            stop_kind = self._stop_kind
            hold = phase not in {"MOVING", "MOVING_POS_VEL"}

        if measured_q is None:
            measured_q = reference_q.copy()
            measured_dq = np.zeros(7, dtype=float)
        if measured_dq is None or not np.all(np.isfinite(measured_dq)):
            measured_dq = np.zeros(7, dtype=float)
        kp_commands = np.zeros(7, dtype=float)
        kd_commands = np.zeros(7, dtype=float)
        ff_commands = np.zeros(7, dtype=float)
        for index, mapping in enumerate(motor_maps):
            joint_enabled = mapping.name in enabled_joints
            mit_control = motor_modes[index] == "MIT" and joint_enabled
            kp_nominal = (
                float(mapping.gains["kp"])
                if mit_control and not zero_gravity_active else 0.0
            )
            kd_nominal = (
                float(mapping.gains["kd"])
                if mit_control and not zero_gravity_active else 0.0
            )
            pd_torque = (
                kp_nominal * (float(reference_q[index]) - float(measured_q[index]))
                + kd_nominal * (float(reference_dq[index]) - float(measured_dq[index]))
            )
            demand = pd_torque + float(sent_tau[index]) if mit_control else 0.0
            firmware_limit = float(mapping.protocol["tau_max"]) * float(mapping.gear_ratio)
            peak_limit = float(mapping.limits["peak_torque_nm"])
            total_limit = min(peak_limit, firmware_limit)
            limited_total = float(np.clip(demand, -total_limit, total_limit))
            ff_limit = firmware_limit
            limited_pd = float(np.clip(pd_torque, limited_total - ff_limit, limited_total + ff_limit))
            gain_scale = 1.0 if abs(pd_torque) <= 1e-12 else min(1.0, abs(limited_pd / pd_torque))
            kp_commands[index] = kp_nominal * gain_scale
            kd_commands[index] = kd_nominal * gain_scale
            ff_commands[index] = float(np.clip(limited_total - limited_pd, -ff_limit, ff_limit))

        mit_failures = []
        pos_vel_failures = []
        mit_trace_rows = []
        mit_successes = 0
        pos_vel_successes = 0
        async_stream_tx = bool(getattr(transport, "async_stream_tx", False))
        wait_for_mit_tx = trace_mit_tx or not async_stream_tx
        for i, mapping in enumerate(motor_maps):
            if mapping.name not in enabled_joints or mapping.name in tx_suppressed_joints:
                continue
            mode = motor_modes[i]
            if mode == "MIT":
                tau = float(ff_commands[i])
                trace_row = None
                if trace_mit_tx:
                    trace_start_wall_ns = time.time_ns()
                    trace_start_monotonic_ns = time.monotonic_ns()
                    trace_row = {
                        "cycle": trace_cycle,
                        "frame_index": (trace_cycle - 1) * len(motor_maps) + i + 1,
                        "joint_index": i + 1,
                        "joint_name": mapping.name,
                        "phase": phase,
                        "q_rad": float(reference_q[i]) if not zero_gravity_active else 0.0,
                        "dq_rad_s": float(reference_dq[i]) if not zero_gravity_active else 0.0,
                        "tau_nm": tau,
                        "kp": float(kp_commands[i]),
                        "kd": float(kd_commands[i]),
                        "start_wall_ns": trace_start_wall_ns,
                        "start_monotonic_ns": trace_start_monotonic_ns,
                    }
                try:
                    if not zero_gravity_active:
                        current, sent = self._send_command_if_current(
                            command_version,
                            transport.send_mit,
                            mapping, float(reference_q[i]), float(reference_dq[i]), tau,
                            hold=hold, kp=float(kp_commands[i]), kd=float(kd_commands[i]),
                            wait=wait_for_mit_tx, _task_version=command_version,
                        )
                    else:
                        current, sent = self._send_command_if_current(
                            command_version,
                            transport.send_mit,
                            mapping, 0.0, 0.0, tau, hold=False, kp=0.0, kd=0.0,
                            wait=wait_for_mit_tx, _task_version=command_version,
                        )
                    if not current:
                        if trace_row is not None:
                            trace_row["send_success"] = False
                            trace_row["send_error"] = "motion state changed before transmission"
                        break
                    if sent and wait_for_mit_tx:
                        mit_successes += 1
                    if trace_row is not None:
                        trace_row["send_success"] = bool(sent)
                        trace_row["send_error"] = ""
                except Exception as exc:
                    mit_failures.append(f"{mapping.name}: {exc}")
                    if trace_row is not None:
                        trace_row["send_success"] = False
                        trace_row["send_error"] = f"{type(exc).__name__}: {exc}"
                    # When a single-frame write blocks, do not let the serial write timeout accumulate across the remaining joints in this transmit cycle.
                    break
                finally:
                    if trace_row is not None:
                        trace_row["complete_wall_ns"] = time.time_ns()
                        trace_row["complete_monotonic_ns"] = time.monotonic_ns()
                        mit_trace_rows.append(trace_row)
            elif mode == "POS_VEL" and (
                phase in {"MOVING_POS_VEL", "PAUSED_POS_VEL", "FAULT_HOLD_ENABLED"}
                or pos_vel_keepalive
            ):
                if phase == "MOVING_POS_VEL":
                    velocity_limit = min(
                        float(motion_joint_speed_limits[i]),
                        float(mapping.protocol["dq_max"]) / float(mapping.gear_ratio),
                    )
                    minimum_tracking_speed = min(
                        float(config["motion"]["pos_vel_tracking_min_speed_rad_s"][i]),
                        velocity_limit,
                    )
                    tracking_error = (
                        abs(float(reference_q[i]) - float(measured_q[i]))
                        if measured_q is not None else 0.0
                    )
                    speed_correction = (
                        float(config["motion"]["pos_vel_tracking_error_gain_per_s"])
                        * tracking_error
                    )
                    vmax = min(
                        velocity_limit,
                        max(
                            abs(float(reference_dq[i])) + speed_correction,
                            minimum_tracking_speed,
                        ),
                    )
                elif stop_kind == "emergency":
                    # POS_VEL emergency stop overwrites the old target immediately, avoiding slow approach from the normal park speed.
                    vmax = min(
                        float(mapping.limits["velocity"]),
                        float(mapping.protocol["dq_max"]) / float(mapping.gear_ratio),
                    )
                else:
                    # Normal fault hold and parking use a lower firmware target speed.
                    vmax = float(config["motion"]["park_velocity_rad_s"][i])
                try:
                    current, sent = self._send_command_if_current(
                        command_version,
                        transport.send_pos_vel,
                        mapping, float(reference_q[i]), vmax, repeat=False,
                        wait=not async_stream_tx, _task_version=command_version,
                    )
                    if not current:
                        break
                    if sent and not async_stream_tx:
                        pos_vel_successes += 1
                except Exception as exc:
                    pos_vel_failures.append(f"{mapping.name}: {exc}")
        with self._mit_tx_trace_condition:
            self._mit_tx_frames += mit_successes
            self._mit_tx_failures += len(mit_failures)
            if (
                trace_generation
                and trace_generation == self._mit_tx_trace_generation
                and self._mit_tx_trace_capacity > 0
            ):
                for trace_row in mit_trace_rows:
                    if len(self._mit_tx_trace_frames) >= self._mit_tx_trace_capacity:
                        self._mit_tx_trace_frames.popleft()
                        self._mit_tx_trace_dropped += 1
                    self._mit_tx_trace_frames.append(trace_row)
            if trace_mit_tx:
                self._mit_tx_trace_inflight = max(0, self._mit_tx_trace_inflight - 1)
                self._mit_tx_trace_condition.notify_all()
            self._pos_vel_tx_failures += len(pos_vel_failures)
            completed_at = time.monotonic()
            if mit_successes:
                # Record completion time rather than the potentially slower serial-write start time.
                # This prevents the completed batch's last frame from being misclassified as stale immediately after it is written.
                self._mit_tx_last_success = completed_at
                self._last_command_monotonic = completed_at
            if pos_vel_successes:
                self._pos_vel_tx_frames += pos_vel_successes
                self._pos_vel_tx_last_success = completed_at
                self._last_command_monotonic = completed_at
        failures = mit_failures + pos_vel_failures
        if failures:
            self._mark_fault("motor command failure: " + "; ".join(failures))

    def _send_command_if_current(self, task_version, sender, *args, **kwargs):
        """Check the task version before sending to prevent an old task from overwriting a new hold target."""
        with self._command_send_lock:
            with self._lock:
                if task_version != self._task_version:
                    return False, None
            return True, sender(*args, **kwargs)

    def _transport_tx_task_is_current(self, task_version):
        """TX worker sends a queued trajectory frame only for its current task."""
        with self._lock:
            return self._connected and int(task_version) == self._task_version

    def _transport_tx_result(self, mode, motor_name, succeeded, completed_at, error):
        """Update command watchdog state after an asynchronous serial write completes."""
        with self._lock:
            if mode == "MIT":
                if succeeded:
                    self._mit_tx_frames += 1
                    self._mit_tx_last_success = float(completed_at)
                else:
                    self._mit_tx_failures += 1
            elif mode == "POS_VEL":
                if succeeded:
                    self._pos_vel_tx_frames += 1
                    self._pos_vel_tx_last_success = float(completed_at)
                else:
                    self._pos_vel_tx_failures += 1
            if succeeded:
                self._last_command_monotonic = float(completed_at)
            should_fault = not succeeded and self._enabled
        if should_fault:
            self._mark_fault(
                f"motor command failure: {motor_name or 'unknown joint'}: {error}"
            )

    def _feedforward_tick(self):
        now = time.monotonic()
        with self._lock:
            if not self._connected or not self._enabled:
                return
            reference_q = self._reference_q.copy()
            reference_dq = self._reference_dq.copy()
            reference_ddq = self._reference_ddq.copy()
            enabled_joints = set(self._enabled_joints)
            motor_maps = self._motor_maps
            config = self._config
            dynamics = self._dynamics
            zero_gravity_active = self._zero_gravity_active
            measured_q = (
                np.asarray(self._last_joints.positions, dtype=float)
                if self._last_joints is not None else reference_q.copy()
            )
            measured_dq = (
                np.asarray(self._last_joints.velocities, dtype=float)
                if self._last_joints is not None else np.zeros(7, dtype=float)
            )
            calculation_failed = self._feedforward_failed

        zero = np.zeros(7, dtype=float)
        if measured_dq.shape != (7,) or not np.all(np.isfinite(measured_dq)):
            measured_dq = zero.copy()
        terms = {name: zero.copy() for name in ("gravity", "inertia", "coriolis", "friction")}
        configured = zero.copy()
        zero_gravity_damping = zero.copy()
        zero_gravity_spring = zero.copy()
        unsaturated = zero.copy()
        if bool(config["safety"]["torque_ff_enabled"]) and not calculation_failed:
            configured = np.asarray([float(mapping.gains["tau_ff"]) for mapping in motor_maps], dtype=float)
            if zero_gravity_active:
                model = dynamics.model_torques(measured_q, zero, zero)
                terms["gravity"] = model["gravity"]
                terms["friction"] = dynamics.friction_velocity_torque(measured_dq)
            # Keep MIT Kp/Kd and the position spring at zero.
            # Apply friction compensation along velocity and configured drag viscous damping as torque feedforward.
                damping = np.asarray(
                    config["dynamics"]["zero_gravity_damping_nm_s_per_rad"], dtype=float,
                )
                zero_gravity_damping = -damping * measured_dq
                configured = zero.copy()
                unsaturated = terms["gravity"] + terms["friction"] + zero_gravity_damping
            else:
                terms = dynamics.feedforward(reference_q, reference_dq, reference_ddq, measured_q)
                unsaturated = sum(terms.values(), configured.copy())
        torque_limits = np.asarray([
            min(
                float(mapping.limits["peak_torque_nm"]),
                float(mapping.protocol["tau_max"]) * float(mapping.gear_ratio),
            )
            for i, mapping in enumerate(motor_maps)
        ], dtype=float)
        nominal_period = 1.0 / float(config["dynamics"]["update_hz"])
        with self._lock:
            if self._feedforward_failed:
                terms = {name: zero.copy() for name in ("gravity", "inertia", "coriolis", "friction")}
                configured = zero.copy()
                zero_gravity_damping = zero.copy()
                zero_gravity_spring = zero.copy()
                unsaturated = zero.copy()
                target_tau = zero.copy()
            else:
                target_tau = np.clip(unsaturated, -torque_limits, torque_limits)
                target_tau = np.asarray([
                    target_tau[i] if mapping.name in enabled_joints else 0.0
                    for i, mapping in enumerate(motor_maps)
                ])

            # If the watchdog trips while low-rate dynamics computation runs outside the lock,
            # recompute from the current cache.
            current_tau = self._feedforward_last_tau.copy()
            current_tick = self._feedforward_last_tick
            elapsed = nominal_period if current_tick is None else max(0.0, now - current_tick)
            elapsed = min(elapsed, 2.0 * nominal_period)
            slew = np.asarray(config["dynamics"]["torque_slew_nm_s"], dtype=float) * elapsed
            sent_tau = np.clip(target_tau, current_tau - slew, current_tau + slew)
            self._feedforward_last_tau = sent_tau.copy()
            self._feedforward_last_tick = now
            self._last_feedforward_terms = {
                **{name: tuple(float(value) for value in values) for name, values in terms.items()},
                "configured": tuple(float(value) for value in configured),
                "zero_gravity_damping": tuple(float(value) for value in zero_gravity_damping),
                "zero_gravity_spring": tuple(float(value) for value in zero_gravity_spring),
                "unsaturated": tuple(float(value) for value in unsaturated),
                "sent": tuple(float(value) for value in sent_tau),
            }

    def _feedforward_loop_failure(self, error):
        with self._lock:
            enabled = self._enabled
            self._feedforward_failed = True
        if enabled:
            self._mark_fault(f"feedforward calculation failed: {error}")

    def _tx_loop_failure(self, error):
        with self._lock:
            enabled = self._enabled
        if enabled:
            self._mark_fault(f"command TX worker error: {error}")

    def _watchdog_tick(self):
        with self._lock:
            if not self._connected or not self._enabled:
                self._watchdog_latched = False
                self._feedforward_watchdog_latched = False
                return
            # The intentional disable sequence may stop successful MIT command transmission by design;
            # the disable feedback timeout mechanism manages that transition.
            if self._send_paused or (
                self._disabling_joints and self._enabled_joints.issubset(self._disabling_joints)
            ) or self._mode_transitioning_joints or self._pos_vel_parking:
                return
            transport = self._transport
            pos_vel_streaming = (
                self._phase in {
                    "MOVING_POS_VEL",
                    "PAUSED_POS_VEL",
                    "FAULT_HOLD_ENABLED",
                }
                and transport is not None
                and transport.mode_summary() == "POS_VEL"
            )
            mit_motion_or_hold = transport is not None and any(
                transport.motor_mode(name) == "MIT" for name in self._enabled_joints
            )
            if not mit_motion_or_hold and not pos_vel_streaming:
                return
            if self._mode == "POS_VEL" and self._phase == "PARKED_POS_VEL":
                return
            tx_loop = self._tx_loop
            feedforward_loop = self._feedforward_loop
            feedforward_enabled = bool(self._config["safety"]["torque_ff_enabled"])
            feedforward_timeout = float(self._config["dynamics"]["watchdog_timeout_s"])
            timeout = float(self._config["transport"]["tx_watchdog_timeout_s"])
            last_success = self._pos_vel_tx_last_success if pos_vel_streaming else self._mit_tx_last_success
            enabled_since = self._enabled_since
        if feedforward_enabled:
            if feedforward_loop is None:
                feedforward_stale = True
                feedforward_dead = True
            else:
                feedforward_stats = feedforward_loop.stats()
                feedforward_tick = feedforward_stats["last_tick_monotonic"]
                now = time.monotonic()
                feedforward_dead = not feedforward_stats["running"]
                feedforward_stale = feedforward_dead or (
                    now - enabled_since > feedforward_timeout
                    if feedforward_tick is None and enabled_since is not None
                    else feedforward_tick is None or now - feedforward_tick > feedforward_timeout
                )
            if feedforward_stale:
                with self._lock:
                    first_feedforward_trip = not self._feedforward_watchdog_latched
                    self._feedforward_watchdog_latched = True
                    self._feedforward_failed = True
                    self._feedforward_last_tau[:] = 0.0
                    self._last_feedforward_terms["sent"] = tuple(0.0 for _ in range(7))
                    if first_feedforward_trip:
                        self._watchdog_trips += 1
                self._mark_fault(
                    "dynamics feedforward worker terminated" if feedforward_dead else
                    f"dynamics feedforward watchdog detected stale update (timeout={feedforward_timeout})"
                )
                if feedforward_dead and feedforward_loop is not None:
                    feedforward_loop.start()
            else:
                with self._lock:
                    self._feedforward_watchdog_latched = False
        if tx_loop is None:
            stale = True
            worker_dead = True
            tick_age = None
            success_age = None
        else:
            stats = tx_loop.stats()
            last_tick = stats["last_tick_monotonic"]
            now = time.monotonic()
            tick_age = None if last_tick is None else max(0.0, now - last_tick)
            success_age = None if last_success is None else max(0.0, now - last_success)
            transmit_age = success_age if success_age is not None else (
                None if enabled_since is None else max(0.0, now - enabled_since)
            )
            tick_stale = (now - enabled_since > timeout) if last_tick is None and enabled_since is not None else (
                last_tick is None or now - last_tick > timeout
            )
            stale = tick_stale or transmit_age is None or transmit_age > timeout
            worker_dead = not stats["running"]
        if stale or worker_dead:
            with self._lock:
                # Recheck transition state and the most recent successful command transmission.
                # U2CAN serial mode switching may exceed the watchdog period,
                # even for an intentional MIT -> POS_VEL park-and-hold.
                if self._pos_vel_parking or self._mode_transitioning_joints or self._send_paused:
                    return
                if worker_dead:
                    current_success = None
                else:
                    current_pos_vel_streaming = (
                        self._phase in {"MOVING_POS_VEL", "FAULT_HOLD_ENABLED"}
                        and self._transport is not None
                        and self._transport.mode_summary() == "POS_VEL"
                    )
                    current_mit_active = self._transport is not None and any(
                        self._transport.motor_mode(name) == "MIT" for name in self._enabled_joints
                    )
                    if not current_pos_vel_streaming and not current_mit_active:
                        return
                    current_success = (
                        self._pos_vel_tx_last_success if current_pos_vel_streaming
                        else self._mit_tx_last_success
                    )
                if current_success is not None and time.monotonic() - current_success <= timeout:
                    return
                first_trip = not self._watchdog_latched
                self._watchdog_latched = True
                if first_trip:
                    self._watchdog_trips += 1
            tx_mode = "POS_VEL" if pos_vel_streaming else "MIT"
            reason = (f"{tx_mode} TX worker terminated" if worker_dead else
                      f"{tx_mode} TX watchdog detected stale transmit (tick_age={tick_age}, success_age={success_age}, timeout={timeout})")
            self._mark_fault(reason)
            if worker_dead and tx_loop is not None:
                tx_loop.start()
        else:
            with self._lock:
                self._watchdog_latched = False

    def _watchdog_failure(self, error):
        self._mark_fault(f"command TX watchdog error: {error}")

    def _control_loop_failure(self, error):
        with self._lock:
            enabled = self._enabled
        if enabled:
            self._mark_fault(f"control loop error: {error}")
        else:
            self._mark_fault(f"control loop error: {error}")

    def _mark_fault(self, message: str, raw=None):
        with self._lock:
            transport = self._transport
            if self._fault is None:
                self._fault = str(message)
                self._logger.error("arm7aix fault: %s", message)
            self._task_state = TaskState.FAULT
            self._task_version += 1
            self._pending_plan = None
            if self._planning_task is not None:
                self._planning_task["cancel"].set()
            self._zero_gravity_active = False
            if self._enabled:
                if raw:
                    candidate = np.asarray([item["position"] for item in raw], dtype=float)
                    ages = [float(item["age_s"]) for item in raw]
                    lower = np.asarray([m["limits"]["q_min"] for m in self._config["motors"].values()])
                    upper = np.asarray([m["limits"]["q_max"] for m in self._config["motors"].values()])
                    if candidate.shape == (7,) and np.all(np.isfinite(candidate)) and all(age <= self._freshness_limit() for age in ages):
                        self._reference_q = np.clip(candidate, lower, upper)
                self._reference_dq = np.zeros(7, dtype=float)
                self._reference_ddq = np.zeros(7, dtype=float)
                self._phase = "FAULT_HOLD_ENABLED"
                self._stop_kind = "fault"
                self._motion_abort.set()
            elif self._connected:
                self._phase = "CONNECTED_DISABLED"
        if transport is not None:
            try:
                transport.cancel_pending_stream_commands()
            except Exception:
                pass

    def _feedback(self, *, require_fresh=True):
        with self._lock:
            joints = self._last_joints
        if joints is None:
            raise StateError("no feedback received yet")
        now = time.monotonic()
        ages = tuple(age + max(0.0, now - joints.stamp_monotonic) for age in joints.feedback_age_s)
        if require_fresh and any(age > self._freshness_limit() for age in ages):
            raise StateError("joint feedback is stale")
        return JointState(joints.names, joints.positions, joints.velocities, joints.torques,
                          joints.motor_errors, ages, now, joints.motor_enabled, joints.motor_status,
                          joints.mos_temperature_c, joints.coil_temperature_c)

    def _wait_for_motor_state(
        self,
        motor_names,
        expected_enabled: bool,
        timeout: Optional[float] = None,
        *,
        after_monotonic: Optional[float] = None,
    ):
        names = tuple(motor_names)
        if timeout is None:
            timeout = float(self._config["safety"]["enable_feedback_wait_s"])
        deadline = time.monotonic() + float(timeout)
        while time.monotonic() < deadline:
            try:
                joints = self._feedback(require_fresh=True)
            except StateError:
                joints = None
            if joints is not None:
                by_name = {name: i for i, name in enumerate(joints.names)}
                if any(name not in by_name for name in names):
                    raise StateError(f"feedback is missing requested joints: {names}")
                indices = [by_name[name] for name in names]
                errors = [joints.motor_errors[i] for i in indices]
                if any(errors) and expected_enabled:
                    raise MotorFaultError(f"motor fault while waiting for state: {dict(zip(names, errors))}")
                states = [joints.motor_enabled[i] for i in indices]
                feedback_is_new = after_monotonic is None or all(
                    joints.stamp_monotonic - joints.feedback_age_s[i] > after_monotonic
                    for i in indices
                )
                if feedback_is_new and not any(errors) and all(value is expected_enabled for value in states):
                    return joints
            self._feedback_event.wait(min(0.02, max(0.0, deadline - time.monotonic())))
            self._feedback_event.clear()
        expected = "enabled" if expected_enabled else "disabled"
        raise CommunicationError(f"motor feedback did not confirm {expected} state for: {names}")

    @_serialize_task_transition
    def read_motor_modes(
        self,
        motor_names=None,
        timeout: Optional[float] = None,
    ) -> dict[str, str]:
        """Read the actual control mode of the selected motors online via U2CAN RID 10."""
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before read_motor_modes()")
            if self._task_state == TaskState.MODE_TRANSITION:
                raise StateError("cannot read motor modes during a mode transition")
            if self._planning_task is not None or self._pending_plan is not None:
                raise StateError("cannot read motor modes while a motion task is planning or ready")
            if self._active_motion is not None and not self._active_motion.done:
                raise StateError("cannot read motor modes while a motion is active")
            transport = self._transport
            if timeout is None:
                timeout = float(self._config["safety"]["enable_feedback_wait_s"])

        modes = transport.read_motor_modes(motor_names, timeout_s=float(timeout))
        with self._lock:
            if self._transport is not transport or not self._connected:
                raise StateError("connection changed while reading motor modes")
            self._mode = transport.mode_summary()
        return modes

    def enable(self, *, mode="POS_VEL"):
        """Enable in POS_VEL by default; pass mode="MIT" to explicitly select MIT."""
        selected_mode = str(mode).strip().upper()
        if selected_mode == "POS_VEL":
            return self.enable_pos_vel()
        if selected_mode == "MIT":
            return self._enable_mit()
        raise ValueError("mode must be 'POS_VEL' or 'MIT'")

    @_serialize_task_transition
    def _enable_mit(self):
        """Enable all seven axes in MIT mode and hold current positions."""
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before enable()")
            if self._fault:
                raise MotorFaultError(f"fault is latched: {self._fault}; inspect state and clear it first")
            if self._planning_task is not None or self._pending_plan is not None:
                raise StateError("cannot change motor mode while a motion task is planning or ready")
            if self._active_motion is not None and not self._active_motion.done:
                raise StateError("cannot change motor mode while a motion is active")
            mode_timeout = float(self._config["safety"]["enable_feedback_wait_s"])
        modes = self.read_motor_modes(timeout=mode_timeout)
        unsupported = {
            name: mode for name, mode in modes.items()
            if mode not in {"MIT", "POS_VEL"}
        }
        if unsupported:
            raise StateError(f"cannot enable with unsupported motor control modes: {unsupported}")

        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before enable()")
            if self._fault:
                raise MotorFaultError(f"fault is latched: {self._fault}; inspect state and clear it first")
            if self._planning_task is not None or self._pending_plan is not None:
                raise StateError("cannot change motor mode while a motion task is planning or ready")
            if self._active_motion is not None and not self._active_motion.done:
                raise StateError("cannot change motor mode while a motion is active")
            wait_s = float(self._config["safety"]["enable_feedback_wait_s"])
            transport = self._transport
            already_in_mit = (
                len(self._enabled_joints) == len(self._motor_maps)
                and self._mode == "MIT"
            )
            if already_in_mit:
                selected = []
                previous_send_paused = self._send_paused
                previous_phase = self._phase
            elif self._mode == "MIT":
                selected = [
                    mapping.name for mapping in self._motor_maps
                    if mapping.name not in self._enabled_joints
                ]
                previous_send_paused = self._send_paused
                previous_phase = self._phase
                self._task_state = TaskState.MODE_TRANSITION
                self._task_version += 1
                transition_version = self._task_version
                self._mode_transitioning_joints.update(selected)
                self._send_paused = True
            else:
                selected = [mapping.name for mapping in self._motor_maps]
                previous_send_paused = self._send_paused
                previous_phase = self._phase
                self._task_state = TaskState.MODE_TRANSITION
                self._task_version += 1
                transition_version = self._task_version
                self._mode_transitioning_joints.update(selected)
                self._send_paused = True
        if already_in_mit:
            return self.hold_current()
        deadline = time.monotonic() + wait_s
        try:
            while time.monotonic() < deadline:
                self._feedback_event.wait(min(0.02, max(0.0, deadline - time.monotonic())))
                self._feedback_event.clear()
                try:
                    joints = self._feedback()
                    if any(joints.motor_errors):
                        raise MotorFaultError(f"motor errors prevent enable: {joints.motor_errors}")
                    q = np.asarray(joints.positions, dtype=float)
                    if not np.all(np.isfinite(q)):
                        raise MotorFaultError("non-finite joint position prevents enable")
                    limit_details = _format_joint_limit_violations(
                        self._config,
                        tuple(self._config["motors"]),
                        q,
                    )
                    if limit_details:
                        raise MotorFaultError(
                            "measured joint position is outside configured limits; "
                            f"enable refused: {limit_details}"
                        )
                    break
                except StateError:
                    continue
            else:
                raise CommunicationError(
                    "no fresh feedback from all seven motors before enable timeout"
                )
        except Exception:
            with self._lock:
                self._mode_transitioning_joints.difference_update(selected)
                self._send_paused = previous_send_paused
                if self._fault is None:
                    self._phase = previous_phase
                    self._task_state = TaskState.IDLE
            raise

        with self._lock:
            if self._fault:
                self._mode_transitioning_joints.difference_update(selected)
                self._send_paused = previous_send_paused
                raise MotorFaultError(
                    f"enable cancelled by a newly latched fault: {self._fault}"
                )
            if self._task_version != transition_version:
                self._mode_transitioning_joints.difference_update(selected)
                self._send_paused = previous_send_paused
                self._phase = previous_phase
                if self._fault is None:
                    self._task_state = TaskState.IDLE
                raise StateError("enable transition was invalidated before sending commands")
            for i, mapping in enumerate(self._motor_maps):
                self._reference_q[i] = q[i]
                self._reference_dq[i] = 0.0
                self._reference_ddq[i] = 0.0
            self._send_paused = True
        transition_started = time.monotonic()
        try:
            transport.enable_motors(selected)
        except BaseException as exc:
            # Some enable frames may already have reached the motors. Preserve enabled intent and start sending measured-position hold commands;
            # do not handle this uncertain state by disabling the motors.
            with self._lock:
                self._enabled = True
                self._enabled_since = time.monotonic()
                self._enabled_joints.update(selected)
                self._mode = transport.mode_summary()
                self._mode_transitioning_joints.difference_update(selected)
                self._disable_confirmed = False
                self._mit_tx_last_success = None
                self._send_paused = False
                self._phase = "ENABLED_HOLD"
            if isinstance(exc, Exception):
                self._mark_fault(f"enable sequence failed; holding enabled: {exc}")
                raise CommunicationError(str(exc)) from exc
            raise
        with self._lock:
            self._enabled = True
            self._enabled_since = time.monotonic()
            self._enabled_joints.update(selected)
            self._mode = transport.mode_summary()
            self._disable_confirmed = False
            self._mit_tx_last_success = None
            self._send_paused = False
            self._phase = "ENABLED_HOLD"
        try:
            self._wait_for_motor_state(
                selected, expected_enabled=True, timeout=wait_s, after_monotonic=transition_started,
            )
        except Exception as exc:
            self._mark_fault(f"enable feedback not confirmed; holding enabled intent: {exc}")
            raise CommunicationError(str(exc)) from exc
        finally:
            with self._lock:
                self._mode_transitioning_joints.difference_update(selected)
                if self._fault is None:
                    self._task_state = TaskState.IDLE
        return self.hold_current()

    @_serialize_task_transition
    def enable_pos_vel(self):
        """Enable all seven drives directly in POS_VEL at their measured positions."""
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before enable_pos_vel()")
            if self._fault:
                raise MotorFaultError(f"fault is latched: {self._fault}; inspect state and clear it first")
            if self._planning_task is not None or self._pending_plan is not None:
                raise StateError("cannot change motor mode while a motion task is planning or ready")
            if self._active_motion is not None and not self._active_motion.done:
                raise StateError("cannot change motor mode while a motion is active")
            mode_timeout = float(self._config["safety"]["enable_feedback_wait_s"])
        modes = self.read_motor_modes(timeout=mode_timeout)
        unsupported = {
            name: mode for name, mode in modes.items()
            if mode not in {"MIT", "POS_VEL"}
            and not is_reported_unknown_motor_mode(mode)
        }
        if unsupported:
            raise StateError(
                f"cannot enable POS_VEL from unsupported motor modes: {unsupported}"
            )

        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before enable_pos_vel()")
            if self._fault:
                raise MotorFaultError(f"fault is latched: {self._fault}; inspect state and clear it first")
            if self._planning_task is not None or self._pending_plan is not None:
                raise StateError("cannot change motor mode while a motion task is planning or ready")
            if self._active_motion is not None and not self._active_motion.done:
                raise StateError("cannot change motor mode while a motion is active")
            transport = self._transport
            wait_s = float(self._config["safety"]["enable_feedback_wait_s"])
            selected = tuple(mapping.name for mapping in self._motor_maps)
            speeds = tuple(float(value) for value in self._config["motion"]["park_velocity_rad_s"])
            self._zero_gravity_active = False
            previous_send_paused = self._send_paused
            previous_phase = self._phase
            self._task_state = TaskState.MODE_TRANSITION
            self._task_version += 1
            transition_version = self._task_version
            self._mode_transitioning_joints.update(selected)
            self._send_paused = True
            self._phase = "ENABLING_POS_VEL"

        try:
            joints = self.wait_for_feedback(timeout=wait_s)
            if any(joints.motor_errors):
                raise MotorFaultError(f"motor errors prevent POS_VEL enable: {joints.motor_errors}")
            q = np.asarray(joints.positions, dtype=float)
            if q.shape != (7,) or not np.all(np.isfinite(q)):
                raise MotorFaultError("non-finite joint position prevents POS_VEL enable")
            limit_details = _format_joint_limit_violations(
                self._config,
                tuple(mapping.name for mapping in self._motor_maps),
                q,
            )
            if limit_details:
                raise MotorFaultError(
                    "measured joint position is outside configured limits; "
                    f"POS_VEL enable refused: {limit_details}"
                )
        except Exception:
            with self._lock:
                self._mode_transitioning_joints.difference_update(selected)
                self._send_paused = previous_send_paused
                if self._fault is None:
                    self._phase = previous_phase
                    self._task_state = TaskState.IDLE
            raise

        positions_by_name = {name: float(q[i]) for i, name in enumerate(selected)}
        speeds_by_name = {name: speeds[i] for i, name in enumerate(selected)}
        with self._lock:
            if self._fault:
                self._mode_transitioning_joints.difference_update(selected)
                self._send_paused = previous_send_paused
                raise MotorFaultError(
                    f"POS_VEL enable cancelled by a newly latched fault: {self._fault}"
                )
            if self._task_version != transition_version:
                self._mode_transitioning_joints.difference_update(selected)
                self._send_paused = previous_send_paused
                self._phase = previous_phase
                if self._fault is None:
                    self._task_state = TaskState.IDLE
                raise StateError("POS_VEL enable transition was invalidated before sending commands")
            self._reference_q = q.copy()
            self._reference_dq = np.zeros(7)
            self._reference_ddq = np.zeros(7)
            self._send_paused = True
        transition_started = time.monotonic()
        try:
            transport.enable_pos_vel_motors(positions_by_name, speeds_by_name, selected)
        except BaseException as exc:
            with self._lock:
            # If the mode switch does not complete, enabled intent must be preserved;
            # do not fall back to sending MIT commands.
                self._enabled = True
                self._enabled_since = time.monotonic()
                self._enabled_joints.update(selected)
                self._mode = transport.mode_summary()
                self._mode_transitioning_joints.difference_update(selected)
                self._disable_confirmed = False
                self._send_paused = True
                self._phase = "FAULT_HOLD_ENABLED"
            if isinstance(exc, Exception):
                self._mark_fault(f"POS_VEL enable sequence failed; preserving enabled intent: {exc}")
                raise CommunicationError(str(exc)) from exc
            raise

        with self._lock:
            self._enabled = True
            self._enabled_since = time.monotonic()
            self._enabled_joints.update(selected)
            self._mode = transport.mode_summary()
            self._disable_confirmed = False
            self._pos_vel_tx_last_success = time.monotonic()
            self._pos_vel_tx_frames += len(selected) * int(self._config["transport"]["command_repeat_count"])
            self._send_paused = True
            self._phase = "PARKED_POS_VEL"
        try:
            self._wait_for_motor_state(
                selected, expected_enabled=True, timeout=wait_s, after_monotonic=transition_started,
            )
        except Exception as exc:
            self._mark_fault(f"POS_VEL enable feedback not confirmed; preserving enabled intent: {exc}")
            raise CommunicationError(str(exc)) from exc
        finally:
            with self._lock:
                self._mode_transitioning_joints.difference_update(selected)
                if self._fault is None:
                    self._task_state = TaskState.IDLE
        return self

    @_serialize_task_transition
    def enable_joint(self, joint_name: str):
        if joint_name not in {mapping.name for mapping in self._motor_maps}:
            raise StateError(f"unknown joint {joint_name}")
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before enable_joint()")
            if self._fault:
                raise MotorFaultError(f"fault is latched: {self._fault}; inspect state and clear it first")
            if self._planning_task is not None or self._pending_plan is not None:
                raise StateError("cannot change motor mode while a motion task is planning or ready")
            if self._active_motion is not None and not self._active_motion.done:
                raise StateError("cannot change motor mode while a motion is active")
            mode_timeout = float(self._config["safety"]["enable_feedback_wait_s"])
        modes = self.read_motor_modes((joint_name,), timeout=mode_timeout)
        if modes[joint_name] not in {"MIT", "POS_VEL"}:
            raise StateError(
                f"cannot enable {joint_name} from unsupported motor mode {modes[joint_name]}"
            )

        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before enable_joint()")
            if self._fault:
                raise MotorFaultError(f"fault is latched: {self._fault}; inspect state and clear it first")
            if self._planning_task is not None or self._pending_plan is not None:
                raise StateError("cannot change motor mode while a motion task is planning or ready")
            if self._active_motion is not None and not self._active_motion.done:
                raise StateError("cannot change motor mode while a motion is active")
            transport = self._transport
            already_enabled_in_mit = (
                joint_name in self._enabled_joints and transport.motor_mode(joint_name) == "MIT"
            )
            previous_send_paused = self._send_paused
            previous_phase = self._phase
            if not already_enabled_in_mit:
                self._task_version += 1
                transition_version = self._task_version
                self._task_state = TaskState.MODE_TRANSITION
                self._mode_transitioning_joints.add(joint_name)
                self._send_paused = True
        if already_enabled_in_mit:
            return self.hold_current()
        try:
            joints = self.wait_for_feedback()
            if any(joints.motor_errors):
                raise MotorFaultError(f"motor errors prevent enable: {joints.motor_errors}")
            index = next(i for i, name in enumerate(joints.names) if name == joint_name)
            q = np.asarray(joints.positions, dtype=float)
            if not np.all(np.isfinite(q)):
                raise MotorFaultError("non-finite joint position prevents enable")
            limit_details = _format_joint_limit_violations(
                self._config,
                (joint_name,),
                (q[index],),
            )
            if limit_details:
                raise MotorFaultError(
                    f"measured joint position is outside configured limits; enable refused: "
                    f"{limit_details}"
                )
        except Exception:
            with self._lock:
                self._mode_transitioning_joints.discard(joint_name)
                self._send_paused = previous_send_paused
                if self._fault is None:
                    self._task_state = TaskState.IDLE
            raise
        with self._lock:
            if self._fault:
                self._mode_transitioning_joints.discard(joint_name)
                self._send_paused = previous_send_paused
                raise MotorFaultError(
                    f"enable_joint({joint_name}) cancelled by a newly latched fault: {self._fault}"
                )
            if self._task_version != transition_version:
                self._mode_transitioning_joints.discard(joint_name)
                self._send_paused = previous_send_paused
                if self._fault is None:
                    self._phase = previous_phase
                    self._task_state = TaskState.IDLE
                raise StateError(
                    f"enable_joint({joint_name}) transition was invalidated before sending commands"
                )
            self._reference_q[index] = q[index]
            self._reference_dq[index] = 0.0
            self._reference_ddq[index] = 0.0
        transition_started = time.monotonic()
        try:
            transport.enable_motors([joint_name])
        except BaseException as exc:
            with self._lock:
            # Before the send error occurred, the enable frame may already have reached the selected joint.
                self._enabled_joints.add(joint_name)
                self._enabled = True
                self._enabled_since = time.monotonic()
                self._disable_confirmed = False
                self._mode = transport.mode_summary()
                self._mode_transitioning_joints.discard(joint_name)
                self._mit_tx_last_success = None
                self._send_paused = False
                self._phase = "ENABLED_HOLD"
            if isinstance(exc, Exception):
                self._mark_fault(f"enable_joint({joint_name}) failed; preserving enabled intent: {exc}")
                raise CommunicationError(str(exc)) from exc
            raise
        with self._lock:
            self._enabled_joints.add(joint_name)
            self._enabled = True
            self._enabled_since = time.monotonic()
            self._mode = transport.mode_summary()
            self._disable_confirmed = False
            self._mit_tx_last_success = None
            self._send_paused = False
            self._phase = "ENABLED_HOLD"
        try:
            self._wait_for_motor_state(
                [joint_name], expected_enabled=True, after_monotonic=transition_started,
            )
        except Exception as exc:
            self._mark_fault(f"enable_joint({joint_name}) feedback not confirmed; holding enabled intent: {exc}")
            raise CommunicationError(str(exc)) from exc
        finally:
            with self._lock:
                self._mode_transitioning_joints.discard(joint_name)
                if self._fault is None:
                    self._task_state = TaskState.IDLE
        return self.hold_current()

    def hold_current(self, *, joint_names=None):
        """Hold the measured pose for the configured enable-hold duration."""
        with self._lock:
            duration_s = float(self._config["motion"]["enable_hold_duration_s"])
        return self._hold_current_for(duration_s, joint_names=joint_names)

    def start_zero_gravity(self):
        """Start gravity-compensated MIT hand-guiding with configured viscous damping."""
        self._require_enabled()
        self._require_all_joints_enabled()
        with self._lock:
            transport = self._transport
            config = self._config
            if transport is None:
                raise StateError("connect() must be called before start_zero_gravity()")
            if self._active_motion is not None and not self._active_motion.done:
                raise StateError("cannot start zero-gravity mode while a motion is active")
            if not bool(config["safety"]["torque_ff_enabled"]):
                raise StateError("zero-gravity mode requires safety.torque_ff_enabled: true")
            if any(transport.motor_mode(mapping.name) != "MIT" for mapping in self._motor_maps):
                raise StateError("zero-gravity mode requires all seven motors in MIT mode")
        joints = self._feedback(require_fresh=True)
        if any(joints.motor_errors):
            raise MotorFaultError(f"motor errors prevent zero-gravity mode: {joints.motor_errors}")
        if any(value is not True for value in joints.motor_enabled):
            raise MotorFaultError("fresh feedback has not confirmed all seven motors enabled")
        q = self._current_q()
        with self._lock:
            self._reference_q = q.copy()
            self._reference_dq = np.zeros(7, dtype=float)
            self._reference_ddq = np.zeros(7, dtype=float)
            self._zero_gravity_active = True
            self._phase = "ZERO_GRAVITY"
            self._stop_kind = None
            self._motion_abort.clear()
        return self

    def stop_zero_gravity(self):
        """Leave hand-guiding and MIT-hold the current measured pose."""
        self._require_enabled()
        with self._lock:
            if not self._zero_gravity_active:
                return self
            if self._active_motion is not None and not self._active_motion.done:
                raise StateError("cannot stop zero-gravity mode while a motion is active")
        q = self._current_q()
        with self._lock:
            self._zero_gravity_active = False
            self._reference_q = q.copy()
            self._reference_dq = np.zeros(7, dtype=float)
            self._reference_ddq = np.zeros(7, dtype=float)
            self._phase = "ENABLED_HOLD"
        return self

    def run_zero_gravity(
        self,
        *,
        duration_s: Optional[float] = None,
        status_callback: Optional[Callable[[ArmState], None]] = None,
        status_period_s: float = 0.5,
        interrupt_action: str = "emergency_stop",
    ):
        """Connect, enable, and run gravity-compensated drag; Ctrl+C stops via the selected interface while keeping motors enabled.

        With ``duration_s=None``, run until Ctrl+C is received. The status callback only reads state
        and does not take over the control loop. ``interrupt_action`` may be ``"stop"`` or
        ``"emergency_stop"``, defaulting to software emergency stop. Neither operation switches modes or disables the motors;
        software emergency stop latches a fault, while a smooth stop does not.
        """
        if duration_s is not None:
            duration_s = float(duration_s)
            if not np.isfinite(duration_s) or duration_s <= 0.0:
                raise ValueError("duration_s must be finite and positive, or None")
        status_period_s = float(status_period_s)
        if not np.isfinite(status_period_s) or status_period_s <= 0.0:
            raise ValueError("status_period_s must be finite and positive")
        if status_callback is not None and not callable(status_callback):
            raise TypeError("status_callback must be callable or None")
        interrupt_action = str(interrupt_action).strip().lower()
        if interrupt_action not in {"stop", "emergency_stop"}:
            raise ValueError("interrupt_action must be 'stop' or 'emergency_stop'")
        with self._lock:
            if self._active_motion is not None and not self._active_motion.done:
                raise StateError("cannot start zero-gravity mode while a motion is active")

        deadline = None if duration_s is None else time.monotonic() + duration_s
        try:
            self.connect()
            self.wait_for_feedback()
            # Zero-gravity mode requires MIT, so explicitly enable MIT mode and hand over the current position.
            self.enable(mode="MIT")
            self.start_zero_gravity()
            self._logger.info(
                "Zero-gravity drag started; Ctrl+C will invoke %s and keep motors enabled",
                interrupt_action,
            )

            next_status = time.monotonic()
            while True:
                state = self.get_state()
                if state.fault:
                    raise MotorFaultError(f"zero-gravity stopped because a fault was latched: {state.fault}")

                now = time.monotonic()
                if status_callback is not None and now >= next_status:
                    status_callback(state)
                    next_status = now + status_period_s

                remaining = None if deadline is None else deadline - now
                if remaining is not None and remaining <= 0.0:
                    break
                time.sleep(0.05 if remaining is None else min(0.05, remaining))
        except KeyboardInterrupt:
            self._logger.info(
                "Received Ctrl+C; invoking %s while keeping motors enabled",
                interrupt_action,
            )
            if self.get_state().connected:
                if interrupt_action == "stop":
                    self.stop()
                else:
                    self.emergency_stop()
            return self
        except BaseException:
            # If communication fails during park-and-hold too, retain and report the original error.
            # In neither case are disable commands sent.
            try:
                if self.get_state().enabled:
                    self.park_pos_vel()
            except Exception as park_error:
                self._logger.error("could not finish POS_VEL park after zero-gravity error: %s", park_error)
            raise

        if self.get_state().enabled:
            self.park_pos_vel()
        return self

    def _hold_current_for(self, duration_s: float, *, joint_names=None):
        """MIT-hold each selected enabled axis at its freshly measured position."""
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before hold_current()")
            if not self._enabled_joints:
                raise StateError("hold_current() requires at least one enabled joint")
            transport = self._transport
            enabled_names = set(self._enabled_joints)
            requested = (
                enabled_names if joint_names is None else
                {joint_names} if isinstance(joint_names, str) else set(joint_names)
            )
            unknown = requested - {mapping.name for mapping in self._motor_maps}
            if unknown:
                raise StateError(f"unknown joints: {sorted(unknown)}")
            selected_names = tuple(
                mapping.name for mapping in self._motor_maps
                if mapping.name in (enabled_names & requested) and transport.motor_mode(mapping.name) == "MIT"
            )
            config = self._config
            self._zero_gravity_active = False
        if not selected_names:
            # Joints already in POS_VEL continue to hold position via their motor firmware.
            return self
        duration = float(duration_s)
        if not np.isfinite(duration) or duration <= 0.0:
            raise ValueError("duration_s must be finite and positive")
        joints = self._feedback(require_fresh=True)
        by_name = {name: i for i, name in enumerate(joints.names)}
        indices = [by_name[name] for name in selected_names]
        if any(joints.motor_errors[i] for i in indices):
            raise MotorFaultError("motor faults prevent MIT current-pose hold")
        if any(joints.motor_enabled[i] is not True for i in indices):
            raise MotorFaultError("fresh feedback has not confirmed every selected motor enabled")
        q = np.asarray(joints.positions, dtype=float)
        if not np.all(np.isfinite(q)):
            raise MotorFaultError("non-finite joint feedback prevents MIT current-pose hold")
        limit_details = _format_joint_limit_violations(
            config,
            selected_names,
            q[indices],
        )
        if limit_details:
            raise MotorFaultError(
                "measured joint position is outside configured limits; hold refused: "
                f"{limit_details}"
            )
        with self._lock:
            for i in indices:
                self._reference_q[i] = q[i]
                self._reference_dq[i] = 0.0
                self._reference_ddq[i] = 0.0
            self._phase = "MIT_HOLD_CURRENT"
            self._send_paused = False

        deadline = time.monotonic() + duration
        feedback_period = 1.0 / float(config["transport"]["loop_hz"])
        try:
            while time.monotonic() < deadline:
                current = self._feedback(require_fresh=True)
                if any(current.motor_errors[i] for i in indices):
                    raise MotorFaultError("motor fault appeared during MIT current-pose hold")
                if any(current.motor_enabled[i] is not True for i in indices):
                    raise MotorFaultError("motor left enabled state during MIT current-pose hold")
                self._feedback_event.wait(min(feedback_period, max(0.0, deadline - time.monotonic())))
                self._feedback_event.clear()
        finally:
            with self._lock:
                self._phase = "FAULT_HOLD_ENABLED" if self._fault else "ENABLED_HOLD"
        return self

    @_serialize_task_transition
    def park_pos_vel(self):
        """Switch enabled drives directly to POS_VEL and hold their measured positions."""
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before park_pos_vel()")
            if not self._enabled_joints:
                return self
            self._zero_gravity_active = False
            transport = self._transport
            handle = self._active_motion
            planning = self._planning_task
            pending_plan = self._pending_plan
            fault = self._fault
            selected_names = tuple(
                mapping.name for mapping in self._motor_maps if mapping.name in self._enabled_joints
            )
            wait_s = float(self._config["safety"]["enable_feedback_wait_s"])

        if (
            (handle is not None and handle._thread is not None and handle._thread.is_alive())
            or planning is not None
            or pending_plan is not None
        ):
            self._abort_active_motion("mode_transition")

        with self._lock:
            self._task_state = TaskState.MODE_TRANSITION
            self._task_version += 1
            self._pos_vel_parking = True
        try:
            return self._park_enabled_joints_pos_vel(transport, selected_names, wait_s)
        finally:
            with self._lock:
                self._pos_vel_parking = False
                if self._fault is None:
                    self._task_state = TaskState.IDLE

    def _park_enabled_joints_pos_vel(self, transport, selected_names, wait_s):
        # Use the latest measured position as the firmware hold target.
        # Do not insert an extra MIT hold phase before switching modes.
        speeds = self._config["motion"]["park_velocity_rad_s"]
        by_name = {mapping.name: i for i, mapping in enumerate(self._motor_maps)}
        for mapping in self._motor_maps:
            name = mapping.name
            if name not in selected_names:
                continue
            joints = self._feedback(require_fresh=True)
            index = by_name[name]
            if joints.motor_errors[index]:
                self._logger.error("cannot switch %s to POS_VEL while motor fault code %s is active", name, joints.motor_errors[index])
                continue
            if joints.motor_enabled[index] is not True:
                self._logger.error("cannot switch %s to POS_VEL without enabled feedback", name)
                continue
            started = time.monotonic()
            mode = transport.motor_mode(name)
            if mode != "POS_VEL":
                with self._lock:
                    self._mode_transitioning_joints.add(name)
                    self._tx_suppressed_joints.add(name)
                try:
                    transport.switch_motor_to_pos_vel(name)
                    joints = self._wait_for_motor_state(
                        [name], expected_enabled=True, timeout=wait_s, after_monotonic=started,
                    )
                except Exception:
                    # If exiting MIT mode fails, restore the previous enabled mode.
                    # A case already in POS_VEL does not enter this branch and sends no MIT commands.
                    if mode == "MIT":
                        try:
                            transport.enable_motors([name])
                            with self._lock:
                                self._mode = transport.mode_summary()
                        except Exception as recovery_error:
                            self._logger.error("could not recover %s to MIT after park failure: %s", name, recovery_error)
                    raise
                finally:
                    with self._lock:
                        self._mode_transitioning_joints.discard(name)
                        self._tx_suppressed_joints.discard(name)
            else:
                joints = self._feedback(require_fresh=True)
            q = float(joints.positions[index])
            if not np.isfinite(q):
                raise MotorFaultError(f"non-finite feedback prevents POS_VEL hold for {name}")
            cfg = self._config["motors"][name]["limits"]
            if q < float(cfg["q_min"]) or q > float(cfg["q_max"]):
                raise MotorFaultError(
                    f"measured position for {name}={q:+.6f} rad is outside "
                    f"[{float(cfg['q_min']):+.6f}, {float(cfg['q_max']):+.6f}] rad"
                )
            with self._lock:
                self._reference_q[index] = q
                self._reference_dq[index] = 0.0
                self._reference_ddq[index] = 0.0
            sent = transport.send_pos_vel(mapping, q, float(speeds[index]))
            with self._lock:
                if sent:
                    self._pos_vel_tx_frames += int(self._config["transport"]["command_repeat_count"])
                    self._pos_vel_tx_last_success = time.monotonic()
                else:
                    self._pos_vel_tx_failures += 1
            if not sent:
                raise CommunicationError(f"failed to send POS_VEL hold setpoint for {name}")

        with self._lock:
            self._mode = transport.mode_summary()
            all_active_parked = all(transport.motor_mode(name) == "POS_VEL" for name in selected_names)
            self._send_paused = all_active_parked
            self._phase = "PARKED_POS_VEL" if all_active_parked else "PARK_PARTIAL"
        return self

    def _park_after_pos_vel_motion(self):
        """Freeze the terminal POS_VEL target at feedback and confirm it is stable."""
        with self._lock:
            transport = self._transport
            if not self._connected or transport is None or not self._enabled_joints:
                raise StateError("cannot park POS_VEL motion without connected, enabled motors")
            selected_names = tuple(
                mapping.name for mapping in self._motor_maps if mapping.name in self._enabled_joints
            )
            wait_s = float(self._config["safety"]["enable_feedback_wait_s"])
            self._pos_vel_parking = True
        try:
            self._park_enabled_joints_pos_vel(transport, selected_names, wait_s)
        finally:
            with self._lock:
                self._pos_vel_parking = False
        with self._lock:
            if self._phase != "PARKED_POS_VEL":
                raise StateError("not all enabled motors entered POS_VEL hold after motion")
        # The arrival phase already verified sustained stability; after parking only fresh feedback is needed, avoiding another stability wait.
        self._wait_for_pos_vel_hold_stable(
            stable_duration_s=0.0,
            after_monotonic=time.monotonic(),
        )

    def _wait_for_pos_vel_hold_stable(self, *, stable_duration_s=None, after_monotonic=None):
        """Confirm feedback stability after parking in POS_VEL; an extra post-park stability duration may be specified."""
        with self._lock:
            motion = dict(self._config["motion"])
            period = 1.0 / float(self._config["transport"]["loop_hz"])
        position_tolerance = float(motion["pos_vel_settle_position_tolerance_rad"])
        velocity_tolerance = float(motion["settle_velocity_tolerance_rad_s"])
        stable_duration = (
            float(motion["pos_vel_settle_stable_duration_s"])
            if stable_duration_s is None else float(stable_duration_s)
        )
        if not math.isfinite(stable_duration) or stable_duration < 0.0:
            raise ValueError("stable_duration_s must be finite and nonnegative")
        deadline = time.monotonic() + float(motion["settle_timeout_s"])
        stable_since = None
        stable_reference = None
        last_feedback_stamps = None
        latest_q = None
        latest_dq = None

        while time.monotonic() < deadline:
            with self._lock:
                if self._stop_kind in {"emergency", "fault", "disable", "close"}:
                    raise MotionError(f"POS_VEL hold stabilization interrupted by {self._stop_kind}")
                if self._fault:
                    raise MotorFaultError(f"POS_VEL hold stabilization interrupted by fault: {self._fault}")
            try:
                joints = self._feedback(require_fresh=True)
            except StateError:
                stable_since = None
                stable_reference = None
                last_feedback_stamps = None
                self._feedback_event.wait(min(period * 2.0, 0.02))
                self._feedback_event.clear()
                continue

            # _feedback() returns a view re-timestamped at read time;
            # use the underlying receive time so repeated reads are not miscounted as new stable feedback samples.
            feedback_stamps = np.asarray(
                joints.stamp_monotonic - np.asarray(joints.feedback_age_s, dtype=float),
                dtype=float,
            )
            if feedback_stamps.shape != (7,) or not np.all(np.isfinite(feedback_stamps)):
                raise MotorFaultError("invalid feedback timestamps during POS_VEL hold stabilization")
            if after_monotonic is not None and np.any(feedback_stamps <= after_monotonic):
                self._feedback_event.wait(min(period * 2.0, 0.02))
                self._feedback_event.clear()
                continue
            if last_feedback_stamps is not None and not np.any(
                feedback_stamps > last_feedback_stamps + 1e-6
            ):
                self._feedback_event.wait(min(period * 2.0, 0.02))
                self._feedback_event.clear()
                continue
            if last_feedback_stamps is None:
                last_feedback_stamps = feedback_stamps.copy()
            else:
                last_feedback_stamps = np.maximum(last_feedback_stamps, feedback_stamps)
            if any(joints.motor_errors):
                raise MotorFaultError(f"motor fault codes during POS_VEL hold stabilization: {joints.motor_errors}")
            if joints.motor_enabled and any(
                enabled is not None and not bool(enabled) for enabled in joints.motor_enabled
            ):
                raise MotorFaultError("a motor left the enabled state during POS_VEL hold stabilization")

            q = np.asarray(joints.positions, dtype=float)
            dq = np.asarray(joints.velocities, dtype=float)
            if q.shape != (7,) or dq.shape != (7,) or not np.all(np.isfinite(q)) or not np.all(np.isfinite(dq)):
                raise MotorFaultError("invalid joint feedback during POS_VEL hold stabilization")
            latest_q = q
            latest_dq = dq
            now = time.monotonic()
            if float(np.max(np.abs(dq))) > velocity_tolerance:
                stable_since = None
                stable_reference = None
            elif stable_reference is None:
                stable_since = now
                stable_reference = q.copy()
            elif float(np.max(np.abs(q - stable_reference))) > position_tolerance:
                stable_since = now
                stable_reference = q.copy()
            elif stable_since is not None and now - stable_since >= stable_duration:
                return

            self._feedback_event.wait(min(period * 2.0, 0.02))
            self._feedback_event.clear()

        if latest_q is None or latest_dq is None:
            raise MotionError("no fresh joint feedback during POS_VEL hold stabilization")
        worst_index = int(np.argmax(np.abs(latest_dq)))
        raise MotionError(
            "POS_VEL hold did not become stable within the configured timeout; "
            f"worst_joint=joint{worst_index + 1}, "
            f"dq={latest_dq[worst_index]:.6f} rad/s, q={latest_q[worst_index]:.6f} rad"
        )

    def _abort_active_motion(self, kind: str):
        with self._lock:
            self._zero_gravity_active = False
            handle = self._active_motion
            self._stop_kind = kind
            self._motion_abort.set()
            planning = self._planning_task
            if planning is not None:
                planning["cancel"].set()
            self._pending_plan = None
            self._task_version += 1
            self._task_state = TaskState.MODE_TRANSITION if kind in {"disable", "mode_transition"} else TaskState.CANCELLING
            if handle is not None:
                handle._cancel_requested.set()
                handle._resume.set()
                handle._paused.clear()
            if kind in {"emergency", "disable"}:
                try:
                    joints = self._feedback(require_fresh=True)
                    self._reference_q = np.asarray(joints.positions, dtype=float)
                except (StateError, MotorFaultError):
                    pass
                self._reference_dq = np.zeros(7, dtype=float)
                self._reference_ddq = np.zeros(7, dtype=float)
        timeout = max(1.0, float(self._config["safety"]["enable_feedback_wait_s"]))
        if handle is not None and handle._thread is not None:
            handle._thread.join(timeout=timeout)
            if handle._thread.is_alive():
                raise StateError("motion worker did not stop; motors remain enabled")
        if planning is not None and not planning["done"].wait(timeout=max(5.0, timeout)):
            raise StateError("planning worker did not stop; mode change refused")
        if handle is None:
            with self._lock:
                if self._stop_kind in {"mode_transition", "disable"}:
                    self._stop_kind = None
                    self._motion_abort.clear()

    @_serialize_task_transition
    def disable(self):
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before disable()")
            transport = self._transport
            self._send_paused = True
            self._disable_confirmed = False
            self._zero_gravity_active = False
        self._abort_active_motion("disable")
        selected = [mapping.name for mapping in self._motor_maps]
        with self._lock:
            self._task_state = TaskState.MODE_TRANSITION
            self._phase = "DISABLING"
            self._disabling_joints.update(selected)
        try:
            transport.disable_motors()
        except Exception as exc:
            transport.preserve_hold_intent(selected)
            with self._lock:
                self._disabling_joints.difference_update(selected)
                self._enabled_joints.update(selected)
                self._enabled = True
                self._send_paused = False
                self._phase = "FAULT_HOLD_ENABLED"
                if self._fault is None:
                    self._fault = f"explicit disable did not complete: {exc}"
                self._task_state = TaskState.FAULT
            raise CommunicationError(str(exc)) from exc
        with self._lock:
            # Keep the current mode's hold behavior until feedback confirms this intentional disable;
            # no further enable commands are sent here.
            self._send_paused = False
        try:
            self._wait_for_motor_state(selected, expected_enabled=False)
        except Exception as exc:
            transport.preserve_hold_intent(selected)
            with self._lock:
                self._disabling_joints.difference_update(selected)
                self._enabled_joints.update(selected)
                self._enabled = True
                self._send_paused = False
                self._phase = "FAULT_HOLD_ENABLED"
                if self._fault is None:
                    self._fault = f"explicit disable was not confirmed; preserving hold intent: {exc}"
                self._task_state = TaskState.FAULT
            raise CommunicationError(str(exc)) from exc
        transport.confirm_disabled(selected)
        with self._lock:
            self._disabling_joints.difference_update(selected)
            self._enabled = False
            self._enabled_since = None
            self._enabled_joints.clear()
            self._mode = transport.mode_summary()
            self._disable_confirmed = transport.explicitly_disabled
            self._send_paused = False
            self._stop_kind = None
            self._reference_dq = np.zeros(7, dtype=float)
            self._reference_ddq = np.zeros(7, dtype=float)
            self._feedforward_last_tau[:] = 0.0
            self._feedforward_last_tick = None
            self._phase = "CONNECTED_DISABLED"
            self._task_state = TaskState.FAULT if self._fault else TaskState.IDLE
        return self

    @_serialize_task_transition
    def disable_joint(self, joint_name: str):
        if joint_name not in {mapping.name for mapping in self._motor_maps}:
            raise StateError(f"unknown joint {joint_name}")
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before disable_joint()")
            transport = self._transport
            self._send_paused = True
            self._disable_confirmed = False
        self._abort_active_motion("disable")
        with self._lock:
            self._task_state = TaskState.MODE_TRANSITION
            self._disabling_joints.add(joint_name)
        try:
            transport.disable_motors([joint_name])
        except Exception as exc:
            transport.preserve_hold_intent([joint_name])
            with self._lock:
                self._disabling_joints.discard(joint_name)
                self._enabled_joints.add(joint_name)
                self._enabled = True
                self._send_paused = False
                self._phase = "FAULT_HOLD_ENABLED"
                if self._fault is None:
                    self._fault = f"explicit disable_joint({joint_name}) did not complete: {exc}"
                self._task_state = TaskState.FAULT
            raise CommunicationError(str(exc)) from exc
        with self._lock:
            self._send_paused = False
            self._phase = "DISABLING"
        try:
            self._wait_for_motor_state([joint_name], expected_enabled=False)
        except Exception as exc:
            transport.preserve_hold_intent([joint_name])
            with self._lock:
                self._disabling_joints.discard(joint_name)
                self._enabled_joints.add(joint_name)
                self._enabled = True
                self._send_paused = False
                self._phase = "FAULT_HOLD_ENABLED"
                if self._fault is None:
                    self._fault = f"disable_joint({joint_name}) was not confirmed; preserving hold intent: {exc}"
                self._task_state = TaskState.FAULT
            raise CommunicationError(str(exc)) from exc
        transport.confirm_disabled([joint_name])
        with self._lock:
            self._disabling_joints.discard(joint_name)
            self._enabled_joints.discard(joint_name)
            self._enabled = bool(self._enabled_joints)
            self._mode = transport.mode_summary()
            if not self._enabled:
                self._enabled_since = None
            self._disable_confirmed = transport.explicitly_disabled
            self._send_paused = False
            self._stop_kind = None
            self._reference_dq = np.zeros(7, dtype=float)
            self._reference_ddq = np.zeros(7, dtype=float)
            index = next(i for i, mapping in enumerate(self._motor_maps) if mapping.name == joint_name)
            self._feedforward_last_tau[index] = 0.0
            if self._fault and self._enabled:
                self._phase = "FAULT_HOLD_ENABLED"
            else:
                self._phase = "ENABLED_HOLD" if self._enabled else "CONNECTED_DISABLED"
            self._task_state = TaskState.FAULT if self._fault else TaskState.IDLE
        return self

    @_serialize_task_transition
    def close(self):
        with self._lock:
            if not self._connected or self._transport is None:
                disconnected = True
            else:
                disconnected = False
            if disconnected:
                handle = None
                planning = None
                loop = None
                feedforward_loop = None
                tx_loop = None
                watchdog_loop = None
                transport = None
                timeout = 0.0
            else:
                handle = self._active_motion
                planning = self._planning_task
                self._stop_kind = "close"
                self._task_version += 1
                self._task_state = TaskState.CANCELLING
                self._pending_plan = None
                if planning is not None:
                    planning["cancel"].set()
                self._motion_abort.set()
                loop = self._loop
                feedforward_loop = self._feedforward_loop
                tx_loop = self._tx_loop
                watchdog_loop = self._watchdog_loop
                transport = self._transport
                timeout = float(self._config["safety"]["enable_feedback_wait_s"])
        if disconnected:
            self._shutdown_planning_worker()
            return self
        # Cancel all active trajectories before stopping the refresh thread.
        # close() only releases host resources and does not send disable commands to the motors.
        if handle is not None and handle._thread is not None:
            handle._thread.join(timeout=max(0.0, timeout))
            if handle._thread.is_alive():
                raise StateError("motion worker did not stop; transport remains open")
        if planning is not None and not planning["done"].wait(timeout=max(5.0, timeout)):
            raise StateError("planning worker did not stop; transport remains open")
        # Stop the watchdog first, then command transmission, and finally status polling.
        # Releasing bus resources does not require disabling the motors.
        if watchdog_loop is not None and not watchdog_loop.stop(timeout):
            raise StateError("command TX watchdog worker did not stop; transport remains open")
        if feedforward_loop is not None and not feedforward_loop.stop(timeout):
            raise StateError("feedforward worker did not stop; transport remains open")
        if tx_loop is not None and not tx_loop.stop(timeout):
            raise StateError("command transmit worker did not stop; transport remains open")
        if loop is not None and not loop.stop(timeout):
            raise StateError("feedback worker did not stop; transport remains open")
        try:
            transport.close()
        finally:
            release_windows_timer_resolution(self._windows_timer_resolution_acquired)
            self._windows_timer_resolution_acquired = False
        with self._lock:
            self._connected = False
            self._enabled = False
            self._enabled_joints.clear()
            self._disabling_joints.clear()
            self._mode_transitioning_joints.clear()
            self._tx_suppressed_joints.clear()
            self._enabled_since = None
            self._send_paused = False
            self._stop_kind = None
            self._transport = None
            self._loop = None
            self._feedforward_loop = None
            self._tx_loop = None
            self._watchdog_loop = None
            self._mode = "UNKNOWN"
            self._phase = "DISCONNECTED"
            self._task_state = TaskState.IDLE
            self._planning_task = None
            self._pending_plan = None
        self._shutdown_planning_worker()
        return self

    def _require_enabled(self, *, allow_pos_vel=False):
        with self._lock:
            if not self._connected:
                raise StateError("connect() must be called first")
            if not self._enabled:
                raise StateError("enable() must be called before motion")
            if self._mode != "MIT" and not (allow_pos_vel and self._mode == "POS_VEL"):
                raise StateError("motion requires all motors in MIT mode; call enable() to take control from POS_VEL")
            if self._fault:
                raise MotorFaultError(f"motion blocked by latched fault: {self._fault}")

    def _require_all_joints_enabled(self):
        with self._lock:
            missing = [mapping.name for mapping in self._motor_maps if mapping.name not in self._enabled_joints]
        if missing:
            raise StateError(f"all seven joints must be enabled for motion; not enabled: {missing}")

    def _current_q(self):
        joints = self._feedback(require_fresh=True)
        if any(joints.motor_errors):
            raise MotorFaultError(f"motor fault codes: {joints.motor_errors}")
        q = np.asarray(joints.positions, dtype=float)
        if not np.all(np.isfinite(q)):
            raise MotorFaultError("non-finite joint position")
        limit_details = _format_joint_limit_violations(
            self._config,
            tuple(self._config["motors"]),
            q,
        )
        if limit_details:
            raise MotorFaultError(
                "measured joint position exceeded configured limits: "
                f"{limit_details}"
            )
        return q

    def _start_motion(
        self, planned, wait, *, phase="MOVING", joint_speed_rad_s=None,
        speed_scale=1.0, cartesian_motion=False, plan_identity=None,
        completion_check=None,
    ):
        expected_plan_identity = id(planned) if plan_identity is None else plan_identity

        def discard_own_pending_plan():
            with self._lock:
                pending = self._pending_plan
                if pending is not None and pending["plan_identity"] == expected_plan_identity:
                    self._pending_plan = None
                    if (
                        self._task_state != TaskState.FAULT
                        and self._active_motion is None
                        and self._planning_task is None
                    ):
                        self._task_state = TaskState.IDLE

        samples, sample_period, duration = planned
        sample_at = getattr(samples, "sample_at", None)
        if not callable(sample_at):
            discard_own_pending_plan()
            raise StateError("planned motion trajectory does not support time-based sampling")
        if getattr(samples, "repeats_forever", False) and wait:
            discard_own_pending_plan()
            raise StateError("repeat=True requires wait=False; control the MotionHandle explicitly")
        stop_period = sample_period
        if phase == "MOVING_POS_VEL":
            with self._lock:
                speed_scale = float(self._config["motion"]["pos_vel_trajectory_speed_scale"])
            # Slightly lower the host target speed to leave headroom for the drive's internal position loop to track the streaming target.
            samples = _ScaledMotionSamples(samples, speed_scale)
            sample_period /= speed_scale
            duration /= speed_scale
            sample_at = samples.sample_at
        start_sample = tuple(np.asarray(value, dtype=float) for value in sample_at(0.0))
        if any(
            value.shape != (7,) or not np.all(np.isfinite(value))
            for value in start_sample
        ):
            discard_own_pending_plan()
            raise PathPlanningError("planned trajectory start sample must contain finite seven-joint q/dq/ddq")
        try:
            current_joints = self._feedback(require_fresh=True)
        except Exception:
            discard_own_pending_plan()
            raise
        current_q = np.asarray(current_joints.positions, dtype=float)
        if any(current_joints.motor_errors):
            reason = f"motor faults appeared before motion start: {current_joints.motor_errors}"
            self._mark_fault(reason)
            raise MotorFaultError(reason)
        if len(current_joints.motor_enabled) != 7 or any(
            value is not True for value in current_joints.motor_enabled
        ):
            reason = "fresh feedback does not confirm all motors enabled before motion start"
            self._mark_fault(reason)
            raise MotorFaultError(reason)
        with self._lock:
            pending = self._pending_plan
            if pending is None or pending["plan_identity"] != expected_plan_identity:
                raise StateError("planned motion is stale, cancelled, or not owned by the active task")
            if pending["version"] != self._task_version:
                self._pending_plan = None
                if self._task_state != TaskState.FAULT:
                    self._task_state = TaskState.IDLE
                raise StateError("motion plan was invalidated by a state change")
            if pending["config_generation"] != self._config_generation:
                self._pending_plan = None
                if self._task_state != TaskState.FAULT:
                    self._task_state = TaskState.IDLE
                raise StateError("motion plan was invalidated by a configuration change")
            if self._active_motion is not None and not self._active_motion.done:
                self._pending_plan = None
                raise StateError("another motion is already active")
            if self._fault:
                self._pending_plan = None
                raise MotorFaultError(f"motion blocked by latched fault: {self._fault}")
            if not self._enabled or tuple(sorted(self._enabled_joints)) != pending["enabled_joints"]:
                self._pending_plan = None
                if self._task_state != TaskState.FAULT:
                    self._task_state = TaskState.IDLE
                raise StateError("enabled joints changed after planning; motion start refused")
            if self._mode != pending["mode"]:
                self._pending_plan = None
                if self._task_state != TaskState.FAULT:
                    self._task_state = TaskState.IDLE
                raise StateError("motor mode changed after planning; motion start refused")
            start_q_check = np.asarray(pending["start_q"], dtype=float)
            start_tolerance = float(self._config["motion"]["settle_position_tolerance_rad"])
            if (
                current_q.shape != (7,)
                or not np.all(np.isfinite(current_q))
                or float(np.max(np.abs(current_q - start_q_check))) > start_tolerance
            ):
                self._pending_plan = None
                if self._task_state != TaskState.FAULT:
                    self._task_state = TaskState.IDLE
                raise StateError("measured position changed after planning; motion start refused")
            if self._transport is None or self._transport.mode_summary() != pending["mode"]:
                self._pending_plan = None
                if self._task_state != TaskState.FAULT:
                    self._task_state = TaskState.IDLE
                raise StateError("motor mode feedback no longer matches the planned mode")
            configured_velocity_limits = np.asarray(
                [mapping.limits["velocity"] for mapping in self._motor_maps], dtype=float,
            )
            if cartesian_motion:
                # Cartesian speed is in m/s and must not be affected by the movej joint-speed setting.
                # Also ensure the converted joint dq is representable within the motor protocol.
                requested_velocity_limits = np.asarray([
                    float(mapping.protocol["dq_max"]) / float(mapping.gear_ratio)
                    for mapping in self._motor_maps
                ], dtype=float)
            else:
                requested_velocity_limits = configured_velocity_limits
            if not cartesian_motion and joint_speed_rad_s is not None:
                try:
                    requested_joint_speed = float(joint_speed_rad_s)
                except (TypeError, ValueError) as exc:
                    self._pending_plan = None
                    if self._task_state != TaskState.FAULT:
                        self._task_state = TaskState.IDLE
                    raise ValueError("joint_speed_rad_s must be a finite positive number") from exc
                if not np.isfinite(requested_joint_speed) or requested_joint_speed <= 0.0:
                    self._pending_plan = None
                    if self._task_state != TaskState.FAULT:
                        self._task_state = TaskState.IDLE
                    raise ValueError("joint_speed_rad_s must be a finite positive number")
                requested_velocity_limits = np.minimum(
                    configured_velocity_limits, requested_joint_speed,
                )
            self._motion_joint_speed_limits = requested_velocity_limits * float(speed_scale)
            # The previous motion may have ended within the arrival tolerance with a small measured tracking error.
            # The previous hold reference is the exact target, while the new trajectory starts from the latest measured position.
            # Reset the reference before the TX thread reads the new trajectory, avoiding a target jump in the first Cartesian sample.
            start_q, start_dq, start_ddq = start_sample
            self._reference_q = np.asarray(start_q, dtype=float).copy()
            self._reference_dq = np.asarray(start_dq, dtype=float).copy()
            self._reference_ddq = np.asarray(start_ddq, dtype=float).copy()
            handle = MotionHandle(self)
            handle.motion_id = pending["task_id"]
            handle.task_version = pending["version"]
            handle.duration_s = float(duration)
            handle.source_duration_s = getattr(samples, "source_duration_s", None)
            handle.playback_time_scale = getattr(samples, "time_scale", None)
            handle.playback_limit_diagnostics = getattr(samples, "limit_diagnostics", None)
            handle.local_speed_scale_min = getattr(samples, "local_speed_scale_min", None)
            handle.global_fallback_ratio = getattr(samples, "global_fallback_ratio", None)
            handle.repeat_period_s = getattr(samples, "repeat_period_s", None)
            handle.repeats_forever = bool(getattr(samples, "repeats_forever", False))
            handle.endpoint_ramp_s = getattr(
                samples, "actual_endpoint_ramp_s", getattr(samples, "endpoint_ramp_s", None),
            )
            handle.raw_sample_count = getattr(samples, "raw_sample_count", None)
            handle.hermite_knot_count = getattr(samples, "knot_count", None)
            handle.recording_quality = getattr(samples, "recording_quality", None)
            handle._trajectory_samples = samples
            handle._start_monotonic = time.monotonic()
            handle._trajectory_clock = _TrajectoryClock(handle._start_monotonic)
            handle._motion_phase = phase
            handle._completion_check = completion_check
            self._active_motion = handle
            self._pending_plan = None
            self._zero_gravity_active = False
            self._stop_kind = None
            self._motion_abort.clear()
            self._phase = phase
            self._task_state = TaskState.EXECUTING
            self._send_paused = False
            if phase == "MOVING_POS_VEL":
                # After trajectory start, allow the motion watchdog a short time to receive the first POS_VEL streaming command.
                self._pos_vel_tx_last_success = time.monotonic()
            worker = threading.Thread(
                target=self._run_motion, args=(handle, samples, sample_period, stop_period),
                name="arm7aix-motion", daemon=True,
            )
            handle._thread = worker
            worker.start()
        if wait:
            handle.wait()
            return self
        return handle

    def _set_reference(self, q, dq, ddq=None):
        with self._lock:
            lower = np.asarray([m["limits"]["q_min"] for m in self._config["motors"].values()])
            upper = np.asarray([m["limits"]["q_max"] for m in self._config["motors"].values()])
            self._reference_q = np.clip(np.asarray(q, dtype=float), lower, upper)
            self._reference_dq = np.asarray(dq, dtype=float)
            self._reference_ddq = np.zeros(7, dtype=float) if ddq is None else np.asarray(ddq, dtype=float)

    def _hold_measured_position(self, *, use_last_feedback_if_stale: bool = False):
        """Lock the hold target to the feedback position; emergency stop may use the latest cached feedback."""
        try:
            joints = self._feedback(require_fresh=True)
            q = np.asarray(joints.positions, dtype=float)
            if q.shape != (7,) or not np.all(np.isfinite(q)):
                raise StateError("joint feedback is not finite")
        except StateError:
            with self._lock:
                cached = self._last_joints
                cached_q = (
                    np.asarray(cached.positions, dtype=float)
                    if cached is not None else np.empty(0, dtype=float)
                )
                if (
                    use_last_feedback_if_stale
                    and cached_q.shape == (7,)
                    and np.all(np.isfinite(cached_q))
                ):
                    q = cached_q.copy()
                else:
                    q = self._reference_q.copy()
        with self._command_send_lock:
            with self._lock:
                lower = np.asarray([item.limits["q_min"] for item in self._motor_maps])
                upper = np.asarray([item.limits["q_max"] for item in self._motor_maps])
                self._reference_q = np.clip(q, lower, upper)
                self._reference_dq = np.zeros(7, dtype=float)
                self._reference_ddq = np.zeros(7, dtype=float)
                if self._fault:
                    self._phase = "FAULT_HOLD_ENABLED"
                elif self._mode == "POS_VEL":
                    self._phase = "MOVING_POS_VEL"
                else:
                    self._phase = "ENABLED_HOLD"

    def _run_motion(self, handle: MotionHandle, samples, sample_period, stop_period):
        error = None
        cancelled = False
        stopped_during_settle = False
        repeats_forever = bool(getattr(samples, "repeats_forever", False))
        repeat_period = handle.repeat_period_s
        motion_phase = getattr(
            handle,
            "_motion_phase",
            "MOVING_POS_VEL" if self._phase == "MOVING_POS_VEL" else "MOVING",
        )
        try:
            trajectory_clock = handle._trajectory_clock
            while True:
                with self._lock:
                    stop_kind = self._stop_kind
                    fault = self._fault
                if handle._cancel_requested.is_set() or stop_kind == "cancel":
                    if not handle._cancel_hold_sent:
                        self._hold_measured_position()
                        self._mit_transmit_tick()
                    handle.cancelled = True
                    cancelled = True
                    break
                if stop_kind in {"disable", "mode_transition"}:
                    self._hold_measured_position()
                    handle.cancelled = True
                    cancelled = True
                    break
                if stop_kind == "stop_settling":
                    self._hold_measured_position()
                    stopped_during_settle = True
                    break
                if stop_kind in {"emergency", "fault", "disable", "close"}:
                    error = MotionError(f"motion interrupted by {stop_kind}")
                    break
                if fault:
                    error = MotorFaultError(f"motion interrupted by fault: {fault}")
                    break

                if repeats_forever:
                    if repeat_period is None or not math.isfinite(repeat_period) or repeat_period <= 0.0:
                        raise MotionError("periodic motion is missing a valid cycle duration")
                    elapsed = trajectory_clock.elapsed(time.monotonic())
                    cycle_counter = getattr(samples, "completed_cycles_at", None)
                    completed = (
                        int(cycle_counter(elapsed))
                        if callable(cycle_counter)
                        else int(elapsed / repeat_period)
                    )
                    handle._update_completed_cycles(completed)
                    with handle._cycle_condition:
                        stop_cycle = handle._stop_after_cycle_target
                    stop_request = getattr(samples, "request_stop_after_cycle", None)
                    supports_stop_ramp = callable(stop_request) and bool(
                        getattr(samples, "supports_stop_after_cycle", True)
                    )
                    if stop_cycle is not None and supports_stop_ramp:
                        source_period = float(
                            getattr(samples, "source_duration_s", repeat_period)
                        )
                        time_scale = float(getattr(samples, "time_scale", 1.0))
                        if elapsed * time_scale >= stop_cycle * source_period:
                            stop_cycle += 1
                        handle.duration_s = float(stop_request(stop_cycle))
                        with handle._cycle_condition:
                            handle._stop_after_cycle_target = None
                            handle._stop_after_cycle_scheduled = True
                    elif stop_cycle is not None and completed >= stop_cycle:
                        final_q, final_dq, final_ddq = samples.sample_at(
                            stop_cycle * repeat_period,
                        )
                        with self._lock:
                            if (
                                self._active_motion is not handle
                                or handle._cancel_requested.is_set()
                                or self._stop_kind is not None
                                or self._fault is not None
                            ):
                                continue
                            handle._trajectory_samples = None
                            handle.duration_s = stop_cycle * repeat_period
                            self._reference_q = np.asarray(final_q, dtype=float).copy()
                            self._reference_dq = np.asarray(final_dq, dtype=float).copy()
                            self._reference_ddq = np.asarray(final_ddq, dtype=float).copy()
                        break

                if handle._pause_requested.is_set():
                    pause_time = time.monotonic()
                    pause_state = trajectory_clock.state(pause_time)
                    if pause_state == "running":
                        trajectory_clock.request_pause(
                            handle._pause_transition_duration_s,
                            pause_time,
                        )
                    if not trajectory_clock.sample(time.monotonic())[3]:
                        self._motion_abort.wait(min(max(sample_period, 1e-4), 0.02))
                        self._motion_abort.clear()
                        continue

                    elapsed = trajectory_clock.elapsed(time.monotonic())
                    self._hold_measured_position()
                    with self._lock:
                        if self._active_motion is handle:
                            self._phase = "PAUSED_POS_VEL" if motion_phase == "MOVING_POS_VEL" else "PAUSED"
                            self._task_state = TaskState.PAUSED
                            handle._paused_elapsed_s = elapsed
                            handle._paused.set()
                            self._motion_abort.clear()
                    while handle._paused.is_set():
                        if handle._cancel_requested.wait(0.02):
                            break
                        with self._lock:
                            if self._fault or self._stop_kind in {"emergency", "fault", "disable", "close"}:
                                break
                        if handle._resume.is_set():
                            handle._resume.clear()
                            handle._pause_requested.clear()
                            handle._paused.clear()
                            trajectory_clock.request_resume(
                                handle._pause_transition_duration_s,
                                time.monotonic(),
                            )
                            with self._lock:
                                if self._active_motion is handle and self._fault is None:
                                    self._reference_q = np.asarray(samples.sample_at(elapsed)[0], dtype=float)
                                    self._reference_dq = np.zeros(7, dtype=float)
                                    self._reference_ddq = np.zeros(7, dtype=float)
                                    self._phase = motion_phase
                                    self._task_state = TaskState.EXECUTING
                                    self._motion_abort.clear()
                            break
                    if handle._cancel_requested.is_set():
                        continue
                    if handle._paused.is_set():
                        continue
                    continue

                remaining = float(handle.duration_s or 0.0) - trajectory_clock.elapsed(
                    time.monotonic(),
                )
                if remaining <= 0.0:
                    with self._lock:
                        interrupted = (
                            handle._pause_requested.is_set()
                            or handle._cancel_requested.is_set()
                            or self._stop_kind is not None
                            or self._fault is not None
                        )
                    if interrupted:
                        # Let the next iteration handle pause, cancellation, or faults uniformly, so the terminal sample does not overwrite the stop-hold target.
                        continue
                    final_q, final_dq, final_ddq = samples.sample_at(handle.duration_s)
                    with self._lock:
                        interrupted = (
                            self._active_motion is not handle
                            or handle._pause_requested.is_set()
                            or handle._cancel_requested.is_set()
                            or self._stop_kind is not None
                            or self._fault is not None
                        )
                        if not interrupted:
                            handle._trajectory_samples = None
                            self._reference_q = np.asarray(final_q, dtype=float).copy()
                            self._reference_dq = np.asarray(final_dq, dtype=float).copy()
                            self._reference_ddq = np.asarray(final_ddq, dtype=float).copy()
                    if interrupted:
                        continue
                    break
                self._motion_abort.wait(min(max(sample_period, 1e-4), remaining))
                self._motion_abort.clear()

            if error is None and not cancelled and not stopped_during_settle:
                with self._lock:
                    if handle._pause_requested.is_set():
                        self._stop_kind = "stop_settling"
                    pos_vel_motion = motion_phase == "MOVING_POS_VEL"
                    if pos_vel_motion:
                        tracking_floor = np.asarray(
                            self._config["motion"]["pos_vel_tracking_min_speed_rad_s"], dtype=float,
                        )
                        velocity_limits = self._motion_joint_speed_limits.copy()
                        self._reference_dq = np.minimum(tracking_floor, velocity_limits)
                        self._reference_ddq = np.zeros(7, dtype=float)
                    self._task_state = TaskState.SETTLING
                    settle_target = self._reference_q.copy()
                settled = self._wait_for_settlement(settle_target, handle)
                stopped_during_settle = not settled
                if pos_vel_motion:
                    self._park_after_pos_vel_motion()
            if handle._completion_check is not None:
                if error is not None or cancelled or stopped_during_settle:
                    handle.target_pose_reached = False
                    handle.target_pose_error = "motion was stopped, cancelled, or interrupted; TCP arrival at the target pose was not confirmed"
                else:
                    reached, diagnostic = handle._completion_check()
                    handle.target_pose_reached = bool(reached)
                    handle.target_pose_error = None if reached else str(diagnostic)
                    if reached:
                        self._logger.info("[MoveP target reached] %s", diagnostic)
                    else:
                        self._logger.error("[MoveP target not reached] %s", diagnostic)
        except Exception as exc:
            error = exc
            with self._lock:
                closing = self._stop_kind == "close"
            if isinstance(exc, MotionError) and not closing and not handle.cancelled:
                raw = None
                try:
                    feedback = self._feedback(require_fresh=True)
                    raw = [
                        {"position": float(position), "age_s": float(age)}
                        for position, age in zip(feedback.positions, feedback.feedback_age_s)
                    ]
                except StateError:
                    pass
                self._mark_fault(f"motion failed: {exc}", raw)
            elif not closing and not handle.cancelled:
                self._mark_fault(f"motion worker failed: {exc}")
        finally:
            with self._lock:
                if self._active_motion is handle:
                    self._active_motion = None
                handle._trajectory_samples = None
                handle._paused.clear()
                handle._resume.clear()
                self._motion_joint_speed_limits = np.asarray(
                    [mapping.limits["velocity"] for mapping in self._motor_maps], dtype=float,
                )
                if self._enabled and self._fault is None:
                    mode = self._transport.mode_summary() if self._transport is not None else self._mode
                    self._phase = "PARKED_POS_VEL" if mode == "POS_VEL" else "ENABLED_HOLD"
                    self._task_state = TaskState.IDLE
                if self._stop_kind in {"stop_settling", "cancel", "mode_transition", "disable"}:
                    self._stop_kind = None
                self._motion_abort.clear()
            handle._finish(error)

    def _wait_for_settlement(self, target_q, handle=None):
        with self._lock:
            motion = dict(self._config["motion"])
            period = 1.0 / float(self._config["transport"]["loop_hz"])
            pos_vel_motion = self._phase == "MOVING_POS_VEL"
        position_tolerance = float(
            motion["pos_vel_settle_position_tolerance_rad"]
            if pos_vel_motion else motion["settle_position_tolerance_rad"]
        )
        target = np.asarray(target_q, dtype=float)
        deadline = time.monotonic() + float(motion["settle_timeout_s"])
        progress_deadline = time.monotonic() + float(motion["settle_stall_timeout_s"])
        progress_reference = None
        stable_cycles = 0
        settled_since = None
        stable_duration = float(motion["pos_vel_settle_stable_duration_s"]) if pos_vel_motion else 0.0
        last_feedback_stamps = None
        while time.monotonic() < deadline:
            with self._lock:
                stop_kind = self._stop_kind
                stop_settling = stop_kind == "stop_settling"
                cancelled = handle is not None and handle._cancel_requested.is_set()
            if stop_settling or cancelled:
                self._hold_measured_position()
                if cancelled and handle is not None:
                    handle.cancelled = True
                return False
            if stop_kind in {"emergency", "fault", "disable", "close"}:
                raise MotionError(f"settle interrupted by {stop_kind}")
            try:
                joints = self._feedback(require_fresh=True)
            except StateError:
                if pos_vel_motion:
                    stable_cycles = 0
                    settled_since = None
                    last_feedback_stamps = None
                self._feedback_event.wait(min(period * 2.0, 0.02))
                self._feedback_event.clear()
                continue
            if pos_vel_motion:
                feedback_stamps = np.asarray(
                    joints.stamp_monotonic - np.asarray(joints.feedback_age_s, dtype=float),
                    dtype=float,
                )
                if feedback_stamps.shape != (7,) or not np.all(np.isfinite(feedback_stamps)):
                    raise MotorFaultError("invalid feedback timestamps during POS_VEL settlement")
                if last_feedback_stamps is not None and not np.any(
                    feedback_stamps > last_feedback_stamps + 1e-6
                ):
                    self._feedback_event.wait(min(period * 2.0, 0.02))
                    self._feedback_event.clear()
                    continue
                if last_feedback_stamps is None:
                    last_feedback_stamps = feedback_stamps.copy()
                else:
                    last_feedback_stamps = np.maximum(last_feedback_stamps, feedback_stamps)
            q = np.asarray(joints.positions, dtype=float)
            dq = np.asarray(joints.velocities, dtype=float)
            error = np.abs(target - q)
            metric = float(np.linalg.norm(error))
            progress_step = float(motion["settle_min_progress_rad"])
            now = time.monotonic()
            if progress_reference is None:
                progress_reference = metric
                progress_deadline = now + float(motion["settle_stall_timeout_s"])
            elif metric <= progress_reference - progress_step:
                # Compare against the previous progress event so slow but steady error improvement can accumulate across feedback samples.
                progress_reference = metric
                progress_deadline = now + float(motion["settle_stall_timeout_s"])
            settled = (
                float(np.max(error)) <= position_tolerance
                and float(np.max(np.abs(dq))) <= float(motion["settle_velocity_tolerance_rad_s"])
            )
            if settled:
                stable_cycles += 1
                if settled_since is None:
                    settled_since = now
            else:
                stable_cycles = 0
                settled_since = None
            if (
                stable_cycles >= int(motion["settle_stable_cycles"])
                and settled_since is not None
                and now - settled_since >= stable_duration
            ):
                return True
            if time.monotonic() >= progress_deadline:
                worst_index = int(np.argmax(error))
                worst_name = joints.names[worst_index]
                worst_mapping = next(
                    mapping for mapping in self._motor_maps if mapping.name == worst_name
                )
                with self._lock:
                    ff_terms = {
                        name: self._last_feedforward_terms[name][worst_index]
                        for name in ("gravity", "inertia", "coriolis", "friction", "sent")
                    }
                per_joint = "; ".join(
                    f"{name}:err={error[i]:.6f},dq={dq[i]:.6f},age={joints.feedback_age_s[i]:.3f}s"
                    for i, name in enumerate(joints.names)
                )
                raise MotionError(
                    "motion stalled before settling; "
                    f"worst_joint={worst_name}, error={error[worst_index]:.6f} rad, "
                    f"q={q[worst_index]:.6f}, target={target[worst_index]:.6f}, "
                    f"dq={dq[worst_index]:.6f} rad/s, tau={joints.torques[worst_index]:.3f} N.m, "
                    f"kp={worst_mapping.gains['kp']}, kd={worst_mapping.gains['kd']}, "
                    f"tau_ff[g={ff_terms['gravity']:.3f},i={ff_terms['inertia']:.3f},"
                    f"c={ff_terms['coriolis']:.3f},fr={ff_terms['friction']:.3f},"
                    f"sent={ff_terms['sent']:.3f}] N.m, "
                    f"joint_errors=[{per_joint}]"
                )
            self._feedback_event.wait(min(period * 2.0, 0.02))
            self._feedback_event.clear()
        raise MotionError("motion did not reach the configured joint position/velocity tolerance before timeout")

    def _controlled_stop_duration(self, handle, elapsed):
        """Calculate smooth-stop duration from current trajectory velocity and remaining acceleration capability."""
        samples = handle._trajectory_samples
        if samples is None:
            return 1.0
        try:
            _, velocity, acceleration = samples.sample_at(float(elapsed))
            velocity = np.asarray(velocity, dtype=float)
            acceleration = np.asarray(acceleration, dtype=float)
        except Exception as exc:
            self._logger.warning("could not estimate controlled-stop duration: %s", exc)
            return 1.0
        if velocity.shape != (7,) or acceleration.shape != (7,):
            return 1.0
        if not np.all(np.isfinite(velocity)) or not np.all(np.isfinite(acceleration)):
            return 1.0

        with self._lock:
            acceleration_limits = np.asarray(
                [mapping.limits["acceleration"] for mapping in self._motor_maps],
                dtype=float,
            )
        available_acceleration = np.maximum(
            acceleration_limits - np.abs(acceleration),
            0.25 * acceleration_limits,
        )
        duration = 4.375 * float(np.max(np.abs(velocity) / available_acceleration))
        return max(0.75, duration)

    def _decelerate_to_hold(self, period):
        with self._lock:
            q = self._reference_q.copy()
            dq = self._reference_dq.copy()
            accelerations = np.asarray(
                [m["limits"]["acceleration"] for m in self._config["motors"].values()],
                dtype=float,
            )
            jerks = np.asarray([m["limits"]["jerk"] for m in self._config["motors"].values()], dtype=float)
            lower = np.asarray([m["limits"]["q_min"] for m in self._config["motors"].values()])
            upper = np.asarray([m["limits"]["q_max"] for m in self._config["motors"].values()])
        deceleration = np.zeros(7, dtype=float)
        while np.any(np.abs(dq) > 1e-4):
            with self._lock:
                if self._stop_kind != "controlled" or self._fault is not None:
                    return
            target_deceleration = np.minimum(accelerations, np.sqrt(2.0 * jerks * np.abs(dq)))
            delta_deceleration = np.clip(target_deceleration - deceleration, -jerks * period, jerks * period)
            deceleration = np.maximum(0.0, deceleration + delta_deceleration)
            next_dq = np.sign(dq) * np.maximum(np.abs(dq) - deceleration * period, 0.0)
            next_q = q + 0.5 * (dq + next_dq) * period
            crossed_limit = (next_q < lower) | (next_q > upper)
            q = np.clip(next_q, lower, upper)
            next_dq[crossed_limit] = 0.0
            ddq = -np.sign(dq) * deceleration
            ddq[crossed_limit] = 0.0
            dq = next_dq
            self._set_reference(q, dq, ddq)
            time.sleep(period)
        self._set_reference(q, np.zeros(7), np.zeros(7))

    def _isolated_planning_request(self, planner, args, kwargs):
        """Build an isolated-process request for Cartesian planning without changing planner inputs or outputs."""
        owner = getattr(planner, "__self__", None)
        method_name = getattr(planner, "__name__", None)
        if owner is self._planner and method_name:
            request = {
                "operation": "planner_method",
                "method": method_name,
                "args": args,
                "kwargs": kwargs,
            }
            try:
                pickle.dumps((args, kwargs), protocol=pickle.HIGHEST_PROTOCOL)
            except Exception as exc:
                raise PathPlanningError(
                    "planning input cannot be passed to the isolated planning process; "
                    f"use serializable trajectories and parameters: {exc}"
                ) from exc
            return request

        if owner is self and method_name == "_compile_motion_program" and len(args) >= 2:
            request = {
                "operation": "compile_motion_program",
                "args": args,
                "kwargs": kwargs,
            }
            try:
                pickle.dumps((args, kwargs), protocol=pickle.HIGHEST_PROTOCOL)
            except Exception as exc:
                raise PathPlanningError(
                    "MotionProgram cannot be passed to the isolated planning process; "
                    f"check whether the command parameters are serializable: {exc}"
                ) from exc
            return request
        return None

    def _new_planning_response_path(self):
        response_fd, response_name = tempfile.mkstemp(
            prefix="arm7aix-planning-",
            suffix=".pickle",
        )
        os.close(response_fd)
        response_path = Path(response_name)
        response_path.unlink(missing_ok=True)
        return response_path

    def _send_planning_worker_message(self, process, message):
        payload = pickle.dumps(message, protocol=pickle.HIGHEST_PROTOCOL)
        with self._planning_worker_lock:
            if process is not self._planning_worker_process or process.poll() is not None:
                raise PathPlanningError("planning process has exited")
            if process.stdin is None:
                raise PathPlanningError("planning process control channel is unavailable")
            process.stdin.write(struct.pack("!Q", len(payload)))
            process.stdin.write(payload)
            process.stdin.flush()

    def _planning_worker_response(self, response_path):
        permission_deadline = time.monotonic() + 1.0
        try:
            while True:
                try:
                    return pickle.loads(response_path.read_bytes())
                except PermissionError as exc:
                    if time.monotonic() >= permission_deadline:
                        raise PathPlanningError(
                            f"unable to read planning process result: {exc}"
                        ) from exc
                    time.sleep(0.01)
        except (OSError, pickle.PickleError, EOFError) as exc:
            raise PathPlanningError(f"unable to read planning process result: {exc}") from exc

    def _dispose_planning_worker(self, process, *, terminate):
        with self._planning_worker_lock:
            if process is not self._planning_worker_process:
                return
            if terminate and process.poll() is None:
                try:
                    process.terminate()
                except OSError:
                    pass
                try:
                    process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    try:
                        process.kill()
                    except OSError:
                        pass
                    try:
                        process.wait(timeout=1.0)
                    except subprocess.TimeoutExpired:
                        pass
            if process.stdin is not None:
                try:
                    process.stdin.close()
                except OSError:
                    pass
            worker_log = self._planning_worker_log
            self._planning_worker_process = None
            self._planning_worker_log = None
            self._planning_worker_config_version = None
            if worker_log is not None:
                try:
                    worker_log.close()
                except OSError:
                    pass

    def _ensure_planning_worker(self, config_snapshot, config_version):
        package_name = type(self).__module__.split(".", 1)[0]
        package_module = sys.modules.get(package_name)
        package_file = getattr(package_module, "__file__", None)
        if package_file is None:
            import_root = Path(__file__).resolve().parents[2]
        else:
            package_file = Path(package_file).resolve()
            if package_file.name in {"__init__.py", "__init__.pyc"}:
                import_root = package_file.parent.parent
            else:
                import_root = package_file.parent
        config_version = int(config_version)
        with self._planning_worker_lock:
            process = self._planning_worker_process
            if process is not None and process.poll() is None:
                if self._planning_worker_config_version == config_version:
                    return process
                response_path = self._new_planning_response_path()
                try:
                    self._send_planning_worker_message(
                        process,
                        {
                            "kind": "update_config",
                            "config": config_snapshot,
                            "config_version": config_version,
                            "root": str(self._root),
                            "response_path": str(response_path),
                        },
                    )
                    deadline = time.monotonic() + 60.0
                    while not response_path.is_file():
                        if process.poll() is not None:
                            raise PathPlanningError(
                                "planning process exited while updating configuration, "
                                f"exit code={process.returncode}"
                            )
                        if time.monotonic() >= deadline:
                            raise PathPlanningError("planning process timed out updating configuration")
                        time.sleep(0.01)
                    response = self._planning_worker_response(response_path)
                    if not response.get("ok"):
                        raise PathPlanningError(
                            response.get("error_message", "planning process failed to update configuration")
                        )
                    self._planning_worker_config_version = config_version
                    return process
                except Exception:
                    self._dispose_planning_worker(process, terminate=True)
                    raise
                finally:
                    response_path.unlink(missing_ok=True)
                    response_path.with_suffix(response_path.suffix + ".tmp").unlink(
                        missing_ok=True
                    )
            if process is not None:
                self._dispose_planning_worker(process, terminate=False)

            environment = os.environ.copy()
            existing_pythonpath = environment.get("PYTHONPATH")
            environment["PYTHONPATH"] = os.pathsep.join(
                value for value in (str(import_root), existing_pythonpath) if value
            )
            worker_log = tempfile.TemporaryFile()
            creation_flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            process = subprocess.Popen(
                [
                    sys.executable,
                    "-c",
                    f"from {package_name}.motion.planning_worker import main; "
                    "raise SystemExit(main())",
                ],
                cwd=str(Path.cwd()),
                env=environment,
                stdin=subprocess.PIPE,
                stdout=worker_log,
                stderr=worker_log,
                bufsize=-1,
                creationflags=creation_flags,
            )
            self._planning_worker_process = process
            self._planning_worker_log = worker_log
            response_path = self._new_planning_response_path()
            try:
                self._send_planning_worker_message(
                    process,
                    {
                        "kind": "initialize",
                        "config": config_snapshot,
                        "config_version": config_version,
                        "root": str(self._root),
                        "response_path": str(response_path),
                    },
                )
                deadline = time.monotonic() + 60.0
                while not response_path.is_file():
                    if process.poll() is not None:
                        raise PathPlanningError(
                            f"planning process initialization failed, exit code={process.returncode}"
                        )
                    if time.monotonic() >= deadline:
                        raise PathPlanningError("planning process initialization timed out")
                    time.sleep(0.01)
                response = self._planning_worker_response(response_path)
                if not response.get("ok"):
                    raise PathPlanningError(
                        response.get("error_message", "planning process initialization failed")
                    )
                self._planning_worker_config_version = config_version
                return process
            except Exception:
                self._dispose_planning_worker(process, terminate=True)
                raise
            finally:
                response_path.unlink(missing_ok=True)
                response_path.with_suffix(response_path.suffix + ".tmp").unlink(
                    missing_ok=True
                )

    def _shutdown_planning_worker(self):
        with self._planning_worker_lock:
            process = self._planning_worker_process
            if process is None:
                return
            response_path = self._new_planning_response_path()
            try:
                if process.poll() is None:
                    self._send_planning_worker_message(
                        process,
                        {
                            "kind": "shutdown",
                            "response_path": str(response_path),
                        },
                    )
                    deadline = time.monotonic() + 5.0
                    while process.poll() is None and time.monotonic() < deadline:
                        if response_path.is_file():
                            break
                        time.sleep(0.01)
                    if process.poll() is None and not response_path.is_file():
                        self._dispose_planning_worker(process, terminate=True)
                        return
                    if process.poll() is None:
                        try:
                            process.wait(timeout=1.0)
                        except subprocess.TimeoutExpired:
                            self._dispose_planning_worker(process, terminate=True)
                            return
            except (OSError, PathPlanningError):
                self._dispose_planning_worker(process, terminate=True)
                return
            finally:
                response_path.unlink(missing_ok=True)
                response_path.with_suffix(response_path.suffix + ".tmp").unlink(
                    missing_ok=True
                )
            self._dispose_planning_worker(process, terminate=False)

    def _run_isolated_planning(self, request, task):
        """Submit a pure computation task to the persistent planning process and retain state validation in the main process."""
        if task["cancel"].is_set():
            raise PathPlanningError("motion planning cancelled")
        response_path = self._new_planning_response_path()
        process = None
        cancel_sent_at = None
        try:
            process = self._ensure_planning_worker(
                task["config_snapshot"],
                task["config_generation"],
            )
            task["planning_process"] = process
            self._send_planning_worker_message(
                process,
                {
                    "kind": "plan",
                    "task_id": task["task_id"],
                    "request": request,
                    "config_version": task["config_generation"],
                    "response_path": str(response_path),
                },
            )

            while not response_path.is_file():
                if process.poll() is not None:
                    raise PathPlanningError(
                        f"planning process exited unexpectedly, exit code={process.returncode}"
                    )
                if task["cancel"].is_set() and cancel_sent_at is None:
                    cancel_sent_at = time.monotonic()
                    self._send_planning_worker_message(
                        process,
                        {"kind": "cancel", "task_id": task["task_id"]},
                    )
                if (
                    cancel_sent_at is not None
                    and time.monotonic() - cancel_sent_at >= 4.0
                ):
                    self._dispose_planning_worker(process, terminate=True)
                    raise PathPlanningError("motion planning cancelled")
                time.sleep(0.01)

            if task["cancel"].is_set():
                raise PathPlanningError("motion planning cancelled")
            response = self._planning_worker_response(response_path)
            if not response.get("ok"):
                error_type = response.get("error_type", "PlanningError")
                error_message = response.get("error_message", "planning process returned an error")
                if error_type in {"PathPlanningError", "SerializationError"}:
                    raise PathPlanningError(error_message)
                raise RuntimeError(f"{error_type}: {error_message}")
            return response["result"]
        finally:
            task.pop("planning_process", None)
            response_path.unlink(missing_ok=True)
            response_path.with_suffix(response_path.suffix + ".tmp").unlink(
                missing_ok=True
            )
            if process is not None and process.poll() is not None:
                self._dispose_planning_worker(process, terminate=False)
    def _active_motion_mode(self):
        """Return the current unified control mode of all seven axes; reject general motion APIs in mixed mode."""
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before motion")
            mode = self._transport.mode_summary()
        if mode not in {"MIT", "POS_VEL"}:
            raise StateError(
                "movej() requires all seven axes in the same control mode; "
                "dedicated MIT replay requires enable(mode='MIT') first; use the POS_VEL interfaces for normal motion"
            )
        return mode

    def movej(
        self, target, *, joint_speed_rad_s=None, speed_scale=1.0,
        repeat=False, wait=True,
    ):
        """Compatibility entry point for MIT recorded/taught replay; use movej_pos_vel() for normal motion."""
        mode = self._active_motion_mode()
        if mode != "MIT":
            raise StateError(
                "movej() is only for MIT recorded/taught replay; use movej_pos_vel() for POS_VEL joint motion"
            )
        self._require_enabled()
        self._require_all_joints_enabled()
        current = self._current_q()
        planned = self._plan_motion(
            "movej", self._planner.movej, current, target,
            joint_speed_rad_s=joint_speed_rad_s, speed_scale=speed_scale,
            repeat=repeat,
        )
        return self._start_motion(
            planned, wait, joint_speed_rad_s=joint_speed_rad_s,
            speed_scale=speed_scale,
        )

    def program(self) -> MotionProgram:
        """Create a POS_VEL composite motion; call prepare() to plan and precheck it once."""
        return MotionProgram(self)

    def replay_joint_trajectory(
        self,
        times_s,
        waypoints,
        *,
        speed_scale=1.0,
        feedback_timestamps_s=None,
        record_hz=100.0,
        knot_hz=30.0,
        smoothing_window=31,
        smoothing_polyorder=3,
        smoothing_passes=1,
        check_self_collision=False,
        wait=True,
    ):
        """Intended only for MIT recorded trajectory replay.

        The planner first smooths position samples, then builds a C2 cubic spline with uniform knots and computes position,
        velocity, and acceleration from the same curve. The start-stop time law smoothly brings both trajectory ends to zero velocity. If velocity, acceleration, or jerk exceeds a limit,
        the planner stretches time uniformly based on whole-segment peaks while checking joint position, velocity, acceleration, and jerk constraints.
        Optional per-axis feedback timestamps reject stale, duplicate, or untrusted source data. For trajectories recorded by physical drag,
        self-collision checking is disabled by default.
        """
        mode = self._active_motion_mode()
        if mode != "MIT":
            raise StateError(
                "replay_joint_trajectory() is only for MIT recorded trajectory replay; "
                "use teach_waypoints.py for POS_VEL waypoint replay"
            )
        self._require_enabled()
        self._require_all_joints_enabled()
        current = self._current_q()
        planned = self._plan_motion(
            "replay_joint_trajectory",
            self._planner.replay_joint_trajectory,
            current,
            times_s,
            waypoints,
            speed_scale=speed_scale,
            feedback_timestamps_s=feedback_timestamps_s,
            record_hz=record_hz,
            knot_hz=knot_hz,
            smoothing_window=smoothing_window,
            smoothing_polyorder=smoothing_polyorder,
            smoothing_passes=smoothing_passes,
            check_self_collision=check_self_collision,
        )
        return self._start_motion(planned, wait)

    def execute_sampled_joint_trajectory(
        self,
        sampler,
        duration_s,
        *,
        endpoint_ramp_s=0.0,
        repeat_period_s=None,
        speed_scale=1.0,
        auto_scale=True,
        wait=True,
    ):
        """Execute a time-sampled joint trajectory in POS_VEL mode; planning runs in an isolated process.

        ``sampler(t)`` returns seven-axis ``(q, dq, ddq, jerk)`` in rad,
        rad/s, rad/s², and rad/s³ respectively. The sampler must be serializable; top-level named module functions are
        wrapped automatically, and parameterized functions can be wrapped with ``SerializableJointSampler``. Lambda,
        closures, and script-local callables are rejected before motion starts. During execution, the
        control TX thread still samples at actual transmission time, so sampling functions should be deterministic, lightweight, and non-blocking.

        When ``repeat_period_s`` is provided, only one period and the start-stop ramps are checked; the robot must
        already be enabled, and the current position must match the sampled trajectory's starting point.
        """
        try:
            sampler = make_serializable_joint_sampler(sampler)
            pickle.dumps(sampler, protocol=pickle.HIGHEST_PROTOCOL)
        except Exception as exc:
            raise PathPlanningError(
                "sampler cannot be passed to the isolated planning process; use a top-level named module function, "
                "or wrap the function and parameters with SerializableJointSampler. "
                f"Lambda, closures, and non-serializable objects are not supported: {exc}"
            ) from exc
        current = self._pos_vel_motion_start("execute_sampled_joint_trajectory")
        planned = self._plan_motion(
            "execute_sampled_joint_trajectory",
            self._planner.plan_sampled_joint_trajectory,
            current,
            sampler,
            duration_s,
            endpoint_ramp_s=endpoint_ramp_s,
            repeat_period_s=repeat_period_s,
            speed_scale=speed_scale,
            auto_scale=auto_scale,
        )
        return self._start_motion(planned, wait, phase="MOVING_POS_VEL")

    def _plan_motion(self, motion_name, planner, *args, **kwargs):
        """Run a cancellable planning task and validate the state before execution."""
        start_q = np.asarray(args[0], dtype=float).copy()
        cancel_event = threading.Event()
        done_event = threading.Event()
        with self._task_transition_lock:
            with self._lock:
                if self._active_motion is not None and not self._active_motion.done:
                    raise StateError("another motion task is already active")
                if self._planning_task is not None or self._pending_plan is not None:
                    raise StateError("another motion task is already planning or ready")
                if self._task_state == TaskState.MODE_TRANSITION:
                    raise StateError("cannot plan a motion during a motor mode transition")
                if self._fault:
                    raise MotorFaultError(f"motion blocked by latched fault: {self._fault}")
                if not self._enabled or len(self._enabled_joints) != 7:
                    raise StateError("all seven motors must remain enabled during planning")
                self._task_version += 1
                task = {
                    "task_id": self._next_task_id,
                    "version": self._task_version,
                    "config_generation": self._config_generation,
                    "cancel": cancel_event,
                    "done": done_event,
                    "mode": self._mode,
                    "enabled_joints": tuple(sorted(self._enabled_joints)),
                    "start_q": start_q,
                    "motion_name": motion_name,
                    "started_monotonic": time.monotonic(),
                    "config_snapshot": copy.deepcopy(self._config),
                }
                self._next_task_id += 1
                self._planning_task = task
                self._task_state = TaskState.PLANNING
                self._planner.set_cancel_event(cancel_event)
        try:
            worker_request = self._isolated_planning_request(planner, args, kwargs)
            repeat_result = None
            if worker_request is None:
                raise PathPlanningError(
                    f"{motion_name} has no isolated planning entry point; planning in the main process was refused to avoid blocking communication"
                )
            worker_result = self._run_isolated_planning(worker_request, task)
            if worker_request["operation"] in {
                "compile_cartesian_program",
                "compile_motion_program",
            }:
                planned = worker_result["planned"]
                repeat_result = worker_result["repeat_result"]
            else:
                planned = worker_result
            if cancel_event.is_set():
                raise PathPlanningError("motion planning cancelled")
            has_cartesian_path = self._motion_has_cartesian_path(motion_name, args)
            ik_joint_angles = None
            if has_cartesian_path:
                ik_joint_angles = self._planned_endpoint_joint_angles(planned)
            latest_q = self._current_q()
            with self._lock:
                transport = self._transport
                expected_mode = task["mode"]
            if transport is None or transport.mode_summary() != expected_mode:
                raise StateError("motor feedback mode changed while planning")
            with self._lock:
                if self._planning_task is not task or task["version"] != self._task_version:
                    raise StateError("motion planning result was invalidated")
                if cancel_event.is_set():
                    raise PathPlanningError("motion planning cancelled")
                if self._fault or not self._enabled:
                    raise MotorFaultError("robot state changed while planning")
                if self._config_generation != task["config_generation"]:
                    raise StateError("configuration changed while planning")
                if self._mode != task["mode"]:
                    raise StateError("motor mode changed while planning")
                if tuple(sorted(self._enabled_joints)) != task["enabled_joints"]:
                    raise StateError("enabled joints changed while planning")
                tolerance = float(self._config["motion"]["settle_position_tolerance_rad"])
                if float(np.max(np.abs(latest_q - start_q))) > tolerance:
                    raise StateError("joint position changed while planning; result rejected")
                pending_plan = {**task, "plan_identity": id(planned)}
                if repeat_result is not None:
                    pending_plan["program_repeat_result"] = repeat_result
                if has_cartesian_path:
                    self._last_ik_joint_angles = ik_joint_angles
                self._pending_plan = pending_plan
                self._planning_task = None
                self._task_state = TaskState.READY
            return planned
        except Exception as exc:
            if isinstance(exc, PathPlanningError):
                error = exc
            else:
                error = PathPlanningError(
                    f"{motion_name} planning failed [{type(exc).__name__}]: {exc}; trajectory was not dispatched"
                )
            if not cancel_event.is_set():
                self._logger.error("[Path planning failed] %s", error)
            with self._lock:
                if self._planning_task is task:
                    if self._task_state != TaskState.FAULT:
                        self._task_state = TaskState.CANCELLING if cancel_event.is_set() else TaskState.IDLE
            if error is exc:
                raise
            raise error from exc
        finally:
            self._planner.set_cancel_event(None)
            with self._lock:
                if self._planning_task is task:
                    self._planning_task = None
                    if self._task_state != TaskState.FAULT:
                        self._task_state = TaskState.IDLE
            done_event.set()

    @staticmethod
    def _motion_has_cartesian_path(motion_name, args):
        """Determine whether this plan includes joint angles solved via a Cartesian path."""
        cartesian_names = {
            "movel", "movec", "movep", "moves",
            "movel_pos_vel", "movec_pos_vel", "movep_pos_vel", "moves_pos_vel",
        }
        if motion_name in cartesian_names:
            return True
        if motion_name != "motion_program" or len(args) < 2:
            return False
        return any(
            getattr(command, "kind", None) in {"movel", "movec", "movep", "moves"}
            for command in args[1]
        )

    @staticmethod
    def _planned_endpoint_joint_angles(planned):
        """Read the terminal joint angles of the Cartesian path from the planned sampler."""
        try:
            samples, _, duration = planned
        except (TypeError, ValueError):
            return None
        candidates = (samples, getattr(samples, "sampler", None))
        for candidate in candidates:
            path = getattr(candidate, "path_points", None)
            if callable(path):
                path = path()
            if path is None:
                continue
            points = np.asarray(path, dtype=float)
            if points.ndim == 2 and points.shape[1] == 7 and len(points):
                endpoint = points[-1]
                if np.all(np.isfinite(endpoint)):
                    return tuple(float(value) for value in endpoint)
        sample_at = getattr(samples, "sample_at", None)
        if callable(sample_at) and math.isfinite(float(duration)):
            endpoint = np.asarray(sample_at(float(duration))[0], dtype=float)
            if endpoint.shape == (7,) and np.all(np.isfinite(endpoint)):
                return tuple(float(value) for value in endpoint)
        return None

    def _compile_motion_program(self, start_q, commands):
        """Combine continuous motion commands into one joint path, then apply start-stop time parameterization uniformly."""
        current_q = np.asarray(start_q, dtype=float).copy()
        if current_q.shape != (7,) or not np.all(np.isfinite(current_q)):
            raise PathPlanningError("motion sequence start must be a finite seven-axis joint angle")

        sample_period = 1.0 / float(self._config["transport"]["loop_hz"])
        segments = []
        segment_metadata = []
        motion_commands = [
            command for command in commands
            if command.kind != "dwell" or float(command.args[0]) > 0.0
        ]
        multi_cycle_arcs = [
            command for command in motion_commands
            if command.kind == "movec"
            and isinstance(command.options["cycles"], (int, np.integer))
            and not isinstance(command.options["cycles"], bool)
            and command.options["cycles"] > 1
        ]
        if multi_cycle_arcs:
            if len(motion_commands) != 1:
                raise PathPlanningError(
                    "MotionProgram movec(cycles>1) must currently be prepared as a standalone continuous trajectory; "
                    "to combine it with other commands, use cycles=1 and then loop the entire closed MotionProgram"
                )
            command = multi_cycle_arcs[0]
            planned = self._planner.movec(
                current_q,
                command.args[0],
                command.args[1],
                linear_speed_m_s=command.options["linear_speed_m_s"],
                speed_scale=command.options["speed_scale"],
                cycles=command.options["cycles"],
            )
            samples, planned_period, duration = planned
            wrapped = _CompositeJointTrajectory(
                [(samples, duration, True)],
                sample_period,
            )
            wrapped.all_cartesian_motion = True
            wrapped.cartesian_speed_limit_m_s = min(
                float(self._config["motion"]["cartesian_velocity_m_s"]),
                float(
                    command.options["linear_speed_m_s"]
                    or self._config["motion"]["cartesian_velocity_m_s"]
                ),
            )
            return wrapped, planned_period, duration

        # A single movec has already completed IK, dynamic constraints, and collision prechecks in planner.movec.
        # Reuse that result directly to avoid another general time parameterization and scan of the same path.
        if len(motion_commands) == 1 and motion_commands[0].kind == "movec":
            command = motion_commands[0]
            planned = self._planner.movec(
                current_q,
                command.args[0],
                command.args[1],
                linear_speed_m_s=command.options["linear_speed_m_s"],
                speed_scale=command.options["speed_scale"],
                cycles=command.options["cycles"],
            )
            samples, planned_period, duration = planned
            wrapped = _CompositeJointTrajectory(
                [(samples, duration, True)],
                sample_period,
            )
            wrapped.all_cartesian_motion = True
            wrapped.cartesian_speed_limit_m_s = min(
                float(self._config["motion"]["cartesian_velocity_m_s"]),
                float(
                    command.options["linear_speed_m_s"]
                    or self._config["motion"]["cartesian_velocity_m_s"]
                ),
            )
            return wrapped, planned_period, duration

        group_path = [current_q.copy()]
        group_speed_scales = []
        group_joint_speeds = []
        group_linear_speeds = []
        group_has_cartesian = False
        group_all_cartesian = True
        group_preplanned = None

        def flush_motion_group():
            nonlocal current_q
            nonlocal group_path
            nonlocal group_speed_scales
            nonlocal group_joint_speeds
            nonlocal group_linear_speeds
            nonlocal group_has_cartesian
            nonlocal group_all_cartesian
            nonlocal group_preplanned

            if len(group_path) < 2:
                return
            self._planner._check_cancelled()
            speed_scale = min(group_speed_scales, default=1.0)
            joint_speed = min(group_joint_speeds) if group_joint_speeds else None
            linear_speed = min(group_linear_speeds) if group_linear_speeds else None
            try:
                if group_preplanned is not None:
                    planned = group_preplanned
                else:
                    planned = self._planner._retime(
                        np.asarray(group_path, dtype=float),
                        motion_name="MotionProgram single-segment path",
                        check_singularity=group_has_cartesian,
                        check_self_collision=False,
                        speed_scale=speed_scale,
                        joint_speed_rad_s=joint_speed,
                        linear_speed_m_s=linear_speed,
                        cartesian=group_all_cartesian,
                    )
                samples, _, duration = planned
                if not math.isfinite(float(duration)) or float(duration) <= 0.0:
                    raise PathPlanningError("motion segment duration is invalid")

                duration = float(duration)
                control_ticks = max(1, int(round(duration / sample_period)))
                aligned_duration = control_ticks * sample_period
                if not math.isclose(
                    duration,
                    aligned_duration,
                    rel_tol=0.0,
                    abs_tol=sample_period * 1e-9,
                ):
                    control_ticks = max(
                        1,
                        int(math.ceil(duration / sample_period - 1e-12)),
                    )
                    aligned_duration = control_ticks * sample_period
                    scale_time = getattr(samples, "scale_time", None)
                    if not callable(scale_time):
                        raise PathPlanningError(
                            "motion segment duration cannot be aligned to the control period; stable segment-boundary stops cannot be guaranteed"
                        )
                    scale_time(duration / aligned_duration)
                    scaled_duration = float(samples.duration_s)
                    if not math.isclose(
                        scaled_duration,
                        aligned_duration,
                        rel_tol=0.0,
                        abs_tol=sample_period * 1e-8,
                    ):
                        raise PathPlanningError(
                            "motion segment duration is still not aligned to the control period after time scaling; stable segment-boundary stops cannot be guaranteed"
                        )
                duration = aligned_duration

                dense_path = samples.sample_path(subdivisions=4)
                self._planner._validate_joint_limits_path(
                    dense_path,
                    motion_name="MotionProgram single-segment path",
                )
                if group_has_cartesian:
                    self._planner._validate_singularity_path(
                        dense_path,
                        motion_name="MotionProgram single-segment path",
                    )
                # Collision checking directly covers the actual trajectory after this segment's time parameterization.
                if self._planner._collision_checker.enabled:
                    self._planner._validate_self_collision_path(
                        dense_path,
                        motion_name="MotionProgram single-segment path",
                    )
                start_sample = samples.sample_at(0.0)
                end_sample = samples.sample_at(duration)
                start_q, start_dq, start_ddq = (
                    np.asarray(value, dtype=float) for value in start_sample
                )
                end_q, end_dq, end_ddq = (
                    np.asarray(value, dtype=float) for value in end_sample
                )
                if any(
                    value.shape != (7,) or not np.all(np.isfinite(value))
                    for value in (
                        start_q,
                        start_dq,
                        start_ddq,
                        end_q,
                        end_dq,
                        end_ddq,
                    )
                ):
                    raise PathPlanningError("motion segment boundary state is invalid")
                if (
                    float(np.max(np.abs(start_q - group_path[0]))) > 1e-7
                    or float(np.max(np.abs(end_q - group_path[-1]))) > 1e-7
                ):
                    raise PathPlanningError("motion segment time parameterization changed the start or end position")
                if (
                    float(np.max(np.abs(start_dq))) > 1e-6
                    or float(np.max(np.abs(end_dq))) > 1e-6
                    or float(np.max(np.abs(start_ddq))) > 1e-5
                    or float(np.max(np.abs(end_ddq))) > 1e-5
                ):
                    raise PathPlanningError(
                        "motion segment boundary velocity or acceleration is nonzero; stable stops between segments cannot be guaranteed"
                    )
            except PathPlanningError:
                raise
            except (TypeError, ValueError, FloatingPointError) as exc:
                raise PathPlanningError(
                    f"MotionProgram single-segment path time parameterization failed: {exc}"
                ) from exc

            current_q = end_q.copy()
            segments.append((samples, float(duration), group_has_cartesian))
            configured_linear_speed = float(
                self._config["motion"]["cartesian_velocity_m_s"]
            )
            segment_metadata.append((
                group_all_cartesian,
                min([configured_linear_speed, *group_linear_speeds]),
            ))
            group_path = [current_q.copy()]
            group_speed_scales = []
            group_joint_speeds = []
            group_linear_speeds = []
            group_has_cartesian = False
            group_all_cartesian = True
            group_preplanned = None

        for index, command in enumerate(commands, start=1):
            self._planner._check_cancelled()
            kind = command.kind
            options = command.options
            is_cartesian = kind in {"movel", "movec", "movep", "moves"}

            try:
                command_preplanned = None
                if kind == "dwell":
                    requested_duration = float(command.args[0])
                    if requested_duration <= 0.0:
                        continue
                    flush_motion_group()
                    ticks = max(1, int(math.ceil(requested_duration / sample_period)))
                    duration = ticks * sample_period
                    samples = _ConstantJointTrajectory(
                        current_q,
                        duration,
                        sample_period,
                    )
                    planned_period = sample_period
                    current_q = np.asarray(samples.sample_at(duration)[0], dtype=float).copy()
                    segments.append((samples, duration, False))
                    segment_metadata.append((False, None))
                    group_path = [current_q.copy()]
                    continue
                elif kind == "movej":
                    path_points = self._planner.movej_path(
                        current_q,
                        command.args[0],
                    )
                elif kind == "movel":
                    path_points, command_preplanned = self._planner._plan_cartesian_path(
                        current_q,
                        self._planner._movel_transforms(current_q, command.args[0]),
                        motion_name="movel",
                        speed_scale=options["speed_scale"],
                        linear_speed_m_s=options["linear_speed_m_s"],
                        check_self_collision=False,
                    )
                elif kind == "movec":
                    start_transform = self._planner.kinematics.forward(current_q)
                    waypoints = (
                        command.args[0]
                        if command.args[1] is None else
                        [command.args[0], command.args[1]]
                    )
                    from ..motion.planner import _circular_arc_waypoints
                    transforms, _, _, _, closed = _circular_arc_waypoints(
                        start_transform,
                        waypoints,
                        self._config["motion"]["cartesian_position_step_m"],
                        self._config["motion"]["cartesian_rotation_step_rad"],
                    )
                    if closed:
                        command_preplanned = self._planner.movec(
                            current_q,
                            command.args[0],
                            command.args[1],
                            linear_speed_m_s=options["linear_speed_m_s"],
                            speed_scale=options["speed_scale"],
                            cycles=options["cycles"],
                        )
                        planned_samples = command_preplanned[0]
                        path_points = getattr(planned_samples, "path_points", None)
                        if path_points is None:
                            path_points = getattr(
                                getattr(planned_samples, "sampler", None),
                                "path_points",
                                None,
                            )
                        if path_points is None:
                            raise PathPlanningError(
                                "movec closed trajectory did not retain a joint path for boundary validation"
                            )
                    else:
                        path_points, command_preplanned = self._planner._plan_cartesian_path(
                            current_q,
                            transforms,
                            motion_name="movec",
                            speed_scale=options["speed_scale"],
                            linear_speed_m_s=options["linear_speed_m_s"],
                            check_self_collision=False,
                        )
                elif kind == "movep":
                    path_points, command_preplanned = self._planner._plan_cartesian_path(
                        current_q,
                        self._planner._movep_transforms(current_q, command.args[0])[1:],
                        motion_name="movep",
                        speed_scale=options["speed_scale"],
                        linear_speed_m_s=options["linear_speed_m_s"],
                        check_self_collision=False,
                    )
                elif kind == "moves":
                    path_points, command_preplanned = self._planner._plan_cartesian_path(
                        current_q,
                        self._planner._moves_transforms(current_q, command.args[0])[1:],
                        motion_name="moves",
                        speed_scale=options["speed_scale"],
                        linear_speed_m_s=options["linear_speed_m_s"],
                        check_self_collision=False,
                    )
                else:
                    raise PathPlanningError(f"unsupported motion sequence command: {kind}")

                path_points = np.asarray(path_points, dtype=float)
                if (
                    path_points.ndim != 2
                    or path_points.shape[1:] != (7,)
                    or len(path_points) < 2
                    or not np.all(np.isfinite(path_points))
                ):
                    raise PathPlanningError("motion segment geometric joint path is invalid")

                start_error = float(np.max(np.abs(path_points[0] - current_q)))
                if start_error > 1e-7:
                    raise PathPlanningError(
                        f"motion segment start is discontinuous with the previous segment end: max joint difference={start_error:.9f} rad"
                    )
                group_path.extend(path_points[1:])
                current_q = path_points[-1].copy()
                group_speed_scales.append(float(options["speed_scale"]))
                if kind == "movej" and options["joint_speed_rad_s"] is not None:
                    group_joint_speeds.append(float(options["joint_speed_rad_s"]))
                if is_cartesian and options["linear_speed_m_s"] is not None:
                    group_linear_speeds.append(float(options["linear_speed_m_s"]))
                group_has_cartesian = group_has_cartesian or is_cartesian
                group_all_cartesian = group_all_cartesian and is_cartesian
                group_preplanned = command_preplanned
                flush_motion_group()
            except PathPlanningError as exc:
                raise PathPlanningError(
                    f"motion sequence segment {index}/{len(commands)} {kind} planning failed: {exc}"
                ) from exc
            except (TypeError, ValueError, FloatingPointError) as exc:
                raise PathPlanningError(
                    f"motion sequence segment {index}/{len(commands)} {kind} planning failed: {exc}"
                ) from exc

        flush_motion_group()
        if not segments:
            raise PathPlanningError("motion sequence has no motion or dwell segment with nonzero duration")
        try:
            samples = _CompositeJointTrajectory(segments, sample_period)
        except (TypeError, ValueError, FloatingPointError) as exc:
            raise PathPlanningError(f"failed to combine motion sequence: {exc}") from exc
        samples.all_cartesian_motion = (
            bool(segment_metadata[0][0]) if len(segment_metadata) == 1 else False
        )
        samples.cartesian_speed_limit_m_s = (
            segment_metadata[0][1] if len(segment_metadata) == 1 else None
        )
        return samples, sample_period, samples.duration_s

    def _prepare_repeating_motion_program(self, planned):
        """Reuse planned segments for a closed composite path without dwell; segment boundaries remain at rest."""
        samples, sample_period, duration = planned
        path = getattr(samples, "path_points", None)
        if path is None:
            return None, "continuous looping requires no dwell segment between motion segments"
        path = np.asarray(path, dtype=float)
        if path.ndim != 2 or path.shape[1:] != (7,) or len(path) < 3:
            return None, "continuous looping cannot construct a closed joint path from the current sequence"
        if not np.all(np.isfinite(path)):
            return None, "continuous looping path contains non-finite joint angles"

        start_error = float(np.max(np.abs(path[0] - path[-1])))
        if start_error > 1e-6:
            joint_errors = path[-1] - path[0]
            worst_index = int(np.argmax(np.abs(joint_errors)))
            joint_names = tuple(mapping.name for mapping in self._motor_maps)
            error_details = ", ".join(
                f"{name}={joint_errors[index]:+.6f}"
                for index, name in enumerate(joint_names)
            )
            return None, (
                "cyclic trajectory is not closed: the final segment endpoint must return to the sequence start; "
                f"max joint difference={start_error:.6f} rad ({joint_names[worst_index]}), "
                f"endpoint minus start per axis=[{error_details}] rad; trajectory was not started"
            )
        path[-1] = path[0]

        # Prevent nesting a multi-cycle movec inside a composite sequence loop.
        if len(samples._segments) == 1:
            source = samples._segments[0][0]
            source_period = getattr(source, "source_repeat_period_s", None)
            source_duration = getattr(source, "source_duration_s", None)
            if source_period is not None and source_duration is not None:
                source_period = float(source_period)
                source_duration = float(source_duration)
                if source_duration > source_period + 1e-9:
                    return None, (
                        "MotionProgram already contains a multi-cycle movec; use that movec's cycles parameter"
                        "to control the finite cycle count, or change it to cycles=1 and then loop the entire program"
                    )

        start_state = samples.sample_at(0.0)
        end_state = samples.sample_at(float(duration))
        start_q, start_dq, start_ddq = (
            np.asarray(value, dtype=float) for value in start_state
        )
        end_q, end_dq, end_ddq = (
            np.asarray(value, dtype=float) for value in end_state
        )
        if (
            float(np.max(np.abs(start_q - end_q))) > 1e-6
            or float(np.max(np.abs(start_dq))) > 1e-6
            or float(np.max(np.abs(end_dq))) > 1e-6
            or float(np.max(np.abs(start_ddq))) > 1e-5
            or float(np.max(np.abs(end_ddq))) > 1e-5
        ):
            return None, "loop boundary position, velocity, or acceleration is discontinuous; trajectory was not started"

        return (_RepeatingJointTrajectory(samples), sample_period, math.inf), None

    def _prepare_motion_program(self, commands) -> PreparedMotionProgram:
        """Plan and precheck the motion sequence, recording the state snapshot that must be rechecked at start."""
        mode = "POS_VEL"
        current_q = self._pos_vel_motion_start("program")

        with self._lock:
            transport = self._transport
            if (
                self._mode != mode
                or transport is None
                or transport.mode_summary() != mode
            ):
                raise StateError(f"motion sequence requires {mode} mode, current mode is {self._mode}")

        planned = self._plan_motion(
            "motion_program",
            self._compile_motion_program,
            current_q,
            commands,
        )
        with self._lock:
            pending = self._pending_plan
            repeat_result = (
                pending.get("program_repeat_result")
                if pending is not None
                else None
            )
        if repeat_result is not None:
            repeat_planned, repeat_error = repeat_result
        else:
            with self._lock:
                self._pos_vel_program_repeat_precheck = mode == "POS_VEL"
            try:
                repeat_planned, repeat_error = self._prepare_repeating_motion_program(planned)
            finally:
                with self._lock:
                    self._pos_vel_program_repeat_precheck = False
        with self._lock:
            pending = self._pending_plan
            if pending is None or pending["plan_identity"] != id(planned):
                raise StateError("motion sequence plan is no longer valid; cannot create PreparedMotionProgram")
            return PreparedMotionProgram(
                self,
                planned,
                mode=pending["mode"],
                task_version=pending["version"],
                config_generation=pending["config_generation"],
                motion_id=pending["task_id"],
                enabled_joints=pending["enabled_joints"],
                start_q=pending["start_q"],
                repeat_planned=repeat_planned,
                repeat_error=repeat_error,
            )

    def _ensure_prepared_program_ready(self, prepared: PreparedMotionProgram):
        """Check start conditions for a reusable plan and create a new task number for subsequent starts."""
        expected_plan_identity = id(prepared._planned)
        with self._task_transition_lock:
            with self._lock:
                pending = self._pending_plan
                if pending is not None:
                    if pending["plan_identity"] != expected_plan_identity:
                        raise StateError("another motion plan is waiting to start")
                    if pending["version"] != self._task_version:
                        raise StateError("PreparedMotionProgram was invalidated by another task state change")
                    if pending["config_generation"] != self._config_generation:
                        raise StateError("PreparedMotionProgram configuration version is stale")
                    return
                if self._planning_task is not None:
                    raise StateError("another motion is still planning")
                if self._active_motion is not None and not self._active_motion.done:
                    raise StateError("another motion is executing")
                if self._fault:
                    raise MotorFaultError(f"motion blocked by a latched fault: {self._fault}")
                if self._config_generation != prepared._config_generation:
                    raise StateError("PreparedMotionProgram configuration or robot model was updated; prepare again")
                if self._task_version != prepared._task_version:
                    raise StateError("PreparedMotionProgram was invalidated by another task state change; prepare again")
                if not self._connected or not self._enabled:
                    raise StateError("all seven axes must be connected and enabled before starting PreparedMotionProgram")
                if self._mode != prepared.mode:
                    raise StateError("current motor mode is inconsistent with PreparedMotionProgram")
                enabled_joints = tuple(sorted(self._enabled_joints))
                if enabled_joints != prepared._enabled_joints or len(enabled_joints) != 7:
                    raise StateError("enabled joint set is inconsistent with PreparedMotionProgram")
                transport = self._transport
                version_before_feedback = self._task_version

            joints = self._feedback(require_fresh=True)
            current_q = np.asarray(joints.positions, dtype=float)
            if any(joints.motor_errors):
                raise MotorFaultError(f"motor fault prevents PreparedMotionProgram start: {joints.motor_errors}")
            if len(joints.motor_enabled) != 7 or any(
                value is not True for value in joints.motor_enabled
            ):
                raise StateError("feedback has not yet confirmed all seven axes enabled")
            tolerance = float(self._config["motion"]["settle_position_tolerance_rad"])
            start_error = float(np.max(np.abs(current_q - prepared._start_q)))
            if start_error > tolerance:
                raise StateError(
                    "current measured position does not match PreparedMotionProgram start: "
                    f"max joint difference={start_error:.6f} rad, allowed={tolerance:.6f} rad"
                )
            if transport is None or transport.mode_summary() != prepared.mode:
                raise StateError("motor feedback mode is inconsistent with PreparedMotionProgram")

            with self._lock:
                if (
                    self._task_version != version_before_feedback
                    or self._config_generation != prepared._config_generation
                    or self._pending_plan is not None
                    or self._planning_task is not None
                    or (self._active_motion is not None and not self._active_motion.done)
                ):
                    raise StateError("robot state changed again before start; PreparedMotionProgram was not started")
                self._task_version += 1
                task_version = self._task_version
                task = {
                    "task_id": self._next_task_id,
                    "version": task_version,
                    "config_generation": self._config_generation,
                    "cancel": threading.Event(),
                    "done": threading.Event(),
                    "mode": prepared.mode,
                    "enabled_joints": enabled_joints,
                    "start_q": prepared._start_q.copy(),
                    "motion_name": "prepared_motion_program",
                    "plan_identity": expected_plan_identity,
                }
                self._next_task_id += 1
                self._pending_plan = task
                self._task_state = TaskState.READY
                prepared._task_version = task_version
                prepared.motion_id = task["task_id"]

    def _start_prepared_motion_program(
        self,
        prepared: PreparedMotionProgram,
        *,
        repeat: bool,
        wait: bool,
    ):
        """Reuse the planned sampler to start the entire motion sequence."""
        if repeat and wait:
            raise StateError("repeat=True requires wait=False; control cycles through MotionHandle")
        self._ensure_prepared_program_ready(prepared)
        if repeat:
            repeating_samples, sample_period, duration = prepared._repeat_planned
            samples = repeating_samples.copy_for_run()
            planned = (samples, sample_period, duration)
        else:
            planned = prepared._planned
        phase = "MOVING_POS_VEL" if prepared.mode == "POS_VEL" else "MOVING"
        return self._start_motion(
            planned,
            wait,
            phase=phase,
            speed_scale=1.0,
            cartesian_motion=prepared.has_cartesian_motion,
            plan_identity=id(prepared._planned),
        )

    def _pos_vel_motion_start(self, method_name):
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError(f"connect() must be called before {method_name}()")
            if not self._enabled:
                raise StateError("enable_pos_vel() must be called before POS_VEL motion")
            if self._fault:
                raise MotorFaultError(f"motion blocked by latched fault: {self._fault}")
            missing = [mapping.name for mapping in self._motor_maps if mapping.name not in self._enabled_joints]
            if missing:
                raise StateError(f"all seven joints must be enabled for motion; not enabled: {missing}")
            transport = self._transport
            if self._mode != "POS_VEL" or transport.mode_summary() != "POS_VEL":
                raise StateError(f"{method_name}() requires all enabled motors in POS_VEL; call enable_pos_vel() or park_pos_vel() first")
        joints = self._feedback(require_fresh=True)
        if any(joints.motor_errors):
            raise MotorFaultError(f"motor fault codes prevent POS_VEL motion: {joints.motor_errors}")
        if any(value is not True for value in joints.motor_enabled):
            raise MotorFaultError("fresh feedback has not confirmed all seven motors enabled")
        current = np.asarray(joints.positions, dtype=float)
        if current.shape != (7,) or not np.all(np.isfinite(current)):
            raise MotorFaultError("non-finite joint position prevents POS_VEL motion")
        limit_details = _format_joint_limit_violations(
            self._config,
            tuple(mapping.name for mapping in self._motor_maps),
            current,
        )
        if limit_details:
            raise MotorFaultError(
                "measured joint position exceeded configured limits: "
                f"{limit_details}"
            )
        return current

    def movej_pos_vel(
        self, target, *, joint_speed_rad_s=None, speed_scale=1.0,
        repeat=False, wait=True,
    ):
        """POS_VEL joint motion; with repeat=True, moves back and forth and returns a MotionHandle for controlling the cycle count."""
        current = self._pos_vel_motion_start("movej_pos_vel")
        planned = self._plan_motion(
            "movej_pos_vel", self._planner.movej, current, target,
            joint_speed_rad_s=joint_speed_rad_s, speed_scale=speed_scale,
            repeat=repeat,
        )
        return self._start_motion(
            planned, wait, phase="MOVING_POS_VEL", joint_speed_rad_s=joint_speed_rad_s,
            speed_scale=speed_scale,
        )

    def movel_pos_vel(
        self, target_pose, *, linear_speed_m_s=None, speed_scale=1.0,
        repeat=False, wait=True,
    ):
        """POS_VEL linear motion; with repeat=True, repeats back and forth along the same path."""
        current = self._pos_vel_motion_start("movel_pos_vel")
        planned = self._plan_motion(
            "movel_pos_vel", self._planner.movel, current, target_pose,
            linear_speed_m_s=linear_speed_m_s, speed_scale=speed_scale,
            repeat=repeat,
        )
        return self._start_motion(
            planned, wait, phase="MOVING_POS_VEL", speed_scale=speed_scale,
            cartesian_motion=True,
        )

    def movec_pos_vel(
        self,
        via_pose,
        target_pose=None,
        *,
        linear_speed_m_s=None,
        speed_scale=1.0,
        cycles=1,
        wait=True,
    ):
        """Move along a circular arc in POS_VEL mode; a closed circle supports continuous looping for multiple revolutions."""
        current = self._pos_vel_motion_start("movec_pos_vel")
        planned = self._plan_motion(
            "movec_pos_vel",
            self._planner.movec,
            current,
            via_pose,
            target_pose,
            linear_speed_m_s=linear_speed_m_s,
            speed_scale=speed_scale,
            cycles=cycles,
        )
        return self._start_motion(
            planned,
            wait,
            phase="MOVING_POS_VEL",
            speed_scale=speed_scale,
            cartesian_motion=True,
        )

    def _tcp_target_completion_check(
        self,
        target_pose,
        *,
        position_tolerance_m,
        orientation_tolerance_rad,
    ):
        target_matrix = pose_to_matrix(target_pose)
        try:
            position_tolerance = float(position_tolerance_m)
            orientation_tolerance = float(orientation_tolerance_rad)
        except (TypeError, ValueError) as exc:
            raise ValueError("TCP arrival tolerances must be finite positive values") from exc
        if (
            isinstance(position_tolerance_m, bool)
            or isinstance(orientation_tolerance_rad, bool)
            or not math.isfinite(position_tolerance)
            or not math.isfinite(orientation_tolerance)
            or position_tolerance <= 0.0
            or orientation_tolerance <= 0.0
        ):
            raise ValueError("TCP arrival tolerances must be finite positive values")

        target = Pose.from_matrix(target_matrix)

        def check_tcp_target():
            try:
                feedback = self._feedback(require_fresh=True)
                actual_matrix = self._kinematics.forward(
                    np.asarray(feedback.positions, dtype=float),
                )
            except Exception as exc:
                return False, (
                    "unable to read fresh feedback to confirm TCP target: "
                    f"{type(exc).__name__}: {exc}"
                )
            position_error = float(
                np.linalg.norm(target_matrix[:3, 3] - actual_matrix[:3, 3])
            )
            actual_quaternion = matrix_to_quaternion(actual_matrix[:3, :3])
            target_quaternion = matrix_to_quaternion(target_matrix[:3, :3])
            quaternion_dot = float(
                np.clip(abs(np.dot(actual_quaternion, target_quaternion)), 0.0, 1.0)
            )
            orientation_error = 2.0 * math.acos(quaternion_dot)
            diagnostic = (
                f"position error={position_error:.6f}/{position_tolerance:.6f} m, "
                f"orientation error={orientation_error:.6f}/{orientation_tolerance:.6f} rad"
            )
            return (
                position_error <= position_tolerance
                and orientation_error <= orientation_tolerance,
                diagnostic,
            )

        return target, check_tcp_target

    def movep_pos_vel(
        self,
        target_pose,
        *,
        linear_speed_m_s=None,
        speed_scale=1.0,
        position_tolerance_m=0.01,
        orientation_tolerance_rad=0.05,
        wait=True,
    ):
        """POS_VEL point-to-point motion: solve IK for the target TCP and reach it along a joint trajectory within the TCP linear-speed limit."""
        target, check_tcp_target = self._tcp_target_completion_check(
            target_pose,
            position_tolerance_m=position_tolerance_m,
            orientation_tolerance_rad=orientation_tolerance_rad,
        )
        current = self._pos_vel_motion_start("movep_pos_vel")
        planned = self._plan_motion(
            "movep_pos_vel",
            self._planner.movep_endpoint,
            current,
            target,
            linear_speed_m_s=linear_speed_m_s,
            speed_scale=speed_scale,
        )
        target_q = self._planned_endpoint_joint_angles(planned)
        if target_q is not None:
            self._logger.info(
                "[MoveP point planning] IK target q(rad)=%s; using a joint-space trajectory, intermediate TCP path is unconstrained",
                np.array2string(np.asarray(target_q), precision=3, separator=", "),
            )
        return self._start_motion(
            planned,
            wait,
            phase="MOVING_POS_VEL",
            speed_scale=speed_scale,
            completion_check=check_tcp_target,
        )

    def moves_pos_vel(
        self, waypoints, *, linear_speed_m_s=None, speed_scale=1.0,
        repeat=False, wait=True,
    ):
        """POS_VEL spline waypoint motion; with repeat=True, repeats back and forth along the same path."""
        current = self._pos_vel_motion_start("moves_pos_vel")
        planned = self._plan_motion(
            "moves_pos_vel", self._planner.moves, current, waypoints,
            linear_speed_m_s=linear_speed_m_s, speed_scale=speed_scale,
            repeat=repeat,
        )
        return self._start_motion(
            planned, wait, phase="MOVING_POS_VEL", speed_scale=speed_scale,
            cartesian_motion=True,
        )

    def stop(self, *, minimum_deceleration_time_s: float = 2.0):
        """Smoothly decelerate along the trajectory to pause while keeping motors enabled in the current MIT or POS_VEL mode.

        Both modes use the same trajectory deceleration time law; control commands are sent according to each motor's current mode.
        The default deceleration transition lasts at least 2 seconds; the actual duration is extended based on the current motion state.
        After pausing, resume the current motion with resume().
        """
        if isinstance(minimum_deceleration_time_s, bool):
            raise ValueError("minimum_deceleration_time_s must be a positive finite duration in seconds")
        try:
            minimum_deceleration_time_s = float(minimum_deceleration_time_s)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                "minimum_deceleration_time_s must be a positive finite duration in seconds"
            ) from exc
        if (
            not math.isfinite(minimum_deceleration_time_s)
            or minimum_deceleration_time_s <= 0.0
        ):
            raise ValueError("minimum_deceleration_time_s must be a positive finite duration in seconds")

        hold_without_motion = False
        stop_during_settle = False
        with self._lock:
            if not self._connected:
                raise StateError("connect() must be called before stop()")
            if self._task_state == TaskState.MODE_TRANSITION:
                raise StateError("cannot stop while a motor mode transition is in progress")
            handle = self._active_motion
            if handle is not None and not handle.done and (
                handle._paused.is_set() or handle._pause_requested.is_set()
            ):
                return self
            planning = self._planning_task
            self._zero_gravity_active = False
            if planning is not None:
                planning["cancel"].set()
                self._task_version += 1
                self._task_state = TaskState.CANCELLING
            if self._pending_plan is not None:
                self._pending_plan = None
                self._task_version += 1
                self._task_state = TaskState.IDLE
            if handle is not None and not handle.done:
                self._task_version += 1
                handle.task_version = self._task_version
                motion_was_settling = self._task_state == TaskState.SETTLING
                if motion_was_settling:
                    self._stop_kind = "stop_settling"
                    self._task_state = TaskState.CANCELLING
                    stop_during_settle = True
                else:
                    stop_duration = self._controlled_stop_duration(
                        handle,
                        handle._trajectory_clock.elapsed(time.monotonic()),
                    )
                    stop_duration = max(stop_duration, minimum_deceleration_time_s)
                    handle._pause_transition_duration_s = stop_duration
                    handle._pause_requested.set()
                    self._task_state = TaskState.CANCELLING
                self._motion_abort.set()
            elif planning is None:
                self._task_version += 1
                hold_without_motion = True
                self._task_state = TaskState.IDLE

        if hold_without_motion:
            self._hold_measured_position()
        if stop_during_settle:
            # Wait for the current transmit frame to finish before locking the target to the measured position; after stop() returns,
            # old trajectory samples must not overwrite that hold target.
            self._hold_measured_position()
            self._mit_transmit_tick()
        if planning is not None:
            timeout = max(5.0, float(self._config["motion"]["settle_timeout_s"]))
            if not planning["done"].wait(timeout):
                raise StateError("planning worker did not stop after cancellation")
            self._hold_measured_position()
            with self._lock:
                if self._fault is None:
                    self._task_state = TaskState.IDLE
        if handle is not None and not handle.done:
            if self._stop_kind == "stop_settling":
                handle.wait()
            elif not handle._paused.wait(
                timeout=max(3.0, handle._pause_transition_duration_s + 2.0),
            ):
                if not handle.done:
                    raise StateError("motion did not enter the paused hold state")
        return self

    def resume(self, handle: Optional[MotionHandle] = None):
        """Resume only the current paused motion, optionally validating its handle."""
        with self._lock:
            current = self._active_motion
            if current is None or current.done or not current._paused.is_set():
                return False
            if handle is not None and (
                handle is not current
                or handle.motion_id != current.motion_id
                or handle.task_version != current.task_version
            ):
                return False
            if self._fault or self._stop_kind in {"emergency", "fault", "disable", "close"}:
                return False
            current._resume.set()
            self._motion_abort.set()
            return True

    def cancel_motion(self, handle_or_id):
        """Cancel only the planning task or active motion identified by its handle/ID."""
        if isinstance(handle_or_id, MotionHandle) and handle_or_id._robot is not self:
            return False
        if (
            isinstance(handle_or_id, PreparedMotionProgram)
            and handle_or_id._robot is not self
        ):
            return False
        task_id = (
            handle_or_id.motion_id
            if isinstance(handle_or_id, (MotionHandle, PreparedMotionProgram))
            else handle_or_id
        )
        with self._lock:
            planning = self._planning_task
            if planning is not None and task_id == planning["task_id"]:
                planning["cancel"].set()
                self._task_version += 1
                self._task_state = TaskState.CANCELLING
                return True
            pending = self._pending_plan
            if pending is not None and task_id == pending["task_id"]:
                self._pending_plan = None
                self._task_version += 1
                self._task_state = TaskState.IDLE
                return True
            active = self._active_motion
            if (
                active is None
                or active.done
                or task_id != active.motion_id
                or (
                    isinstance(handle_or_id, MotionHandle)
                    and handle_or_id is not active
                )
            ):
                return False
            active._cancel_hold_sent = True
            active._cancel_requested.set()
            active._resume.set()
            active._paused.clear()
            self._task_version += 1
            self._stop_kind = "cancel"
            self._task_state = TaskState.CANCELLING
            self._zero_gravity_active = False
            self._motion_abort.set()
        self._hold_measured_position()
        self._mit_transmit_tick()
        return True

    def stop_motion_after_cycle(self, handle: MotionHandle):
        """Schedule an end-of-motion stop ramp at the next available boundary of the current continuous periodic trajectory."""
        if not isinstance(handle, MotionHandle) or handle._robot is not self:
            return False
        with self._lock:
            if (
                self._active_motion is not handle
                or handle.done
                or not getattr(handle._trajectory_samples, "repeats_forever", False)
            ):
                return False
            with handle._cycle_condition:
                if handle._stop_after_cycle_scheduled:
                    return False
                if handle._stop_after_cycle_target is None:
                    handle._stop_after_cycle_target = handle._completed_cycles + 1
            self._motion_abort.set()
        return True

    def emergency_stop(self):
        """Immediately cancel the current motion and send position-hold commands according to each motor's current mode.

        MIT axes immediately send measured position, zero target velocity, and MIT hold gains; POS_VEL axes immediately
        change the firmware position target to the most recent feedback position and perform a rapid hold at the configured joint speed limit.
        There is no S-curve deceleration, no mode switch, and no disable. This software emergency stop latches a fault, which must be cleared with
        clear_faults(); it is not a substitute for the hardware emergency stop and cannot eliminate mechanical inertia or firmware acceleration limits.
        """
        with self._lock:
            if not self._connected:
                raise StateError("connect() must be called before emergency_stop()")
            self._zero_gravity_active = False
            self._fault = "software emergency stop"
            self._phase = "FAULT_HOLD_ENABLED"
            self._stop_kind = "emergency"
            self._task_state = TaskState.FAULT
            self._task_version += 1
            self._pending_plan = None
            planning = self._planning_task
            if planning is not None:
                planning["cancel"].set()
            self._reference_dq = np.zeros(7)
            self._reference_ddq = np.zeros(7)
            self._motion_abort.set()
            self._send_paused = False
            handle = self._active_motion
            transport = self._transport
        mode = transport.mode_summary() if transport is not None else "UNKNOWN"
        mode_message = {
            "MIT": "MIT emergency stop: immediately send measured position and zero target velocity",
            "POS_VEL": "POS_VEL emergency stop: immediately overwrite firmware position target and hold rapidly",
            "MIXED": "Mixed-mode emergency stop: send hold commands axis by axis according to each motor's current mode",
        }.get(mode, f"mode={mode} emergency stop: handle each axis according to its motor's current mode")
        self._logger.error(
            "[Software emergency stop] %s; no mode switch, no disable, keeping motors enabled",
            mode_message,
        )
        self._hold_measured_position(use_last_feedback_if_stale=True)
        self._mit_transmit_tick()
        if handle is not None and handle._thread is not None:
            join_timeout = max(
                1.0,
                float(self._config["safety"]["enable_feedback_wait_s"]),
            )
            handle._thread.join(timeout=join_timeout)
            if handle._thread.is_alive():
                raise StateError(
                    "motion worker did not stop after emergency stop; motors remain enabled"
                )
        if planning is not None and not planning["done"].wait(timeout=10.0):
            raise StateError("planning worker did not stop after emergency stop")
        return self

    def clear_faults(self, motor_name: Optional[str] = None):
        with self._lock:
            if not self._connected or self._transport is None:
                raise StateError("connect() must be called before clear_faults()")
            if (
                self._active_motion is not None and not self._active_motion.done
                or self._planning_task is not None
                or self._pending_plan is not None
            ):
                raise StateError("cannot clear faults while a motion task is active")
            transport = self._transport
        transport.clear_faults(motor_name)
        deadline = time.monotonic() + float(self._config["safety"]["enable_feedback_wait_s"])
        joints = None
        while time.monotonic() < deadline:
            try:
                candidate = self._feedback(require_fresh=True)
                if not any(candidate.motor_errors):
                    joints = candidate
                    break
            except StateError:
                pass
            self._feedback_event.wait(min(0.02, max(0.0, deadline - time.monotonic())))
            self._feedback_event.clear()
        if joints is None:
            state = self._feedback(require_fresh=False)
            raise MotorFaultError(f"fault-clear frame sent but fresh fault-free feedback did not arrive: {state.motor_errors}")
        with self._lock:
            self._fault = None
            self._feedforward_failed = False
            self._feedforward_watchdog_latched = False
            self._stop_kind = None
            self._motion_abort.clear()
            if self._enabled:
                self._phase = "ENABLED_HOLD"
            elif self._connected:
                self._phase = "CONNECTED_DISABLED"
            self._task_version += 1
            self._task_state = TaskState.IDLE
        return self

    def start_mit_tx_trace(self, max_frames: int = 50000) -> int:
        """Start bounded capture of per-joint MIT transmit records during motion.

        Records joint-side target values and host timestamps before and after transport writes. Disabled by default
        to avoid extra recording and memory overhead during normal control cycles.
        """
        if isinstance(max_frames, bool) or int(max_frames) != max_frames:
            raise ValueError("max_frames must be a positive integer")
        capacity = int(max_frames)
        if capacity < 1 or capacity > 1_000_000:
            raise ValueError("max_frames must be between 1 and 1000000")
        with self._mit_tx_trace_condition:
            if not self._connected:
                raise StateError("connect() must be called before starting MIT TX trace")
            self._mit_tx_trace_frames.clear()
            self._mit_tx_trace_capacity = capacity
            self._mit_tx_trace_dropped = 0
            self._mit_tx_trace_cycle = 0
            self._mit_tx_trace_generation += 1
            self._mit_tx_trace_active = True
        return capacity

    def stop_mit_tx_trace(self):
        """Stop capture and return recorded rows, dropped row count, and buffer capacity."""
        with self._mit_tx_trace_condition:
            self._mit_tx_trace_active = False
            deadline = time.monotonic() + 2.0
            while self._mit_tx_trace_inflight:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    break
                self._mit_tx_trace_condition.wait(remaining)
            frames = tuple(dict(row) for row in self._mit_tx_trace_frames)
            dropped = int(self._mit_tx_trace_dropped)
            capacity = int(self._mit_tx_trace_capacity)
            self._mit_tx_trace_frames.clear()
            self._mit_tx_trace_capacity = 0
            self._mit_tx_trace_dropped = 0
        return {"frames": frames, "dropped_frames": dropped, "capacity": capacity}

    def get_state(self) -> ArmState:
        with self._lock:
            joints = self._last_joints
            if joints is not None:
                now = time.monotonic()
                ages = tuple(age + max(0.0, now - joints.stamp_monotonic) for age in joints.feedback_age_s)
                joints = JointState(joints.names, joints.positions, joints.velocities, joints.torques,
                                    joints.motor_errors, ages, now, joints.motor_enabled, joints.motor_status,
                                    joints.mos_temperature_c, joints.coil_temperature_c)
            feedback_stats = self._loop.stats() if self._loop is not None else {}
            feedforward_stats = self._feedforward_loop.stats() if self._feedforward_loop is not None else {}
            tx_stats = self._tx_loop.stats() if self._tx_loop is not None else {}
            now = time.monotonic()
            tx_age = None if self._mit_tx_last_success is None else max(0.0, now - self._mit_tx_last_success)
            pos_vel_tx_age = (
                None if self._pos_vel_tx_last_success is None
                else max(0.0, now - self._pos_vel_tx_last_success)
            )
            feedforward_tick = feedforward_stats.get("last_tick_monotonic")
            feedforward_age = None if feedforward_tick is None else max(0.0, now - feedforward_tick)
            diagnostics = RuntimeDiagnostics(
                feedback_ticks=int(feedback_stats.get("tick_count", 0)),
                feedback_errors=int(feedback_stats.get("error_count", 0) + self._feedback_failures),
                feedback_overruns=int(feedback_stats.get("overrun_count", 0)),
                feedback_max_jitter_s=float(feedback_stats.get("max_jitter_s", 0.0)),
                feedback_recent_max_jitter_s=float(feedback_stats.get("recent_max_jitter_s", 0.0)),
                feedback_recent_max_interval_s=float(feedback_stats.get("recent_max_interval_s", 0.0)),
                mit_tx_ticks=int(tx_stats.get("tick_count", 0)),
                mit_tx_frames=int(self._mit_tx_frames),
                mit_tx_failures=int(self._mit_tx_failures),
                mit_tx_worker_errors=int(tx_stats.get("error_count", 0)),
                mit_tx_overruns=int(tx_stats.get("overrun_count", 0)),
                mit_tx_max_jitter_s=float(tx_stats.get("max_jitter_s", 0.0)),
                mit_tx_recent_max_jitter_s=float(tx_stats.get("recent_max_jitter_s", 0.0)),
                mit_tx_recent_max_interval_s=float(tx_stats.get("recent_max_interval_s", 0.0)),
                mit_tx_last_interval_s=(
                    None if tx_stats.get("last_interval_s") is None
                    else float(tx_stats["last_interval_s"])
                ),
                mit_tx_age_s=tx_age,
                pos_vel_tx_frames=int(self._pos_vel_tx_frames),
                pos_vel_tx_failures=int(self._pos_vel_tx_failures),
                pos_vel_tx_age_s=pos_vel_tx_age,
                feedforward_ticks=int(feedforward_stats.get("tick_count", 0)),
                feedforward_errors=int(feedforward_stats.get("error_count", 0)),
                feedforward_overruns=int(feedforward_stats.get("overrun_count", 0)),
                feedforward_max_jitter_s=float(feedforward_stats.get("max_jitter_s", 0.0)),
                feedforward_recent_max_jitter_s=float(feedforward_stats.get("recent_max_jitter_s", 0.0)),
                feedforward_recent_max_interval_s=float(feedforward_stats.get("recent_max_interval_s", 0.0)),
                feedforward_age_s=feedforward_age,
                watchdog_trips=int(self._watchdog_trips),
                temperature_warning_joints=tuple(self._temperature_warning_joints),
                max_feedback_velocity_rad_s=float(self._max_feedback_velocity),
                max_following_error_rad=float(self._max_following_error),
                max_torque_nm=float(self._max_measured_torque),
                max_motor_temperature_c=self._max_motor_temperature,
                feedback_timeout_streak=int(self._feedback_timeout_streak),
                feedback_timeout_streaks=tuple(
                    sorted(
                        (name, int(count))
                        for name, count in self._feedback_timeout_streaks.items()
                    )
                ),
                active_task_id=(
                    self._active_motion.motion_id
                    if self._active_motion is not None and not self._active_motion.done
                    else self._planning_task["task_id"]
                    if self._planning_task is not None
                    else self._pending_plan["task_id"]
                    if self._pending_plan is not None
                    else None
                ),
                task_state=self._task_state.value,
            )
            return ArmState(
                connected=self._connected,
                enabled=self._enabled,
                enabled_joints=tuple(mapping.name for mapping in self._motor_maps if mapping.name in self._enabled_joints),
                motor_enabled_joints=tuple(
                    name for name, value in zip(joints.names, joints.motor_enabled) if value is True
                ) if joints is not None else (),
                motor_state_unknown_joints=tuple(
                    name for name, value in zip(joints.names, joints.motor_enabled) if value is None
                ) if joints is not None else tuple(mapping.name for mapping in self._motor_maps),
                mode=self._mode,
                phase=self._phase,
                joints=joints,
                fault=self._fault,
                last_command_monotonic=self._last_command_monotonic,
                diagnostics=diagnostics,
                task_state=self._task_state.value,
                active_task_id=diagnostics.active_task_id,
            )

    def get_feedforward_terms(self):
        """Return the latest joint-side torque feedforward terms in Nm."""
        with self._lock:
            return {name: tuple(values) for name, values in self._last_feedforward_terms.items()}

    def wait_for_feedback(self, timeout=None):
        if timeout is None:
            timeout = float(self._config["safety"]["enable_feedback_wait_s"])
        deadline = time.monotonic() + float(timeout)
        while time.monotonic() < deadline:
            try:
                return self._feedback(require_fresh=True)
            except StateError:
                self._feedback_event.wait(min(0.02, max(0.0, deadline - time.monotonic())))
                self._feedback_event.clear()
        raise CommunicationError("fresh feedback from all seven motors did not arrive before timeout")

    def get_joint_state(self) -> JointState:
        """Return the complete fresh seven-axis feedback snapshot.

        Read individual measurements from the returned fields, for example
        ``arm.get_joint_state().positions`` for joint positions in radians.
        """
        return self._feedback(require_fresh=True)

    def get_commanded_joint_positions(self):
        """Return the current internal joint-position setpoint in radians."""
        with self._lock:
            if not self._connected:
                raise StateError("connect() must be called before reading commanded joint positions")
            return tuple(float(value) for value in self._reference_q)

    def get_pose(self):
        """Return current tool pose with readable x/y/z/roll/pitch/yaw fields."""
        joints = self._feedback(require_fresh=True)
        q = np.asarray(joints.positions, dtype=float)
        return Pose.from_matrix(self._kinematics.forward(q))

    def forward_kinematics(self, joints):
        return self._kinematics.forward(joints)

    def forward_kinematics_pose(self, joints):
        return Pose.from_matrix(self._kinematics.forward(joints))

    def inverse_kinematics(self, pose, seed=None):
        if seed is None:
            seed = self._current_q()
        return tuple(float(x) for x in self._ik.solve_single(pose, seed))

    def get_ik_joint_angles(self) -> Optional[tuple[float, ...]]:
        """Return the terminal joint angles from the most recent successful Cartesian path plan."""
        with self._lock:
            return self._last_ik_joint_angles

    def calibrate_joint(
        self,
        joint_name: str,
        *,
        measured_position_rad: float,
        target_position_rad: float = 0.0,
    ) -> float:
        """Adjust joint zero offsets offline so that a known joint angle corresponds to a specified calibration angle."""
        if not isinstance(joint_name, str):
            raise ValueError(f"unknown joint name: {joint_name!r}")
        if isinstance(measured_position_rad, bool) or isinstance(target_position_rad, bool):
            raise ValueError("calibration angles must be finite values in radians")
        try:
            measured = float(measured_position_rad)
            target = float(target_position_rad)
        except (TypeError, ValueError) as exc:
            raise ValueError("calibration angles must be finite values in radians") from exc
        if not math.isfinite(measured) or not math.isfinite(target):
            raise ValueError("calibration angles must be finite values in radians")

        with self._task_transition_lock:
            with self._lock:
                if self._connected or self._enabled:
                    raise StateError("calibrate_joint() requires a disconnected, disabled robot")
                if (
                    self._active_motion is not None and not self._active_motion.done
                    or self._planning_task is not None
                    or self._pending_plan is not None
                ):
                    raise StateError("calibrate_joint() cannot run while a motion task is active")
                if joint_name not in self._config["motors"]:
                    raise ValueError(f"unknown joint name: {joint_name!r}")
                motor = copy.deepcopy(self._config["motors"][joint_name])
                limits = motor["limits"]
                if target < float(limits["q_min"]) or target > float(limits["q_max"]):
                    lower = float(limits["q_min"])
                    upper = float(limits["q_max"])
                    boundary = "q_min" if target < lower else "q_max"
                    bound = lower if target < lower else upper
                    exceeded_by = lower - target if target < lower else target - upper
                    raise ValueError(
                        f"{joint_name} target_position_rad={target:+.6f} is outside "
                        f"{boundary}={bound:+.6f} rad; allowed "
                        f"[{lower:+.6f}, {upper:+.6f}] rad; exceeded by {exceeded_by:.6f} rad"
                    )
                direction = float(motor["direction"])
                gear_ratio = float(motor["gear_ratio"])
                motor_position = (
                    direction * gear_ratio * measured
                    + float(motor["zero_offset_rad"])
                )
                new_offset = motor_position - direction * gear_ratio * target
                self.update_config({
                    "motors": {joint_name: {"zero_offset_rad": new_offset}},
                })
                return float(new_offset)

    def get_config(self):
        return self._store.get()

    def _validate_live_candidate(self, candidate):
        if self._connected and self._topology_signature(candidate) != self._topology_signature(self._config):
            raise ConfigurationError("transport, motor mapping or URDF chain changes require disable(), close(), then config reload")
        if self._planning_task is not None or self._pending_plan is not None:
            raise ConfigurationError(
                "configuration cannot be changed while a motion is planning or ready"
            )
        if self._zero_gravity_active and not bool(candidate["safety"]["torque_ff_enabled"]):
            raise ConfigurationError("cannot turn off torque feedforward while zero-gravity mode is active")
        active = self._active_motion is not None and not self._active_motion.done
        if active:
            old_constraints = (
                tuple(tuple(self._config["motors"][name]["limits"].items()) for name in self._config["motors"]),
                tuple(self._config["motion"].items()),
            )
            new_constraints = (
                tuple(tuple(candidate["motors"][name]["limits"].items()) for name in candidate["motors"]),
                tuple(candidate["motion"].items()),
            )
            if new_constraints != old_constraints:
                raise ConfigurationError("joint limits and trajectory settings apply to the next motion; finish or stop the active motion first")
            if candidate["transport"]["loop_hz"] != self._config["transport"]["loop_hz"]:
                raise ConfigurationError("transport.loop_hz can only change between motions")
        if self._enabled:
            q = self._reference_q
            lower = np.asarray([m["limits"]["q_min"] for m in candidate["motors"].values()])
            upper = np.asarray([m["limits"]["q_max"] for m in candidate["motors"].values()])
            if np.any(q < lower) or np.any(q > upper):
                details = _format_joint_limit_violations(
                    candidate,
                    tuple(candidate["motors"]),
                    q,
                )
                raise ConfigurationError(
                    "new joint limits would exclude the current hold/motion target: "
                    f"{details}"
                )

    def _apply_config(self, candidate, built_model=None):
        self._config = candidate
        self._config_generation += 1
        self._last_ik_joint_angles = None
        self._logger.setLevel(getattr(logging, candidate["safety"]["log_level"]))
        if built_model is None:
            built_model = self._build_model(candidate)
        self._kinematics, self._ik, self._planner, self._motor_maps, self._dynamics = built_model
        if self._transport is not None:
            self._transport.update_runtime_config(candidate)

    def update_config(self, changes: Mapping):
        with self._task_transition_lock:
            candidate = self._store.preview(changes)
            built_model = self._build_model(candidate)
            with self._lock:
                self._validate_live_candidate(candidate)
            self._store.update(changes)
            with self._lock:
                self._apply_config(self._store.get(), built_model)
                self._task_version += 1
        return self.get_config()

    def reload_config(self):
        with self._task_transition_lock:
            candidate = self._store.read_candidate()
            built_model = self._build_model(candidate)
            with self._lock:
                self._validate_live_candidate(candidate)
                self._store.adopt(candidate)
                self._apply_config(candidate, built_model)
                self._task_version += 1
        return self.get_config()


Robot = Arm7Aix
