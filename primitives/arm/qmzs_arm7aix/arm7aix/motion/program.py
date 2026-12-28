# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import bisect
import copy
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import numpy as np

from ..errors import StateError

if TYPE_CHECKING:
    from ..api.robot import Arm7Aix


@dataclass(frozen=True)
class _MotionCommand:
    """Store a motion command that has not been planned yet."""

    kind: str
    args: tuple[Any, ...]
    options: dict[str, Any]


class MotionProgram:
    """Build combined POS_VEL joint and Cartesian motion, settling at command boundaries."""

    def __init__(self, robot: "Arm7Aix"):
        self._robot = robot
        self._commands: list[_MotionCommand] = []
        self._sealed = False

    def _append(self, kind: str, *args, **options):
        if self._sealed:
            raise StateError("motion program is already prepared; no more commands can be appended")
        self._commands.append(
            _MotionCommand(
                kind=kind,
                args=copy.deepcopy(tuple(args)),
                options=copy.deepcopy(options),
            )
        )
        return self

    def movej(self, q, *, joint_speed_rad_s=None, speed_scale=1.0):
        """Append a seven-axis joint move; angles are in rad."""
        return self._append(
            "movej",
            q,
            joint_speed_rad_s=joint_speed_rad_s,
            speed_scale=speed_scale,
        )

    def movel(self, pose, *, linear_speed_m_s=None, speed_scale=1.0):
        """Append a straight-line end-effector motion; linear speed is in m/s."""
        return self._append(
            "movel",
            pose,
            linear_speed_m_s=linear_speed_m_s,
            speed_scale=speed_scale,
        )

    def movep(self, waypoints, *, linear_speed_m_s=None, speed_scale=1.0):
        """Append a motion that passes smoothly through multiple Cartesian waypoints."""
        return self._append(
            "movep",
            tuple(waypoints),
            linear_speed_m_s=linear_speed_m_s,
            speed_scale=speed_scale,
        )

    def moves(self, waypoints, *, linear_speed_m_s=None, speed_scale=1.0):
        """Append a Catmull-Rom spline Cartesian motion."""
        return self._append(
            "moves",
            tuple(waypoints),
            linear_speed_m_s=linear_speed_m_s,
            speed_scale=speed_scale,
        )

    def movec(
        self,
        via_pose,
        target_pose=None,
        *,
        linear_speed_m_s=None,
        speed_scale=1.0,
        cycles=1,
    ):
        """Append a circular arc; a closed circle can be planned for multiple turns at once, with start/stop smoothing applied only to the start and end of the whole segment."""
        return self._append(
            "movec",
            via_pose,
            target_pose,
            linear_speed_m_s=linear_speed_m_s,
            speed_scale=speed_scale,
            cycles=cycles,
        )

    def dwell(self, duration_s: float):
        """Append a timed hold segment; a duration of 0 adds no segment."""
        if isinstance(duration_s, bool):
            raise ValueError("dwell duration must be a finite non-negative number of seconds")
        try:
            duration = float(duration_s)
        except (TypeError, ValueError) as exc:
            raise ValueError("dwell duration must be a finite non-negative number of seconds") from exc
        if not math.isfinite(duration) or duration < 0.0:
            raise ValueError("dwell duration must be a finite non-negative number of seconds")
        return self._append("dwell", duration)

    def prepare(self) -> "PreparedMotionProgram":
        """Plan and check the combined sequence once; a single execution may use an open path."""
        if self._sealed:
            raise StateError("motion program has already been prepared")
        if not self._commands:
            raise StateError("motion program needs at least one motion or dwell command")
        prepared = self._robot._prepare_motion_program(
            tuple(self._commands),
        )
        self._sealed = True
        return prepared


class _ConstantJointTrajectory:
    """Hold the seven-axis target constant for a finite period."""

    def __init__(self, q, duration_s: float, sample_period_s: float):
        self._q = np.asarray(q, dtype=float).copy()
        self.duration_s = float(duration_s)
        self.sample_period_s = float(sample_period_s)

    def sample_at(self, time_s: float):
        value = float(time_s)
        if not math.isfinite(value):
            raise ValueError("trajectory sample time must be a finite number")
        if self._q.shape != (7,) or not np.all(np.isfinite(self._q)):
            raise ValueError("hold trajectory must contain finite seven-axis positions")
        zeros = np.zeros(7, dtype=float)
        return self._q.copy(), zeros.copy(), zeros


class _CompositeJointTrajectory:
    """Sample multiple planned joint trajectory segments by accumulated time."""

    def __init__(self, segments, sample_period_s: float):
        if not segments:
            raise ValueError("composite trajectory needs at least one segment with non-zero duration")
        self._segments = tuple(segments)
        self.sample_period_s = float(sample_period_s)
        self._ends = []
        self._duration_s = 0.0
        self.has_cartesian_motion = False
        self.segment_count = len(self._segments)
        for samples, duration_s, is_cartesian in self._segments:
            duration = float(duration_s)
            if not math.isfinite(duration) or duration <= 0.0:
                raise ValueError("motion segment duration must be a finite positive number")
            self._duration_s += duration
            if not math.isfinite(self._duration_s):
                raise ValueError("total motion program duration exceeds the finite numeric range")
            self._ends.append(self._duration_s)
            self.has_cartesian_motion |= bool(is_cartesian)
        self.duration_s = self._duration_s
        self.source_duration_s = self._duration_s
        self.repeat_period_s = None
        self.source_repeat_period_s = None
        self.repeats_forever = False
        self.time_scale = 1.0
        self.limit_diagnostics = None
        if len(self._segments) == 1:
            source_samples = self._segments[0][0]
            self.source_repeat_period_s = getattr(
                source_samples,
                "source_repeat_period_s",
                None,
            )
            if hasattr(source_samples, "endpoint_ramp_s"):
                self.source_duration_s = getattr(
                    source_samples,
                    "source_duration_s",
                    self._duration_s,
                )
                self.repeat_period_s = getattr(
                    source_samples,
                    "repeat_period_s",
                    None,
                )
                self.time_scale = getattr(source_samples, "time_scale", 1.0)
                self.limit_diagnostics = getattr(
                    source_samples,
                    "limit_diagnostics",
                    None,
                )
                for attribute in (
                    "endpoint_ramp_s",
                    "actual_endpoint_ramp_s",
                    "local_speed_scale_min",
                    "global_fallback_ratio",
                ):
                    if hasattr(source_samples, attribute):
                        setattr(self, attribute, getattr(source_samples, attribute))

    @property
    def path_points(self):
        """Return the geometric joint path of the contiguous motion commands; return None when dwell segments are present."""
        paths = []
        for samples, _, _ in self._segments:
            points = getattr(samples, "path_points", None)
            if points is None:
                sampler = getattr(samples, "sampler", None)
                points = getattr(sampler, "path_points", None)
            if points is None:
                return None
            points = np.asarray(points, dtype=float)
            if (
                points.ndim != 2
                or points.shape[1:] != (7,)
                or len(points) < 2
                or not np.all(np.isfinite(points))
            ):
                return None
            if paths and np.max(np.abs(paths[-1][-1] - points[0])) > 1e-6:
                return None
            paths.append(points if not paths else points[1:])
        if not paths:
            return None
        return np.concatenate(paths, axis=0)

    def __len__(self):
        return max(1, int(math.ceil(self.duration_s / self.sample_period_s))) + 1

    def __getitem__(self, index):
        if isinstance(index, slice):
            return [self[item] for item in range(*index.indices(len(self)))]
        value = int(index)
        if value < 0:
            value += len(self)
        if value < 0 or value >= len(self):
            raise IndexError("motion sequence sample index out of range")
        sample_time = min(self.duration_s, value * self.sample_period_s)
        return self.sample_at(sample_time)

    def __iter__(self):
        for index in range(len(self)):
            yield self[index]

    def sample_at(self, time_s: float):
        value = float(time_s)
        if not math.isfinite(value):
            raise ValueError("trajectory sample time must be a finite number")
        value = min(self.duration_s, max(0.0, value))
        index = bisect.bisect_right(self._ends, value)
        if index >= len(self._segments):
            index = len(self._segments) - 1
            segment_start = self._ends[index - 1] if index else 0.0
            local_time = self._ends[index] - segment_start
        else:
            segment_start = self._ends[index - 1] if index else 0.0
            local_time = value - segment_start
        samples, duration_s, _ = self._segments[index]
        return samples.sample_at(min(float(duration_s), max(0.0, local_time)))


class _RepeatingJointTrajectory:
    """Repeatedly sample a composite trajectory that is closed at both ends with a fixed period."""

    def __init__(self, trajectory: _CompositeJointTrajectory):
        self._trajectory = trajectory
        self.source_duration_s = trajectory.duration_s
        self.duration_s = math.inf
        self.sample_period_s = trajectory.sample_period_s
        self.repeat_period_s = trajectory.duration_s
        self.repeats_forever = True
        self.time_scale = 1.0
        self.limit_diagnostics = trajectory.limit_diagnostics
        self.has_cartesian_motion = trajectory.has_cartesian_motion

    def sample_at(self, time_s: float):
        value = float(time_s)
        if not math.isfinite(value):
            raise ValueError("trajectory sample time must be a finite number")
        phase = max(0.0, value) % self.repeat_period_s
        return self._trajectory.sample_at(phase)

    def copy_for_run(self):
        """Create a new periodic sampler that shares the same immutable trajectory data."""
        return _RepeatingJointTrajectory(self._trajectory)


class PreparedMotionProgram:
    """Pre-planned motion program that can be started repeatedly."""

    def __init__(
        self,
        robot: "Arm7Aix",
        planned,
        *,
        mode: str,
        task_version: int,
        config_generation: int,
        motion_id: int,
        enabled_joints: tuple[str, ...],
        start_q,
        repeat_planned=None,
        repeat_error=None,
    ):
        self._robot = robot
        self._planned = planned
        self._samples, self._sample_period_s, self.duration_s = planned
        self.mode = mode
        self._task_version = int(task_version)
        self._config_generation = int(config_generation)
        self.motion_id = int(motion_id)
        self._enabled_joints = tuple(enabled_joints)
        self._start_q = np.asarray(start_q, dtype=float).copy()
        self._repeat_planned = repeat_planned
        self._repeat_error = repeat_error
        self.segment_count = int(self._samples.segment_count)
        self.has_cartesian_motion = bool(self._samples.has_cartesian_motion)
        self._closed = self._check_closed()

    @property
    def is_closed(self) -> bool:
        """Return whether the start and end positions and velocities satisfy the conditions for cyclic execution."""
        return self._closed

    def _check_closed(self) -> bool:
        start_q, start_dq, start_ddq = self._samples.sample_at(0.0)
        end_q, end_dq, end_ddq = self._samples.sample_at(self.duration_s)
        return bool(
            np.max(np.abs(np.asarray(start_q) - np.asarray(end_q))) <= 1e-6
            and np.max(np.abs(start_dq)) <= 1e-6
            and np.max(np.abs(end_dq)) <= 1e-6
            and np.max(np.abs(start_ddq)) <= 1e-5
            and np.max(np.abs(end_ddq)) <= 1e-5
        )

    def start(self, *, repeat: bool = False, wait: bool = True):
        """Start the prepared program; when repeating, keep the settled state at each command boundary."""
        if not isinstance(repeat, bool):
            raise ValueError("repeat must be a bool")
        if not isinstance(wait, bool):
            raise ValueError("wait must be a bool")
        if repeat and self._repeat_planned is None:
            raise StateError(
                self._repeat_error
                or "continuous looping requires a closed motion path without dwell segments; add a return motion at the end of the program"
            )
        return self._robot._start_prepared_motion_program(
            self,
            repeat=repeat,
            wait=wait,
        )

    def run(self):
        """Synchronously execute the prepared program once."""
        return self.start(repeat=False, wait=True)

    def cancel(self):
        """Cancel the pending or currently running task of this plan without affecting other tasks."""
        return self._robot.cancel_motion(self)
