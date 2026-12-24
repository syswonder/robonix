# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import bisect
import functools
import hashlib
import importlib
import importlib.util
import inspect
import math
import sys
from pathlib import Path

import numpy as np


_FEEDBACK_TIMESTAMP_TOLERANCE_S = 1e-6


def _quintic_hermite_coefficients(values, first, second, interval_sizes):
    """Construct quintic Hermite interval coefficients sharing endpoint positions, velocities, and accelerations."""
    values = np.asarray(values, dtype=float)
    first = np.asarray(first, dtype=float)
    second = np.asarray(second, dtype=float)
    interval_sizes = np.asarray(interval_sizes, dtype=float)
    delta = values[1:] - values[:-1]
    c0 = values[:-1]
    c1 = first[:-1] * interval_sizes
    c2 = 0.5 * second[:-1] * interval_sizes**2
    endpoint_delta = delta - c1 - c2
    endpoint_first = first[1:] * interval_sizes - c1 - 2.0 * c2
    endpoint_second = second[1:] * interval_sizes**2 - 2.0 * c2
    coefficients = np.empty((len(interval_sizes), 6), dtype=float)
    coefficients[:, 0] = c0
    coefficients[:, 1] = c1
    coefficients[:, 2] = c2
    coefficients[:, 3] = (
        10.0 * endpoint_delta - 4.0 * endpoint_first
        + 0.5 * endpoint_second
    )
    coefficients[:, 4] = (
        -15.0 * endpoint_delta + 7.0 * endpoint_first
        - endpoint_second
    )
    coefficients[:, 5] = (
        6.0 * endpoint_delta - 3.0 * endpoint_first
        + 0.5 * endpoint_second
    )
    return coefficients


def _smooth_time_law_state(time_s: float, duration_s: float):
    """Seventh-order smooth time law returning progress and its first, second, and third time derivatives.

    Normalized progress is 35u^4 - 84u^5 + 70u^6 - 20u^7. Velocity, acceleration, and jerk are
    zero at the start and end, avoiding jerk jumps at phase transitions of piecewise constant-jerk curves.
    """
    duration = float(duration_s)
    if not math.isfinite(duration) or duration <= 0.0:
        raise ValueError("trajectory duration must be finite and positive")
    t = min(duration, max(0.0, float(time_s)))
    if t <= 0.0:
        return 0.0, 0.0, 0.0, 0.0
    if t >= duration:
        return 1.0, 0.0, 0.0, 0.0

    u = t / duration
    one_minus_u = 1.0 - u
    progress = u**4 * (35.0 + u * (-84.0 + u * (70.0 - 20.0 * u)))
    rate_u = 140.0 * u**3 * one_minus_u**3
    acceleration_u = 420.0 * u**2 * one_minus_u**2 * (1.0 - 2.0 * u)
    jerk_u = 840.0 * u * one_minus_u * (1.0 - 5.0 * u + 5.0 * u**2)
    return (
        min(1.0, max(0.0, progress)),
        rate_u / duration,
        acceleration_u / duration**2,
        jerk_u / duration**3,
    )


def _natural_spline_second_derivatives(path):
    """Return knot second derivatives for a C2 natural cubic joint path."""
    count = path.shape[0]
    second = np.zeros_like(path)
    if count <= 2:
        return second
    h = 1.0 / (count - 1)
    rhs = 6.0 * (path[2:] - 2.0 * path[1:-1] + path[:-2]) / (h * h)

    # Solve the tridiagonal system of the uniform natural spline with the Thomas algorithm:
    # M[i-1] + 4 M[i] + M[i+1] = rhs[i].
    interior_count = count - 2
    c_prime = np.zeros(interior_count, dtype=float)
    d_prime = np.zeros_like(rhs)
    denominator = 4.0
    c_prime[0] = 1.0 / denominator if interior_count > 1 else 0.0
    d_prime[0] = rhs[0] / denominator
    for i in range(1, interior_count):
        denominator = 4.0 - c_prime[i - 1]
        c_prime[i] = 1.0 / denominator if i < interior_count - 1 else 0.0
        d_prime[i] = (rhs[i] - d_prime[i - 1]) / denominator
    second[-2] = d_prime[-1]
    for i in range(interior_count - 2, -1, -1):
        second[i + 1] = d_prime[i] - c_prime[i] * second[i + 2]
    return second


def _spline_value_and_derivatives(path, second, progress):
    count = path.shape[0]
    segment_count = count - 1
    h = 1.0 / segment_count
    position = min(float(segment_count), max(0.0, float(progress) * segment_count))
    segment = min(segment_count - 1, int(position))
    u = min(1.0, max(0.0, position - segment))
    one_minus_u = 1.0 - u
    q0, q1 = path[segment], path[segment + 1]
    m0, m1 = second[segment], second[segment + 1]
    value = (
        one_minus_u * q0 + u * q1
        + (h * h / 6.0) * ((one_minus_u**3 - one_minus_u) * m0 + (u**3 - u) * m1)
    )
    derivative = (q1 - q0) / h + (h / 6.0) * (
        (-3.0 * one_minus_u**2 + 1.0) * m0 + (3.0 * u**2 - 1.0) * m1
    )
    second_derivative = one_minus_u * m0 + u * m1
    return value, derivative, second_derivative


def _spline_derivative_bounds(path, second):
    """Conservative exact per-axis bounds for a natural cubic path."""
    segment_count = path.shape[0] - 1
    h = 1.0 / segment_count
    max_first = np.zeros(path.shape[1], dtype=float)
    max_second = np.zeros(path.shape[1], dtype=float)
    max_third = np.zeros(path.shape[1], dtype=float)
    for i in range(segment_count):
        q0, q1 = path[i], path[i + 1]
        m0, m1 = second[i], second[i + 1]
        first0 = (q1 - q0) / h + (h / 6.0) * (-2.0 * m0 - m1)
        first1 = (q1 - q0) / h + (h / 6.0) * (m0 + 2.0 * m1)
        max_first = np.maximum(max_first, np.maximum(np.abs(first0), np.abs(first1)))
        crossing = np.divide(m0, m0 - m1, out=np.full_like(m0, -1.0), where=np.abs(m0 - m1) > 1e-14)
        valid = (crossing > 0.0) & (crossing < 1.0)
        if np.any(valid):
            u = np.where(valid, crossing, 0.0)
            one_minus_u = 1.0 - u
            first_at_crossing = (q1 - q0) / h + (h / 6.0) * (
                (-3.0 * one_minus_u**2 + 1.0) * m0 + (3.0 * u**2 - 1.0) * m1
            )
            max_first = np.maximum(max_first, np.where(valid, np.abs(first_at_crossing), 0.0))
        max_second = np.maximum(max_second, np.maximum(np.abs(m0), np.abs(m1)))
        max_third = np.maximum(max_third, np.abs(m1 - m0) / h)
    return max_first, max_second, max_third


def _validate_spline_bounds(path, second, lower, upper):
    """Check joint bounds at knots and every interior extremum of each cubic."""
    count = path.shape[0]
    h = 1.0 / (count - 1)
    lower = np.asarray(lower, dtype=float)
    upper = np.asarray(upper, dtype=float)
    outside = np.argwhere((path < lower[None, :] - 1e-9) | (path > upper[None, :] + 1e-9))
    if outside.size:
        point, axis = (int(value) for value in outside[0])
        raise ValueError(
            f"joint limit exceeded at path point {point + 1}/{count}: joint{axis + 1}="
            f"{path[point, axis]:.6f} rad, allowed [{lower[axis]:.6f}, {upper[axis]:.6f}] rad"
        )
    for i in range(count - 1):
        q0, q1 = path[i], path[i + 1]
        m0, m1 = second[i], second[i + 1]
        # q(u) = a*u^3 + b*u^2 + c*u + d; the stationary points of q(u)
        # are where an interior extremum may occur within the interval.
        a = (h * h / 6.0) * (m1 - m0)
        b = (h * h / 2.0) * m0
        c = (q1 - q0) + (h * h / 6.0) * (-2.0 * m0 - m1)
        for axis in range(path.shape[1]):
            candidates = []
            if abs(a[axis]) <= 1e-14:
                if abs(b[axis]) > 1e-14:
                    candidates.append(-c[axis] / (2.0 * b[axis]))
            else:
                discriminant = 4.0 * b[axis] ** 2 - 12.0 * a[axis] * c[axis]
                if discriminant >= 0.0:
                    root = math.sqrt(discriminant)
                    candidates.extend(((-2.0 * b[axis] - root) / (6.0 * a[axis]), (-2.0 * b[axis] + root) / (6.0 * a[axis])))
            for u in candidates:
                if 0.0 < u < 1.0:
                    value = a[axis] * u**3 + b[axis] * u**2 + c[axis] * u + q0[axis]
                    if value < lower[axis] - 1e-9 or value > upper[axis] + 1e-9:
                        raise ValueError(
                            f"spline interpolation exceeded joint limit between path points "
                            f"{i + 1}/{count} at u={u:.6f}: joint{axis + 1}={value:.6f} rad, "
                            f"allowed [{lower[axis]:.6f}, {upper[axis]:.6f}] rad"
                        )


class JointPathTrajectory:
    """Compute joint position, velocity, and acceleration along the seventh-order smooth time law at absolute times."""

    def __init__(self, path, second, duration, count, lower, upper):
        self._path = np.asarray(path, dtype=float).copy()
        self._second = np.asarray(second, dtype=float).copy()
        self.duration_s = float(duration)
        self.sample_period_s = self.duration_s / int(count)
        self._sample_count = int(count)
        self._lower = np.asarray(lower, dtype=float)
        self._upper = np.asarray(upper, dtype=float)

    def __len__(self):
        return self._sample_count + 1

    @property
    def path_points(self):
        """Return a copy of the joint knots used for geometric path interpolation."""
        return self._path.copy()

    def sample_path(self, subdivisions: int = 4):
        """Densely sample the geometric curve for joint-limit and collision re-checks of composite paths."""
        if isinstance(subdivisions, bool) or int(subdivisions) < 1:
            raise ValueError("geometric path subdivisions must be a positive integer")
        count = int(subdivisions)
        points = []
        segment_count = self._path.shape[0] - 1
        for segment in range(segment_count):
            for subdivision in range(count):
                progress = (segment + subdivision / count) / segment_count
                position, _, _ = _spline_value_and_derivatives(
                    self._path,
                    self._second,
                    progress,
                )
                points.append(position)
        points.append(self._path[-1].copy())
        return np.asarray(points, dtype=float)

    def sample_at(self, execution_time_s):
        """Sample at the given number of seconds after motion start, returning q, dq, and ddq at that instant."""
        q, dq, ddq, _ = self.evaluate(execution_time_s)
        return q, dq, ddq

    def evaluate(self, execution_time_s):
        """Return joint position, velocity, acceleration, and jerk at the given time."""
        time_s = float(execution_time_s)
        if not math.isfinite(time_s):
            raise ValueError("trajectory sample time must be finite")
        time_s = min(self.duration_s, max(0.0, time_s))
        progress, progress_rate, progress_acceleration, progress_jerk = _smooth_time_law_state(
            time_s, self.duration_s,
        )
        position, derivative, second_derivative = _spline_value_and_derivatives(
            self._path, self._second, progress,
        )
        if time_s >= self.duration_s:
            zeros = np.zeros_like(position)
            return self._path[-1].copy(), zeros, zeros, zeros

        segment_count = self._path.shape[0] - 1
        scaled_progress = min(
            float(segment_count), max(0.0, progress * segment_count),
        )
        segment = min(segment_count - 1, int(scaled_progress))
        parameter_step = 1.0 / segment_count
        third_derivative = (
            self._second[segment + 1] - self._second[segment]
        ) / parameter_step
        position = np.clip(position, self._lower, self._upper)
        velocity = derivative * progress_rate
        acceleration = (
            second_derivative * progress_rate**2
            + derivative * progress_acceleration
        )
        jerk = (
            third_derivative * progress_rate**3
            + 3.0 * second_derivative * progress_rate * progress_acceleration
            + derivative * progress_jerk
        )
        return position, velocity, acceleration, jerk

    def __call__(self, execution_time_s):
        """Return joint position, velocity, acceleration, and jerk when called as a time sampler."""
        return self.evaluate(execution_time_s)

    def __getitem__(self, index):
        if isinstance(index, slice):
            return [self[item] for item in range(*index.indices(len(self)))]
        index = int(index)
        if index < 0:
            index += len(self)
        if index < 0 or index >= len(self):
            raise IndexError(index)
        return self.sample_at(min(self.duration_s, index * self.sample_period_s))

    def __iter__(self):
        for index in range(len(self)):
            yield self[index]


class LocallyAdaptiveTrajectorySamples:
    """Bounded trajectory sampler that adjusts speed in regions where local dynamics exceed limits."""

    def __init__(
        self,
        sampler,
        source_duration_s,
        control_period_s,
        *,
        repeat_period_s=None,
        check_period_s=0.002,
    ):
        duration = float(source_duration_s)
        control_period = float(control_period_s)
        check_period = float(check_period_s)
        if not callable(sampler):
            raise TypeError("locally adaptive trajectory requires a callable time sampler")
        if not math.isfinite(duration) or duration <= 0.0:
            raise ValueError("locally adaptive trajectory duration must be a finite positive number")
        if not math.isfinite(control_period) or control_period <= 0.0:
            raise ValueError("locally adaptive trajectory control period must be a finite positive number")
        if not math.isfinite(check_period) or check_period <= 0.0:
            raise ValueError("locally adaptive trajectory check period must be a finite positive number")

        self.sampler = sampler
        self.control_period_s = control_period
        self.check_period_s = check_period
        self._source_duration_s = duration
        self.source_repeat_period_s = None
        self._repeat_cycles = 1
        self._periodic = repeat_period_s is not None
        if self._periodic:
            source_period = float(repeat_period_s)
            if not math.isfinite(source_period) or source_period <= 0.0:
                raise ValueError("locally adaptive period must be a finite positive number")
            cycles = round(duration / source_period)
            if cycles < 1 or not math.isclose(
                duration, cycles * source_period, rel_tol=1e-9, abs_tol=1e-9,
            ):
                raise ValueError("locally adaptive period must divide the total trajectory duration evenly")
            self.source_repeat_period_s = source_period
            self._repeat_cycles = int(cycles)
            profile_duration = source_period
        else:
            profile_duration = duration

        self._profile_duration_s = profile_duration
        intervals = int(math.ceil(profile_duration / check_period))
        self._profile_intervals = min(20000, max(128, intervals))
        self._profile_step_s = profile_duration / self._profile_intervals
        self._profile_factors = np.ones(self._profile_intervals + 1, dtype=float)
        self._profile_first = np.zeros_like(self._profile_factors)
        self._profile_second = np.zeros_like(self._profile_factors)
        self._profile_coefficients = np.zeros(
            (self._profile_intervals, 6), dtype=float,
        )
        self._source_grid = None
        self._execution_grid = None
        self._execution_duration_s = 0.0
        self._global_speed_scale = 1.0
        self.repeat_period_s = None
        self.duration_s = 0.0
        self.sample_period_s = control_period
        self.time_scale = 1.0
        self.limit_diagnostics = None
        self.retiming_diagnostics = None
        self._cancel_check = None
        self._refresh_profile_interpolation()
        self._rebuild_time_map()

    @property
    def path_points(self):
        """Forward the underlying geometric path knots for periodic motion reuse and safety checks."""
        path = getattr(self.sampler, "path_points", None)
        if path is None:
            return None
        return np.asarray(path, dtype=float).copy()

    @property
    def source_duration_s(self):
        """Return the full trajectory duration after local retiming."""
        return self.duration_s

    @property
    def period_s(self):
        """Return the period duration after local retiming; for a non-periodic trajectory return the full duration."""
        return self.repeat_period_s or self.duration_s

    def sample_path(self, subdivisions=4):
        """Forward the underlying geometric path sampling interface."""
        sample_path = getattr(self.sampler, "sample_path", None)
        if not callable(sample_path):
            raise ValueError("underlying trajectory does not support geometric path sampling")
        return sample_path(subdivisions=subdivisions)

    def _profile(self, source_time_s):
        profile_duration = self._profile_duration_s
        if self._periodic:
            source_time = float(source_time_s) % profile_duration
        else:
            source_time = min(profile_duration, max(0.0, float(source_time_s)))

        scaled = source_time / self._profile_step_s
        index = min(self._profile_intervals - 1, max(0, int(scaled)))
        phase = min(1.0, max(0.0, scaled - index))
        coefficients = self._profile_coefficients[index]
        factor = coefficients[0] + phase * (
            coefficients[1] + phase * (
                coefficients[2] + phase * (
                    coefficients[3] + phase * (
                        coefficients[4] + phase * coefficients[5]
                    )
                )
            )
        )
        factor_first = (
            coefficients[1] + phase * (
                2.0 * coefficients[2] + phase * (
                    3.0 * coefficients[3] + phase * (
                        4.0 * coefficients[4] + phase * 5.0 * coefficients[5]
                    )
                )
            )
        ) / self._profile_step_s
        factor_second = (
            2.0 * coefficients[2] + phase * (
                6.0 * coefficients[3] + phase * (
                    12.0 * coefficients[4] + phase * 20.0 * coefficients[5]
                )
            )
        ) / self._profile_step_s**2
        return factor, factor_first, factor_second

    def _profile_many(self, source_times_s):
        """Batch-compute local speed factors and their first and second derivatives."""
        source_times = np.asarray(source_times_s, dtype=float).reshape(-1)
        if self._periodic:
            source_times = np.mod(source_times, self._profile_duration_s)
        else:
            source_times = np.clip(source_times, 0.0, self._profile_duration_s)
        scaled = source_times / self._profile_step_s
        indices = np.floor(scaled).astype(int)
        indices = np.clip(indices, 0, self._profile_intervals - 1)
        phase = np.clip(scaled - indices, 0.0, 1.0)
        coefficients = self._profile_coefficients[indices]
        factor = coefficients[:, 0] + phase * (
            coefficients[:, 1] + phase * (
                coefficients[:, 2] + phase * (
                    coefficients[:, 3] + phase * (
                        coefficients[:, 4] + phase * coefficients[:, 5]
                    )
                )
            )
        )
        factor_first = (
            coefficients[:, 1] + phase * (
                2.0 * coefficients[:, 2] + phase * (
                    3.0 * coefficients[:, 3] + phase * (
                        4.0 * coefficients[:, 4]
                        + phase * 5.0 * coefficients[:, 5]
                    )
                )
            )
        ) / self._profile_step_s
        factor_second = (
            2.0 * coefficients[:, 2] + phase * (
                6.0 * coefficients[:, 3] + phase * (
                    12.0 * coefficients[:, 4]
                    + phase * 20.0 * coefficients[:, 5]
                )
            )
        ) / self._profile_step_s**2
        return factor, factor_first, factor_second

    def _refresh_profile_interpolation(self):
        """Build a C2-continuous quintic speed-factor curve from shared first and second derivatives."""
        values = self._profile_factors
        step = self._profile_step_s

        if self._periodic:
            unique = values[:-1]
            first = (np.roll(unique, -1) - np.roll(unique, 1)) / (2.0 * step)
            second = (
                np.roll(unique, -1) - 2.0 * unique + np.roll(unique, 1)
            ) / step**2
            self._profile_first[:-1] = first
            self._profile_second[:-1] = second
            self._profile_first[-1] = first[0]
            self._profile_second[-1] = second[0]
        else:
            first = np.gradient(values, step, edge_order=2)
            second = np.gradient(first, step, edge_order=2)
            first[[0, -1]] = 0.0
            second[[0, -1]] = 0.0
            self._profile_first[:] = first
            self._profile_second[:] = second

        phases = np.asarray((0.25, 0.5, 0.75), dtype=float)[None, :]
        for _ in range(10):
            self._build_profile_coefficients()
            coefficients = self._profile_coefficients
            sampled = (
                coefficients[:, 0, None]
                + phases * (
                    coefficients[:, 1, None]
                    + phases * (
                        coefficients[:, 2, None]
                        + phases * (
                            coefficients[:, 3, None]
                            + phases * (
                                coefficients[:, 4, None]
                                + phases * coefficients[:, 5, None]
                            )
                        )
                    )
                )
            )
            lower = np.minimum(values[:-1], values[1:])[:, None] - 1e-10
            upper = np.maximum(values[:-1], values[1:])[:, None] + 1e-10
            outside = np.any((sampled < lower) | (sampled > upper), axis=1)
            if not np.any(outside):
                return
            nodes = np.flatnonzero(outside)
            self._profile_first[nodes] *= 0.5
            self._profile_first[nodes + 1] *= 0.5
            self._profile_second[nodes] *= 0.5
            self._profile_second[nodes + 1] *= 0.5

        # For extreme envelopes, fall back to shared zero derivatives to avoid speed-factor spikes at cell boundaries.
        self._profile_first.fill(0.0)
        self._profile_second.fill(0.0)
        self._build_profile_coefficients()

    def _build_profile_coefficients(self):
        """Generate quintic Hermite coefficients from the first and second derivatives shared by each knot."""
        step = self._profile_step_s
        values = self._profile_factors
        first = self._profile_first
        second = self._profile_second
        steps = np.full(self._profile_intervals, step)
        self._profile_coefficients[:] = _quintic_hermite_coefficients(
            values,
            first,
            second,
            steps,
        )

    def _rebuild_time_map(self):
        profile_duration = self._profile_duration_s
        count = max(512, self._profile_intervals * 4)
        source_grid = np.linspace(0.0, profile_duration, count + 1)
        factors, factor_first, _ = self._profile_many(source_grid)
        factors = np.maximum(factors, 0.05)
        inverse_rate = 1.0 / factors
        increments = np.diff(source_grid)
        execution_grid = np.r_[
            0.0,
            np.cumsum(0.5 * (inverse_rate[:-1] + inverse_rate[1:]) * increments),
        ]
        self._inverse_coefficients = _quintic_hermite_coefficients(
            source_grid,
            factors,
            factors * factor_first,
            np.diff(execution_grid),
        )
        period = float(execution_grid[-1])
        self._source_grid = source_grid
        self._execution_grid = execution_grid
        self._execution_duration_s = period
        if self._periodic:
            self.repeat_period_s = period / self._global_speed_scale
            self.duration_s = self.repeat_period_s * self._repeat_cycles
        else:
            self.repeat_period_s = None
            self.duration_s = period / self._global_speed_scale
        self.time_scale = self._global_speed_scale
        self._intervals = max(1, int(math.ceil(self.duration_s / self.sample_period_s)))

    def scale_time(self, speed_scale):
        """Stretch execution time by a uniform factor without changing the trajectory geometry."""
        scale = float(speed_scale)
        if not math.isfinite(scale) or not 0.0 < scale <= 1.0:
            raise ValueError("uniform time scale must be a finite number in (0, 1]")
        self._global_speed_scale *= scale
        self._rebuild_time_map()

    @property
    def minimum_local_speed_scale(self):
        """Return the minimum current local speed factor for diagnostic display."""
        return float(np.min(self._profile_factors) * self._global_speed_scale)

    def source_time_at(self, execution_time_s):
        """Map locally retimed execution time back to original trajectory time."""
        value = max(0.0, float(execution_time_s)) * self._global_speed_scale
        if self._periodic:
            cycle = int(value // self._execution_duration_s)
            phase = value - cycle * self._execution_duration_s
            if phase >= self._execution_duration_s:
                cycle += 1
                phase = 0.0
            source_phase = self._source_time_from_phase(phase)
            return cycle * self.source_repeat_period_s + source_phase
        value = min(self._execution_duration_s, value)
        return self._source_time_from_phase(value)

    def source_time_at_many(self, execution_times_s):
        """Batch-map execution instants back to source trajectory time."""
        values = np.maximum(
            np.asarray(execution_times_s, dtype=float).reshape(-1),
            0.0,
        ) * self._global_speed_scale
        if self._periodic:
            cycles = np.floor(values / self._execution_duration_s).astype(np.int64)
            phases = values - cycles * self._execution_duration_s
        else:
            cycles = np.zeros(values.shape, dtype=np.int64)
            phases = np.minimum(values, self._execution_duration_s)
        phases = np.clip(phases, 0.0, self._execution_duration_s)
        indices = np.searchsorted(self._execution_grid, phases, side="right") - 1
        indices = np.clip(indices, 0, len(self._execution_grid) - 2)
        interval = self._execution_grid[indices + 1] - self._execution_grid[indices]
        phase = np.clip(
            (phases - self._execution_grid[indices]) / interval,
            0.0,
            1.0,
        )
        coefficients = self._inverse_coefficients[indices]
        source_phase = coefficients[:, 0] + phase * (
            coefficients[:, 1] + phase * (
                coefficients[:, 2] + phase * (
                    coefficients[:, 3] + phase * (
                        coefficients[:, 4] + phase * coefficients[:, 5]
                    )
                )
            )
        )
        if self._periodic:
            source_phase += cycles * self.source_repeat_period_s
        return source_phase

    def _source_time_from_phase(self, execution_phase_s):
        """Invert the quintic polynomial with shared endpoint derivatives to recover source trajectory time."""
        phase = min(
            float(self._execution_grid[-1]),
            max(0.0, float(execution_phase_s)),
        )
        if phase >= self._execution_grid[-1]:
            return float(self._source_grid[-1])
        index = int(np.searchsorted(self._execution_grid, phase, side="right") - 1)
        index = min(max(index, 0), len(self._execution_grid) - 2)
        interval = float(self._execution_grid[index + 1] - self._execution_grid[index])
        phase_in_interval = (phase - self._execution_grid[index]) / interval
        coefficients = self._inverse_coefficients[index]
        return float(
            coefficients[0] + phase_in_interval * (
                coefficients[1] + phase_in_interval * (
                    coefficients[2] + phase_in_interval * (
                        coefficients[3] + phase_in_interval * (
                            coefficients[4] + phase_in_interval * coefficients[5]
                        )
                    )
                )
            )
        )

    def reduce_speed_at(self, source_times, target_scales):
        """Set local absolute speed caps and propagate them over the feasible joint acceleration and deceleration distance."""
        times = np.asarray(source_times, dtype=float).reshape(-1)
        scales = np.asarray(target_scales, dtype=float).reshape(-1)
        if times.shape != scales.shape:
            raise ValueError("local slowdown positions and factors must have the same count")
        if not len(times):
            return

        for center, scale in zip(times, scales):
            if not math.isfinite(float(center)) or not math.isfinite(float(scale)):
                continue
            center = float(center)
            scale = float(np.clip(scale, 0.05, 1.0))
            if self._periodic:
                center %= self._profile_duration_s
                coordinate = center / self._profile_step_s
                left = int(math.floor(coordinate)) % self._profile_intervals
                right = (left + 1) % self._profile_intervals
            else:
                center = float(np.clip(center, 0.0, self._profile_duration_s))
                coordinate = center / self._profile_step_s
                left = min(self._profile_intervals, int(math.floor(coordinate)))
                right = min(self._profile_intervals, left + 1)
            self._profile_factors[left] = min(self._profile_factors[left], scale)
            self._profile_factors[right] = min(self._profile_factors[right], scale)

        self._profile_factors[:] = np.clip(self._profile_factors, 0.05, 1.0)

        if self._periodic:
            seam = min(self._profile_factors[0], self._profile_factors[-1])
            self._profile_factors[0] = seam
            self._profile_factors[-1] = seam
        else:
            # Keep the trajectory start and end mapping unchanged; the original time law still handles start/stop smoothing.
            self._profile_factors[0] = 1.0
            self._profile_factors[-1] = 1.0
        self._refresh_profile_interpolation()
        self._rebuild_time_map()

    def propagate_speed_caps(self, max_factor_rates):
        """Propagate the speed constraint forward and backward under the factor rate limit."""
        rates = np.asarray(max_factor_rates, dtype=float).reshape(-1)
        if rates.shape != self._profile_factors.shape:
            raise ValueError("speed factor rates must match the number of speed envelope knots")
        rates = np.maximum(0.0, np.nan_to_num(
            rates, nan=0.0, posinf=1e6, neginf=0.0,
        ))
        values = self._profile_factors
        step = self._profile_step_s
        intervals = self._profile_intervals
        if self._periodic:
            values[-1] = values[0]
            for _ in range(4):
                for index in range(1, intervals):
                    values[index] = min(
                        values[index], values[index - 1] + rates[index - 1] * step,
                    )
                values[0] = min(values[0], values[-2] + rates[-2] * step)
                for index in range(intervals - 1, 0, -1):
                    values[index] = min(
                        values[index], values[index + 1] + rates[index] * step,
                    )
                values[-1] = values[0]
        else:
            values[0] = 1.0
            values[-1] = 1.0
            for index in range(1, intervals):
                values[index] = min(
                    values[index], values[index - 1] + rates[index - 1] * step,
                )
            for index in range(intervals - 1, 0, -1):
                values[index] = min(
                    values[index], values[index + 1] + rates[index] * step,
                )
        self._refresh_profile_interpolation()
        self._rebuild_time_map()

    def _factor_rate_limits(
        self, acceleration_limits, *, speed_scale=1.0, margin=1.0,
        cancel_check=None,
    ):
        """Batch-compute the speed factor rate limits that satisfy the joint acceleration limits."""
        limits = np.asarray(acceleration_limits, dtype=float)
        global_scale = max(float(speed_scale), 1e-9)
        source_times = np.linspace(
            0.0,
            self._profile_duration_s,
            self._profile_intervals + 1,
        )
        if cancel_check is not None:
            cancel_check()
        _, velocity, acceleration, _ = _sample_joint_trajectory_many(
            self.sampler,
            source_times,
        )
        velocity = np.abs(velocity)
        acceleration = np.abs(acceleration)
        factors = np.maximum(self._profile_factors, 0.05)
        budget = (
            limits[None, :] / (global_scale**2 * float(margin))
            - acceleration * factors[:, None]**2
        )
        denominator = velocity * factors[:, None]
        active = denominator > 1e-9
        axis_rates = np.divide(
            budget,
            denominator,
            out=np.full_like(budget, np.inf),
            where=active,
        )
        rates = np.min(axis_rates, axis=1)
        rates[~np.any(active, axis=1)] = 1e6
        rates = np.maximum(0.0, np.nan_to_num(
            rates,
            nan=0.0,
            posinf=1e6,
            neginf=0.0,
        ))
        if self._periodic:
            rates[-1] = rates[0]
        return rates
    def _dynamic_check_times(self, duration, check_period):
        """Check times covering the uniform time grid and both sides of each local speed envelope knot."""
        intervals = min(
            50000,
            max(1, int(math.ceil(float(duration) / float(check_period)))),
        )
        regular = np.linspace(0.0, float(duration), intervals + 1)
        if self._source_grid is None or self._execution_grid is None:
            return regular

        source_nodes = np.linspace(
            0.0,
            self._profile_duration_s,
            self._profile_intervals + 1,
        )
        execution_nodes = np.interp(
            source_nodes,
            self._source_grid,
            self._execution_grid,
        ) / max(self._global_speed_scale, 1e-9)
        epsilon = min(float(check_period) * 0.05, self._profile_step_s * 0.05)
        interior = execution_nodes[1:-1]
        left = np.maximum(0.0, interior - epsilon)
        right = np.minimum(float(duration), interior + epsilon)
        extras = [regular, left, right]
        if self._periodic and duration > 2.0 * epsilon:
            extras.extend((
                np.asarray((epsilon,)),
                np.asarray((float(duration) - epsilon,)),
            ))
        return np.unique(np.concatenate(extras))

    def adapt_to_limits(
        self,
        velocity_limits,
        acceleration_limits,
        jerk_limits,
        *,
        speed_scale=1.0,
        margin=1.02,
        max_passes=6,
        cancel_check=None,
    ):
        """Batch-check trajectory dynamic constraints and locally adjust speed in exceeding intervals."""
        velocity_limits = np.asarray(velocity_limits, dtype=float)
        acceleration_limits = np.asarray(acceleration_limits, dtype=float)
        jerk_limits = np.asarray(jerk_limits, dtype=float)
        speed_scale = float(speed_scale)
        if any(values.shape != (7,) for values in (
            velocity_limits, acceleration_limits, jerk_limits,
        )):
            raise ValueError("each joint dynamic limit must contain seven values")

        check_period = min(self.check_period_s, self.control_period_s * 0.5)
        for _ in range(int(max_passes)):
            check_duration = (
                self.repeat_period_s if self._periodic else self.duration_s
            )
            check_times = self._dynamic_check_times(check_duration, check_period)
            violation_times = []
            target_caps = []
            maximum_ratio = 1.0
            for start in range(0, len(check_times), 1024):
                if cancel_check is not None:
                    cancel_check()
                times = check_times[start:start + 1024]
                _, dq, ddq, jerk = self.evaluate_many(times)
                velocity_ratio = (
                    np.abs(dq) * speed_scale * margin / velocity_limits
                )
                acceleration_ratio = (
                    np.abs(ddq) * speed_scale**2 * margin
                    / acceleration_limits
                )
                jerk_ratio = (
                    np.abs(jerk) * speed_scale**3 * margin / jerk_limits
                )
                ratios = np.maximum(
                    np.max(velocity_ratio, axis=1),
                    np.maximum(
                        np.sqrt(np.max(acceleration_ratio, axis=1)),
                        np.cbrt(np.max(jerk_ratio, axis=1)),
                    ),
                )
                maximum_ratio = max(maximum_ratio, float(np.max(ratios)))
                violating = np.flatnonzero(ratios > 1.0)
                if not len(violating):
                    continue
                velocity_peak = np.max(velocity_ratio[violating], axis=1)
                acceleration_peak = np.max(
                    acceleration_ratio[violating],
                    axis=1,
                )
                jerk_peak = np.max(jerk_ratio[violating], axis=1)
                relative_scale = np.minimum.reduce((
                    0.90 / np.maximum(velocity_peak, 1e-12),
                    np.sqrt(0.90 / np.maximum(acceleration_peak, 1e-12)),
                    np.cbrt(0.90 / np.maximum(jerk_peak, 1e-12)),
                ))
                source_times = self.source_time_at_many(times[violating])
                if self._periodic:
                    source_times = np.mod(
                        source_times,
                        self.source_repeat_period_s,
                    )
                current_factors = np.maximum(
                    self._profile_many(source_times)[0],
                    0.05,
                )
                violation_times.extend(source_times.tolist())
                target_caps.extend(np.maximum(
                    0.05,
                    current_factors * np.minimum(0.90, relative_scale),
                ).tolist())

            if maximum_ratio <= 1.0:
                self.retiming_diagnostics = self._make_retiming_diagnostics(
                    velocity_limits,
                    acceleration_limits,
                    jerk_limits,
                    speed_scale=speed_scale,
                    margin=margin,
                )
                return 1.0
            if not violation_times:
                break

            bin_count = min(512, self._profile_intervals)
            bin_scales = np.ones(bin_count, dtype=float)
            source_duration = self._profile_duration_s
            source_times = np.asarray(violation_times, dtype=float)
            targets = np.asarray(target_caps, dtype=float)
            indices = np.minimum(
                bin_count - 1,
                (source_times / source_duration * bin_count).astype(int),
            )
            np.minimum.at(bin_scales, indices, targets)
            active = np.flatnonzero(bin_scales < 1.0)
            if not len(active):
                break
            centers = (active + 0.5) * source_duration / bin_count
            self.reduce_speed_at(centers, bin_scales[active])
            rates = self._factor_rate_limits(
                acceleration_limits,
                speed_scale=speed_scale * self._global_speed_scale,
                margin=margin,
                cancel_check=cancel_check,
            )
            self.propagate_speed_caps(rates)

        check_duration = (
            self.repeat_period_s if self._periodic else self.duration_s
        )
        check_times = self._dynamic_check_times(
            check_duration,
            check_period,
        )
        maximum_ratio = 1.0
        for start in range(0, len(check_times), 1024):
            if cancel_check is not None:
                cancel_check()
            _, dq, ddq, jerk = self.evaluate_many(
                check_times[start:start + 1024]
            )
            velocity_ratio = (
                np.abs(dq) * speed_scale * margin / velocity_limits
            )
            acceleration_ratio = (
                np.abs(ddq) * speed_scale**2 * margin
                / acceleration_limits
            )
            jerk_ratio = np.abs(jerk) * speed_scale**3 * margin / jerk_limits
            ratios = np.maximum(
                np.max(velocity_ratio, axis=1),
                np.maximum(
                    np.sqrt(np.max(acceleration_ratio, axis=1)),
                    np.cbrt(np.max(jerk_ratio, axis=1)),
                ),
            )
            maximum_ratio = max(maximum_ratio, float(np.max(ratios)))
        self.retiming_diagnostics = self._make_retiming_diagnostics(
            velocity_limits,
            acceleration_limits,
            jerk_limits,
            speed_scale=speed_scale,
            margin=margin,
            required_additional_scale=maximum_ratio,
        )
        return maximum_ratio
    def _make_retiming_diagnostics(
        self,
        velocity_limits,
        acceleration_limits,
        jerk_limits,
        *,
        speed_scale,
        margin,
        required_additional_scale=1.0,
    ):
        """Batch-scan dynamic constraints and record the tightest constraint and the time it occurs."""
        duration = self.repeat_period_s if self._periodic else self.duration_s
        period = min(self.check_period_s, self.control_period_s * 0.5)
        check_times = self._dynamic_check_times(duration, period)
        maximum_ratio = 0.0
        limiting = None
        metrics = (
            ("velocity", velocity_limits, 1, speed_scale),
            ("acceleration", acceleration_limits, 2, speed_scale**2),
            ("jerk", jerk_limits, 3, speed_scale**3),
        )
        for start in range(0, len(check_times), 1024):
            if self._cancel_check is not None:
                self._cancel_check()
            times = check_times[start:start + 1024]
            _, dq, ddq, jerk = self.evaluate_many(times)
            values_by_name = {
                "velocity": np.abs(dq),
                "acceleration": np.abs(ddq),
                "jerk": np.abs(jerk),
            }
            for name, limits, power, scale in metrics:
                actual = values_by_name[name] * scale
                ratios = actual * margin / limits
                pace_ratios = ratios ** (1.0 / power)
                flat_index = int(np.argmax(pace_ratios))
                row, axis = np.unravel_index(flat_index, pace_ratios.shape)
                ratio = float(pace_ratios[row, axis])
                if ratio > maximum_ratio:
                    execution_time = float(times[row])
                    source_time = float(
                        self.source_time_at_many((execution_time,))[0]
                    )
                    limiting = {
                        "constraint": name,
                        "joint": int(axis) + 1,
                        "execution_time_s": execution_time,
                        "source_time_s": source_time,
                        "actual": float(actual[row, axis]),
                        "limit": float(limits[axis]),
                        "ratio": float(ratios[row, axis]),
                    }
                    maximum_ratio = ratio
        return {
            "limiting": limiting,
            "duration_s": float(self.duration_s),
            "local_minimum_speed_scale": float(
                self.minimum_local_speed_scale
            ),
            "global_speed_scale": float(self._global_speed_scale),
            "required_additional_scale": float(required_additional_scale),
            "maximum_pace_ratio": float(maximum_ratio),
        }
    def evaluate(self, execution_time_s):
        """Return joint position, velocity, acceleration, and jerk after local time mapping."""
        source_time = self.source_time_at(execution_time_s)
        if self._periodic:
            phase = source_time % self.source_repeat_period_s
        else:
            phase = min(self._source_duration_s, max(0.0, source_time))
        factor, factor_first, factor_second = self._profile(phase)
        source_velocity = factor
        source_acceleration = factor * factor_first
        source_jerk = factor * (
            factor_first**2 + factor * factor_second
        )
        global_scale = self._global_speed_scale
        source_velocity *= global_scale
        source_acceleration *= global_scale**2
        source_jerk *= global_scale**3
        values = self.sampler(source_time)
        if not isinstance(values, (tuple, list)) or len(values) != 4:
            raise ValueError("locally adaptive underlying sampler must return q, dq, ddq, and jerk")
        q, dq, ddq, jerk = tuple(np.asarray(value, dtype=float) for value in values)
        if any(
            value.shape != (7,) or not np.all(np.isfinite(value))
            for value in (q, dq, ddq, jerk)
        ):
            raise ValueError("locally adaptive underlying sampler must return finite seven-axis vectors")
        output_dq = dq * source_velocity
        output_ddq = ddq * source_velocity**2 + dq * source_acceleration
        output_jerk = (
            jerk * source_velocity**3
            + 3.0 * ddq * source_velocity * source_acceleration
            + dq * source_jerk
        )
        return q, output_dq, output_ddq, output_jerk

    def evaluate_many(self, execution_times_s):
        """Batch-compute joint position, velocity, acceleration, and jerk after local retiming."""
        execution_times = np.asarray(execution_times_s, dtype=float).reshape(-1)
        source_times = self.source_time_at_many(execution_times)
        if self._periodic:
            phases = np.mod(source_times, self.source_repeat_period_s)
        else:
            phases = np.clip(source_times, 0.0, self._source_duration_s)
        factor, factor_first, factor_second = self._profile_many(phases)
        global_scale = self._global_speed_scale
        source_velocity = factor * global_scale
        source_acceleration = factor * factor_first * global_scale**2
        source_jerk = (
            factor * (factor_first**2 + factor * factor_second)
            * global_scale**3
        )
        q, dq, ddq, jerk = _sample_joint_trajectory_many(
            self.sampler,
            source_times,
        )
        output_dq = dq * source_velocity[:, None]
        output_ddq = (
            ddq * source_velocity[:, None]**2
            + dq * source_acceleration[:, None]
        )
        output_jerk = (
            jerk * source_velocity[:, None]**3
            + 3.0 * ddq * (
                source_velocity * source_acceleration
            )[:, None]
            + dq * source_jerk[:, None]
        )
        return q, output_dq, output_ddq, output_jerk

    def __call__(self, execution_time_s):
        """Sample by time and return four seven-axis state vectors."""
        return self.evaluate(execution_time_s)

    def sample_at(self, execution_time_s):
        """Sample position, velocity, and acceleration at the actual elapsed time."""
        q, dq, ddq, _ = self.evaluate(execution_time_s)
        return q, dq, ddq

    def __len__(self):
        return self._intervals + 1

    def __getitem__(self, index):
        if isinstance(index, slice):
            return [self[item] for item in range(*index.indices(len(self)))]
        index = int(index)
        if index < 0:
            index += len(self)
        if index < 0 or index >= len(self):
            raise IndexError(index)
        return self.sample_at(min(self.duration_s, index * self.sample_period_s))

    def __iter__(self):
        for index in range(len(self)):
            yield self[index]


class BidirectionalJointPathSampler:
    """Generate a round-trip cycle from a one-way plan, keeping derivatives continuous at the turnaround points."""

    def __init__(self, trajectory):
        if not callable(trajectory):
            raise TypeError("round-trip sampler requires a callable one-way trajectory")
        self._trajectory = trajectory
        self._path = getattr(trajectory, "path_points", None)
        self._one_way_duration_s = float(trajectory.duration_s)
        if not math.isfinite(self._one_way_duration_s) or self._one_way_duration_s <= 0.0:
            raise ValueError("one-way trajectory duration must be a finite positive number")
        self.period_s = 2.0 * self._one_way_duration_s

    @property
    def path_points(self):
        """Return the one-way path knots for periodic path checks."""
        if self._path is None:
            return None
        return np.asarray(self._path, dtype=float).copy()

    def sample_path(self, subdivisions=4):
        """Return the geometric samples of the one-way path with the reverse path appended."""
        sample_path = getattr(self._trajectory, "sample_path", None)
        if not callable(sample_path):
            raise ValueError("underlying trajectory does not support geometric path sampling")
        path = np.asarray(sample_path(subdivisions=subdivisions), dtype=float)
        return np.vstack((path, path[-2::-1]))

    def __call__(self, time_s):
        """Return joint position, velocity, acceleration, and jerk of the round-trip cycle at the given time."""
        time_value = float(time_s)
        if not math.isfinite(time_value):
            raise ValueError("sample time must be a finite number")

        phase = time_value % self.period_s
        returning = phase > self._one_way_duration_s
        one_way_time = (
            self.period_s - phase if returning else phase
        )
        values = self._trajectory(one_way_time)
        if not isinstance(values, (tuple, list)) or len(values) != 4:
            raise ValueError("one-way trajectory must return q, dq, ddq, and jerk")
        position, velocity, acceleration, jerk = tuple(
            np.asarray(value, dtype=float) for value in values
        )
        if returning:
            velocity = -velocity
            jerk = -jerk
        return position, velocity, acceleration, jerk


def _plan_joint_path(
    path, limits, period, minimum_duration, lower, upper, *, cancel_check=None,
    output_velocity_fn=None, output_speed_limit=None, allow_speed_adaptation=True,
):
    q = np.asarray(path, dtype=float)
    if q.ndim != 2 or q.shape[0] < 2 or q.shape[1] == 0:
        raise ValueError("joint path must contain at least two joint vectors")
    if not np.all(np.isfinite(q)):
        raise ValueError("joint path must contain only finite values")
    if len(limits) != q.shape[1]:
        raise ValueError("joint path limits must match the number of joints")
    if not math.isfinite(float(period)) or period <= 0.0:
        raise ValueError("trajectory period must be positive and finite")
    if not math.isfinite(float(minimum_duration)) or minimum_duration <= 0.0:
        raise ValueError("minimum trajectory duration must be positive and finite")
    if not isinstance(allow_speed_adaptation, bool):
        raise ValueError("allow_speed_adaptation must be a bool")
    vlim = np.asarray([float(item["velocity"]) for item in limits])
    alim = np.asarray([float(item["acceleration"]) for item in limits])
    jlim = np.asarray([float(item["jerk"]) for item in limits])
    if np.any(~np.isfinite(vlim)) or np.any(~np.isfinite(alim)) or np.any(~np.isfinite(jlim)) or np.any(vlim <= 0.0) or np.any(alim <= 0.0) or np.any(jlim <= 0.0):
        raise ValueError("joint velocity, acceleration, and jerk limits must be positive and finite")

    second = _natural_spline_second_derivatives(q)
    _validate_spline_bounds(q, second, lower, upper)
    # Estimate the base duration from typical path intervals; joint paths can handle local dynamic peaks
    # through the later speed envelope, while Cartesian paths use allow_speed_adaptation to decide whether
    # to adjust or reject when limits are exceeded.
    template = JointPathTrajectory(q, second, 1.0, 1, lower, upper)
    normalized_times = np.linspace(0.0, 1.0, max(257, 16 * len(q)))
    local_durations = np.empty(len(normalized_times), dtype=float)
    sampled_positions = [] if output_velocity_fn is not None else None
    sampled_velocities = [] if output_velocity_fn is not None else None
    for index, normalized_time in enumerate(normalized_times):
        if cancel_check is not None:
            cancel_check()
        position, dq, ddq, jerk = template.evaluate(float(normalized_time))
        if sampled_positions is not None:
            sampled_positions.append(position)
            sampled_velocities.append(dq)
        local_durations[index] = max(
            float(np.max(np.abs(dq) / vlim)),
            math.sqrt(float(np.max(np.abs(ddq) / alim))),
            float(np.cbrt(np.max(np.abs(jerk) / jlim))),
        )
    duration_estimate = (
        float(np.max(local_durations))
        if len(q) == 2 else
        float(np.quantile(local_durations, 0.75))
    )
    preferred_duration = None
    if output_velocity_fn is not None and output_speed_limit is not None:
        speed_limit = float(output_speed_limit)
        if not math.isfinite(speed_limit) or speed_limit <= 0.0:
            raise ValueError("output speed limit must be a finite positive number")
        output_velocities = np.asarray(
            output_velocity_fn(
                np.asarray(sampled_positions, dtype=float),
                np.asarray(sampled_velocities, dtype=float),
            ),
            dtype=float,
        )
        if (
            output_velocities.ndim != 2
            or output_velocities.shape[0] != len(normalized_times)
            or not np.all(np.isfinite(output_velocities))
        ):
            raise ValueError("output velocity function returned invalid data")
        unit_peak_speed = float(
            np.max(np.linalg.norm(output_velocities, axis=1))
        )
        if unit_peak_speed > 1e-9:
            # First determine the base duration from the requested Cartesian speed limit; the caller decides later whether automatic speed adaptation is allowed.
            preferred_duration = unit_peak_speed / (speed_limit * 0.98)

    if preferred_duration is None:
        duration = max(
            float(minimum_duration),
            duration_estimate * 1.02,
            float(period) * 10.0,
        )
    else:
        duration = max(
            float(minimum_duration),
            preferred_duration,
            float(period) * 10.0,
        )

    if len(q) == 2 and output_velocity_fn is None:
        # A two-endpoint joint path is linear and only needs overall time scaling; a local speed envelope
        # would create new jerk peaks from tiny start changes and wrongly slow the whole motion down.
        for _ in range(8 if allow_speed_adaptation else 1):
            if cancel_check is not None:
                cancel_check()
            count = max(1, int(math.ceil(duration / period)))
            trajectory = JointPathTrajectory(
                q, second, duration, count, lower, upper,
            )
            adaptive = LocallyAdaptiveTrajectorySamples(
                trajectory,
                duration,
                period,
                check_period_s=min(0.002, period * 0.5),
            )
            adaptive._cancel_check = cancel_check
            remaining_scale = adaptive.adapt_to_limits(
                vlim,
                alim,
                jlim,
                margin=1.02,
                max_passes=0,
                cancel_check=cancel_check,
            )
            if remaining_scale <= 1.0 + 1e-6:
                return adaptive, adaptive.sample_period_s, adaptive.duration_s
            if not allow_speed_adaptation:
                diagnostics = adaptive.retiming_diagnostics or {}
                limiting = diagnostics.get("limiting") or {}
                constraint = limiting.get("constraint", "joint dynamics")
                joint = limiting.get("joint")
                actual = limiting.get("actual")
                limit = limiting.get("limit")
                detail = (
                    f"joint{joint} {constraint}={actual:.4g}/{limit:.4g}"
                    if joint is not None and actual is not None and limit is not None
                    else str(constraint)
                )
                raise ValueError(
                    f"trajectory exceeds {detail} limit at the requested Cartesian speed; automatic slowdown is disabled, so the trajectory was not sent"
                )
            duration *= remaining_scale * 1.02

        raise ValueError(
            "two-point joint trajectory still exceeds dynamic limits after global time scaling"
        )

    for attempt in range(2):
        if cancel_check is not None:
            cancel_check()
        count = max(1, int(math.ceil(duration / period)))
        trajectory = JointPathTrajectory(q, second, duration, count, lower, upper)
        adaptive = LocallyAdaptiveTrajectorySamples(
            trajectory,
            duration,
            period,
            check_period_s=min(0.002, period * 0.5),
        )
        adaptive._cancel_check = cancel_check
        remaining_scale = 1.0
        for _ in range(8 if allow_speed_adaptation else 1):
            remaining_scale = adaptive.adapt_to_limits(
                vlim,
                alim,
                jlim,
                margin=1.02,
                max_passes=8 if allow_speed_adaptation else 0,
                cancel_check=cancel_check,
            )
            if remaining_scale <= 1.0 + 1e-6:
                return adaptive, adaptive.sample_period_s, adaptive.duration_s
            if not allow_speed_adaptation:
                diagnostics = adaptive.retiming_diagnostics or {}
                limiting = diagnostics.get("limiting") or {}
                constraint = limiting.get("constraint", "joint dynamics")
                joint = limiting.get("joint")
                actual = limiting.get("actual")
                limit = limiting.get("limit")
                detail = (
                    f"joint{joint} {constraint}={actual:.4g}/{limit:.4g}"
                    if joint is not None and actual is not None and limit is not None
                    else str(constraint)
                )
                raise ValueError(
                    f"trajectory exceeds {detail} limit at the requested Cartesian speed; automatic slowdown is disabled, so the trajectory was not sent"
                )
            # If the local envelope still exceeds limits, stretch only the same time mapping and re-check the full trajectory.
            adaptive.scale_time(1.0 / (remaining_scale * 1.02))

    for _ in range(3):
        if remaining_scale <= 1.0 + 1e-6:
            return adaptive, adaptive.sample_period_s, adaptive.duration_s
        adaptive.scale_time(1.0 / (remaining_scale * 1.02))
        remaining_scale = adaptive.adapt_to_limits(
            vlim,
            alim,
            jlim,
            margin=1.02,
            cancel_check=cancel_check,
        )

    raise ValueError(
        "joint dynamic constraints are still not satisfied after local adaptation and uniform time scaling"
    )


def plan_joint_motion(
    start,
    goal,
    limits,
    period,
    minimum_duration,
    *,
    cancel_check=None,
):
    """Plan a joint move with the shared seventh-order smooth time law."""
    start = np.asarray(start, dtype=float)
    goal = np.asarray(goal, dtype=float)
    if start.ndim != 1 or goal.shape != start.shape or not np.all(np.isfinite(start)) or not np.all(np.isfinite(goal)):
        raise ValueError("joint motion start and goal must be matching finite vectors")
    lower = np.full(start.shape, -np.inf, dtype=float)
    upper = np.full(start.shape, np.inf, dtype=float)
    return _plan_joint_path(
        np.vstack((start, goal)),
        limits,
        period,
        minimum_duration,
        lower,
        upper,
        cancel_check=cancel_check,
    )


def plan_joint_path(
    path, limits, period, minimum_duration, lower, upper, *, cancel_check=None,
    output_velocity_fn=None, output_speed_limit=None, allow_speed_adaptation=True,
):
    """Apply the shared seventh-order smooth time law to a sampled joint path."""
    return _plan_joint_path(
        path,
        limits,
        period,
        minimum_duration,
        lower,
        upper,
        cancel_check=cancel_check,
        output_velocity_fn=output_velocity_fn,
        output_speed_limit=output_speed_limit,
        allow_speed_adaptation=allow_speed_adaptation,
    )


def _savgol_filter_uniform(times, positions, window, polyorder, passes):
    """Apply a local polynomial Savitzky-Golay position filter."""
    times = np.asarray(times, dtype=float)
    source = np.asarray(positions, dtype=float)
    count = len(times)
    dt = float((times[-1] - times[0]) / max(1, count - 1))
    if count < 2 or dt <= 0.0:
        raise ValueError("Savitzky-Golay filtering requires at least two time-ordered samples")

    window = min(max(3, int(window)), count if count % 2 else count - 1)
    if window % 2 == 0:
        window -= 1
    polyorder = int(polyorder)
    if polyorder < 1 or window <= polyorder:
        raise ValueError("Savitzky-Golay window must be larger than its polynomial order")
    half = window // 2
    passes = int(passes)
    if passes < 1:
        raise ValueError("Savitzky-Golay smoothing_passes must be positive")
    offsets = np.arange(-half, half + 1, dtype=float) * dt
    scale = max(float(np.max(np.abs(offsets))), dt)
    design = np.vander(offsets / scale, N=polyorder + 1, increasing=True)
    projection = np.linalg.pinv(design)
    position_weights = projection[0]
    filtered = source.copy()
    for _ in range(passes):
        previous = filtered
        current = np.empty_like(previous)
        for axis in range(previous.shape[1]):
            padded = np.pad(previous[:, axis], (half, half), mode="edge")
            current[:, axis] = np.convolve(padded, position_weights[::-1], mode="valid")

        # Preserve the exact endpoints of the taught trajectory so movej can connect back to the replay trajectory.
        current[0] = source[0]
        current[-1] = source[-1]
        filtered = current
    return filtered


def _natural_cubic_spline(times, positions):
    """Build a C2 natural cubic spline with zero endpoint acceleration."""
    times = np.asarray(times, dtype=float)
    positions = np.asarray(positions, dtype=float)
    count = len(times)
    intervals = np.diff(times)
    secants = np.diff(positions, axis=0) / intervals[:, None]
    lower = np.zeros(count, dtype=float)
    diagonal = np.zeros(count, dtype=float)
    upper = np.zeros(count, dtype=float)
    rhs = np.zeros_like(positions)

    diagonal[0] = 1.0
    for index in range(1, count - 1):
        h0, h1 = intervals[index - 1], intervals[index]
        lower[index] = h0
        diagonal[index] = 2.0 * (h0 + h1)
        upper[index] = h1
        rhs[index] = 6.0 * (secants[index] - secants[index - 1])
    diagonal[-1] = 1.0

    # Solve all seven axes at once with the Thomas algorithm to avoid building a dense matrix.
    for index in range(1, count):
        factor = lower[index] / diagonal[index - 1]
        diagonal[index] -= factor * upper[index - 1]
        rhs[index] -= factor * rhs[index - 1]
    second = np.empty_like(positions)
    second[-1] = rhs[-1] / diagonal[-1]
    for index in range(count - 2, -1, -1):
        second[index] = (rhs[index] - upper[index] * second[index + 1]) / diagonal[index]

    h = intervals[:, None]
    slope = secants - h * (2.0 * second[:-1] + second[1:]) / 6.0
    coefficients = np.stack((
        positions[:-1],
        h * slope,
        0.5 * h**2 * second[:-1],
        h**2 * (second[1:] - second[:-1]) / 6.0,
    ), axis=1)
    return second, coefficients


def _evaluate_cubic_spline(times, coefficients, time_s):
    """Evaluate q, dq/dt, d2q/dt2 and d3q/dt3 from one spline."""
    times = np.asarray(times, dtype=float)
    t = min(float(times[-1]), max(float(times[0]), float(time_s)))
    index = max(0, min(bisect.bisect_right(times, t) - 1, len(times) - 2))
    h = float(times[index + 1] - times[index])
    u = min(1.0, max(0.0, (t - times[index]) / h))
    c = coefficients[index]
    q = ((c[3] * u + c[2]) * u + c[1]) * u + c[0]
    dq = ((3.0 * c[3] * u + 2.0 * c[2]) * u + c[1]) / h
    ddq = (6.0 * c[3] * u + 2.0 * c[2]) / h**2
    jerk = 6.0 * c[3] / h**3
    return q, dq, ddq, jerk


def _ease_endpoint_time(time_s, source_duration, ramp_s):
    """Map replay time to recorded time with C2 transitions from/to rest."""
    t = min(source_duration + 2.0 * ramp_s, max(0.0, float(time_s)))
    ramp_duration = 2.0 * ramp_s
    if t < ramp_duration:
        u = t / ramp_duration
        p = 2.0 * u**3 - u**4
        dp = 6.0 * u**2 - 4.0 * u**3
        ddp = 12.0 * u - 12.0 * u**2
        dddp = 12.0 - 24.0 * u
        return ramp_s * p, 0.5 * dp, ddp / (4.0 * ramp_s), dddp / (8.0 * ramp_s**2)
    if t <= source_duration:
        return t - ramp_s, 1.0, 0.0, 0.0
    u = (t - source_duration) / ramp_duration
    reverse_u = 1.0 - u
    p = 2.0 * reverse_u**3 - reverse_u**4
    dp = 6.0 * reverse_u**2 - 4.0 * reverse_u**3
    ddp = 12.0 * reverse_u - 12.0 * reverse_u**2
    dddp = 12.0 - 24.0 * reverse_u
    return (
        source_duration - ramp_s * p,
        0.5 * dp,
        -ddp / (4.0 * ramp_s),
        dddp / (8.0 * ramp_s**2),
    )


def _phase_rate_ease(value):
    u = min(1.0, max(0.0, float(value)))
    rate = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
    integral = 2.5 * u**4 - 3.0 * u**5 + u**6
    acceleration = 30.0 * u**2 - 60.0 * u**3 + 30.0 * u**4
    jerk = 60.0 * u - 180.0 * u**2 + 120.0 * u**3
    return rate, integral, acceleration, jerk


def _sampled_trajectory_time_map(time_s, source_duration_s, ramp_s):
    """Map a finite source trajectory to rest-to-rest time with C2 ramps.

    Each ramp lasts ``ramp_s`` in execution time and advances half that much
    source time. The middle therefore follows the source at its nominal rate.
    The whole execution takes ``source_duration_s + ramp_s``.
    """
    t = min(source_duration_s + ramp_s, max(0.0, float(time_s)))
    if ramp_s <= 0.0:
        return min(source_duration_s, t), 1.0, 0.0, 0.0
    if t < ramp_s:
        u = t / ramp_s
        rate, integral, acceleration, jerk = _phase_rate_ease(u)
        return (
            ramp_s * integral,
            rate,
            acceleration / ramp_s,
            jerk / (ramp_s**2),
        )
    if t <= source_duration_s:
        return t - 0.5 * ramp_s, 1.0, 0.0, 0.0
    u = (t - source_duration_s) / ramp_s
    rate, integral, acceleration, jerk = _phase_rate_ease(u)
    return (
        source_duration_s - 0.5 * ramp_s + ramp_s * (u - integral),
        1.0 - rate,
        -acceleration / ramp_s,
        -jerk / (ramp_s**2),
    )


def _sampled_trajectory_time_map_many(times_s, source_duration_s, ramp_s):
    """Batch-compute the start/stop time mapping and its derivatives for a finite trajectory."""
    times = np.clip(
        np.asarray(times_s, dtype=float).reshape(-1),
        0.0,
        float(source_duration_s) + float(ramp_s),
    )
    source = np.empty_like(times)
    rate = np.ones_like(times)
    acceleration = np.zeros_like(times)
    jerk = np.zeros_like(times)
    if ramp_s <= 0.0:
        return np.minimum(float(source_duration_s), times), rate, acceleration, jerk

    start = times < ramp_s
    middle = (times >= ramp_s) & (times <= source_duration_s)
    end = times > source_duration_s
    if np.any(start):
        u = times[start] / ramp_s
        u2 = u * u
        u3 = u2 * u
        u4 = u3 * u
        u5 = u4 * u
        u6 = u5 * u
        rate[start] = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
        integral = 2.5 * u4 - 3.0 * u5 + u6
        acceleration[start] = (
            30.0 * u2 - 60.0 * u3 + 30.0 * u4
        ) / ramp_s
        jerk[start] = (
            60.0 * u - 180.0 * u2 + 120.0 * u3
        ) / ramp_s**2
        source[start] = ramp_s * integral
    if np.any(middle):
        source[middle] = times[middle] - 0.5 * ramp_s
    if np.any(end):
        u = (times[end] - source_duration_s) / ramp_s
        u2 = u * u
        u3 = u2 * u
        u4 = u3 * u
        u5 = u4 * u
        u6 = u5 * u
        phase_rate = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
        integral = 2.5 * u4 - 3.0 * u5 + u6
        rate[end] = 1.0 - phase_rate
        acceleration[end] = -(
            30.0 * u2 - 60.0 * u3 + 30.0 * u4
        ) / ramp_s
        jerk[end] = -(
            60.0 * u - 180.0 * u2 + 120.0 * u3
        ) / ramp_s**2
        source[end] = source_duration_s - 0.5 * ramp_s + ramp_s * (
            u - integral
        )
    return source, rate, acceleration, jerk


class SerializableJointSampler:
    """Trajectory sampler that can be passed between the planning process and the control process."""

    def __init__(self, function, *args, **kwargs):
        self._validate_function(function, "single-point sampler function")

        self._module_name = function.__module__
        module = sys.modules.get(self._module_name)
        source_file = getattr(module, "__file__", None)
        if self._module_name == "__main__" and not source_file:
            raise TypeError("sampler function in a script must resolve to a source file")
        self._qualname = function.__qualname__
        self._source_file = (
            str(Path(source_file).resolve()) if source_file else None
        )
        self._args = tuple(args)
        self._kwargs = dict(kwargs)
        self._time_after_bound_args = False
        self._batch_qualname = None
        self._resolved_function = None
        self._resolved_batch_function = None

    def set_batch_sampler(self, function):
        """Set an optional batch sampling function while preserving the keyword-argument semantics of the single-point function."""
        self._validate_function(function, "batch sampling function")
        if function.__module__ != self._module_name:
            raise TypeError("batch sampling function must be in the same module as the single-point sampling function")
        self._batch_qualname = function.__qualname__
        self._resolved_batch_function = function
        return self

    @staticmethod
    def _validate_function(function, label):
        if not inspect.isfunction(function):
            raise TypeError(f"{label} must be a named top-level function in a module")
        if function.__name__ == "<lambda>" or function.__qualname__ != function.__name__:
            raise TypeError(f"{label} cannot be a lambda or closure")

    @classmethod
    def from_partial(cls, sampler):
        """Convert a top-level sampling function with bound arguments into a transferable sampler."""
        if not isinstance(sampler, functools.partial):
            raise TypeError("sampler must be a functools.partial")
        result = cls(
            sampler.func,
            *sampler.args,
            **(sampler.keywords or {}),
        )
        result._time_after_bound_args = True
        return result

    def __getstate__(self):
        return {
            "module_name": self._module_name,
            "qualname": self._qualname,
            "source_file": self._source_file,
            "args": self._args,
            "kwargs": self._kwargs,
            "time_after_bound_args": self._time_after_bound_args,
            "batch_qualname": self._batch_qualname,
        }

    def __setstate__(self, state):
        self._module_name = state["module_name"]
        self._qualname = state["qualname"]
        self._source_file = state["source_file"]
        self._args = state["args"]
        self._kwargs = state["kwargs"]
        self._time_after_bound_args = state["time_after_bound_args"]
        self._batch_qualname = state.get("batch_qualname")
        self._resolved_function = None
        self._resolved_batch_function = None

    def _load_source_module(self):
        if not self._source_file:
            raise ImportError(f"cannot import sampler module: {self._module_name}")
        source_path = Path(self._source_file)
        if not source_path.is_file():
            raise ImportError(f"sampler source file does not exist: {source_path}")

        module_key = "_arm7aix_sampler_" + hashlib.sha256(
            str(source_path).encode("utf-8")
        ).hexdigest()[:16]
        module = sys.modules.get(module_key)
        if module is not None:
            return module

        source_directory = str(source_path.parent)
        if source_directory not in sys.path:
            sys.path.insert(0, source_directory)
        spec = importlib.util.spec_from_file_location(module_key, source_path)
        if spec is None or spec.loader is None:
            raise ImportError(f"cannot load sampler source file: {source_path}")
        module = importlib.util.module_from_spec(spec)
        sys.modules[module_key] = module
        try:
            spec.loader.exec_module(module)
        except Exception:
            sys.modules.pop(module_key, None)
            raise
        return module

    def _resolve_named_function(self, qualname):
        module = None
        if self._module_name == "__main__":
            main_module = sys.modules.get("__main__")
            main_file = getattr(main_module, "__file__", None)
            if main_file and self._source_file:
                if Path(main_file).resolve() == Path(self._source_file):
                    module = main_module
            if module is None:
                module = self._load_source_module()
        else:
            module = sys.modules.get(self._module_name)
            if module is None:
                if self._source_file:
                    source_directory = str(Path(self._source_file).parent)
                    if source_directory not in sys.path:
                        sys.path.insert(0, source_directory)
                try:
                    module = importlib.import_module(self._module_name)
                except ImportError:
                    module = self._load_source_module()

        function = module
        for name in qualname.split("."):
            function = getattr(function, name)
        if not callable(function):
            raise TypeError("sampler entry point is not a callable function")
        return function

    def _resolve_function(self):
        if self._resolved_function is None:
            self._resolved_function = self._resolve_named_function(self._qualname)
        return self._resolved_function

    def _resolve_batch_function(self):
        if self._batch_qualname is None:
            return None
        if self._resolved_batch_function is None:
            self._resolved_batch_function = self._resolve_named_function(
                self._batch_qualname
            )
        return self._resolved_batch_function

    def __call__(self, time_s):
        function = self._resolve_function()
        if self._time_after_bound_args:
            return function(*self._args, float(time_s), **self._kwargs)
        return function(float(time_s), *self._args, **self._kwargs)

    def sample_many(self, times_s):
        """Batch-generate a set of trajectory samples for NumPy checks during planning."""
        times = np.asarray(times_s, dtype=float)
        if times.ndim != 1 or not np.all(np.isfinite(times)):
            raise ValueError("batch sample times must be a one-dimensional finite array")
        if times.size == 0:
            return tuple(np.empty((0, 7), dtype=float) for _ in range(4))
        batch_function = self._resolve_batch_function()
        if batch_function is None:
            samples = [self(float(value)) for value in times]
            return tuple(
                np.stack([sample[index] for sample in samples], axis=0)
                for index in range(4)
            )

        if self._time_after_bound_args:
            values = batch_function(*self._args, times, **self._kwargs)
        else:
            values = batch_function(times, *self._args, **self._kwargs)
        if not isinstance(values, (tuple, list)) or len(values) != 4:
            raise ValueError("batch sampling function must return q, dq, ddq, and jerk")
        arrays = tuple(np.asarray(value, dtype=float) for value in values)
        expected_shape = (len(times), 7)
        if any(
            value.shape != expected_shape or not np.all(np.isfinite(value))
            for value in arrays
        ):
            raise ValueError("batch sampling result must be four finite (samples, 7) arrays")
        return arrays

def make_serializable_joint_sampler(sampler):
    """Validate that the sampler can be planned in isolation, and wrap script-level named functions."""
    if isinstance(sampler, SerializableJointSampler):
        return sampler
    if inspect.isfunction(sampler):
        return SerializableJointSampler(sampler)
    if isinstance(sampler, functools.partial) and inspect.isfunction(sampler.func):
        return SerializableJointSampler.from_partial(sampler)
    if not callable(sampler):
        raise TypeError("sampler must be a callable time sampling function")
    if getattr(type(sampler), "__module__", None) == "__main__":
        raise TypeError(
            "sampler objects defined inside a script cannot be isolated safely; wrap a top-level function instead"
        )
    return sampler


def _sample_joint_trajectory_many(sampler, times_s):
    """Prefer the batch sampling interface and fall back to point-by-point evaluation for generic samplers."""
    times = np.asarray(times_s, dtype=float).reshape(-1)
    sample_many = getattr(sampler, "sample_many", None)
    if callable(sample_many):
        values = sample_many(times)
        if not isinstance(values, (tuple, list)) or len(values) != 4:
            raise ValueError("batch sampler must return q, dq, ddq, and jerk")
        arrays = tuple(np.asarray(value, dtype=float) for value in values)
    else:
        samples = [sampler(float(value)) for value in times]
        if not samples:
            return tuple(np.empty((0, 7), dtype=float) for _ in range(4))
        arrays = tuple(
            np.stack([sample[index] for sample in samples], axis=0)
            for index in range(4)
        )
    expected = (len(times), 7)
    if any(
        values.shape != expected or not np.all(np.isfinite(values))
        for values in arrays
    ):
        raise ValueError("batch sampling result must be four finite (samples, 7) arrays")
    return arrays


class TimeSampledJointTrajectory:
    """Lazy, fixed-period samples generated from a deterministic time callback.

    The callback returns (q, dq, ddq, jerk), all seven-element joint vectors,
    in source-time units. Only the requested sample is generated, so trajectory
    storage does not grow with duration or cycle count.
    """

    def __init__(
        self, sampler, source_duration_s, endpoint_ramp_s, control_period_s,
        time_scale=1.0, *, repeat_period_s=None, limit_diagnostics=None,
    ):
        self.sampler = sampler
        self.source_duration_s = float(source_duration_s)
        self.endpoint_ramp_s = float(endpoint_ramp_s)
        self.base_duration_s = self.source_duration_s + self.endpoint_ramp_s
        self.time_scale = float(time_scale)
        self.source_repeat_period_s = repeat_period_s
        self.repeat_period_s = (
            None if repeat_period_s is None else float(repeat_period_s) / self.time_scale
        )
        self.actual_endpoint_ramp_s = self.endpoint_ramp_s / self.time_scale
        self.limit_diagnostics = limit_diagnostics
        requested_duration = self.base_duration_s / self.time_scale
        self.sample_period_s = float(control_period_s)
        intervals = max(1, int(math.ceil(requested_duration / self.sample_period_s)))
        self.duration_s = intervals * self.sample_period_s
        self._intervals = intervals

    def __len__(self):
        return self._intervals + 1

    def _source_sample(self, source_time_s):
        values = self.sampler(float(source_time_s))
        if not isinstance(values, (tuple, list)) or len(values) != 4:
            raise ValueError("trajectory sampler must return (q, dq, ddq, jerk)")
        vectors = tuple(np.asarray(value, dtype=float) for value in values)
        if any(value.shape != (7,) or not np.all(np.isfinite(value)) for value in vectors):
            raise ValueError("trajectory sampler must return four finite seven-joint vectors")
        return vectors

    def evaluate(self, execution_time_s, *, time_scale=None):
        scale = self.time_scale if time_scale is None else float(time_scale)
        base_time = min(self.base_duration_s, max(0.0, float(execution_time_s) * scale))
        source_time, rate, acceleration, jerk = _sampled_trajectory_time_map(
            base_time, self.source_duration_s, self.endpoint_ramp_s,
        )
        rate *= scale
        acceleration *= scale**2
        jerk *= scale**3
        q, dq, ddq, source_jerk = self._source_sample(source_time)
        output_dq = dq * rate
        output_ddq = ddq * rate**2 + dq * acceleration
        output_jerk = (
            source_jerk * rate**3
            + 3.0 * ddq * rate * acceleration
            + dq * jerk
        )
        return q, output_dq, output_ddq, output_jerk

    def evaluate_many(self, execution_times_s, *, time_scale=None):
        """Batch-compute position, velocity, acceleration, and jerk of the sampled trajectory."""
        scale = self.time_scale if time_scale is None else float(time_scale)
        base_times = np.clip(
            np.asarray(execution_times_s, dtype=float).reshape(-1) * scale,
            0.0,
            self.base_duration_s,
        )
        source_times, rate, acceleration, jerk = (
            _sampled_trajectory_time_map_many(
                base_times,
                self.source_duration_s,
                self.endpoint_ramp_s,
            )
        )
        rate *= scale
        acceleration *= scale**2
        jerk *= scale**3
        q, dq, ddq, source_jerk = _sample_joint_trajectory_many(
            self.sampler,
            source_times,
        )
        output_dq = dq * rate[:, None]
        output_ddq = (
            ddq * rate[:, None]**2
            + dq * acceleration[:, None]
        )
        output_jerk = (
            source_jerk * rate[:, None]**3
            + 3.0 * ddq * (rate * acceleration)[:, None]
            + dq * jerk[:, None]
        )
        return q, output_dq, output_ddq, output_jerk

    def source_time_at(self, execution_time_s):
        """Map execution time to the source time used by the inner local speed envelope."""
        base_time = min(
            self.base_duration_s,
            max(0.0, float(execution_time_s) * self.time_scale),
        )
        source_time, _, _, _ = _sampled_trajectory_time_map(
            base_time, self.source_duration_s, self.endpoint_ramp_s,
        )
        mapper = getattr(self.sampler, "source_time_at", None)
        return float(mapper(source_time)) if callable(mapper) else float(source_time)

    def sample_at(self, execution_time_s):
        """Sample by actual elapsed time, returning seven-axis position, velocity, and acceleration."""
        q, dq, ddq, _ = self.evaluate(execution_time_s)
        return q, dq, ddq

    def __getitem__(self, index):
        if isinstance(index, slice):
            return [self[item] for item in range(*index.indices(len(self)))]
        index = int(index)
        if index < 0:
            index += len(self)
        if index < 0 or index >= len(self):
            raise IndexError(index)
        time_s = min(self.duration_s, index * self.sample_period_s)
        return self.sample_at(time_s)

    def __iter__(self):
        for index in range(len(self)):
            yield self[index]


class RepeatingJointTrajectorySamples:
    """Continuously sample a checked periodic trajectory at a fixed control period."""

    def __init__(
        self,
        sampler,
        source_period_s,
        endpoint_ramp_s,
        control_period_s,
        time_scale=1.0,
        limit_diagnostics=None,
    ):
        source_period = float(source_period_s)
        endpoint_ramp = float(endpoint_ramp_s)
        sample_period = float(control_period_s)
        scale = float(time_scale)
        if (
            not math.isfinite(source_period)
            or source_period <= 0.0
            or not math.isfinite(endpoint_ramp)
            or endpoint_ramp < 0.0
            or not math.isfinite(sample_period)
            or sample_period <= 0.0
            or not math.isfinite(scale)
            or scale <= 0.0
        ):
            raise ValueError("periodic trajectory duration, sample period, and time scale must be valid")
        if endpoint_ramp >= source_period:
            raise ValueError("periodic trajectory start ramp must be shorter than one period")
        if not callable(sampler):
            raise TypeError("periodic trajectory sampler must be callable")

        self.sampler = sampler
        self.source_duration_s = source_period
        self.source_repeat_period_s = source_period
        self.endpoint_ramp_s = endpoint_ramp
        self.time_scale = scale
        self.sample_period_s = sample_period
        self.repeat_period_s = source_period / scale
        self.actual_endpoint_ramp_s = endpoint_ramp / scale
        self.first_cycle_duration_s = (
            source_period + 0.5 * endpoint_ramp
        ) / scale
        self.limit_diagnostics = limit_diagnostics
        self.duration_s = math.inf
        self.repeats_forever = True
        self._stop_after_cycle = None

    def completed_cycles_at(self, elapsed_s):
        """Return the number of completed cycles; the first cycle includes the start ramp time."""
        elapsed = max(0.0, float(elapsed_s)) * self.time_scale
        completed = math.floor(
            max(0.0, elapsed - 0.5 * self.endpoint_ramp_s)
            / self.source_duration_s
        )
        if self._stop_after_cycle is not None:
            completed = min(completed, self._stop_after_cycle)
        return int(completed)

    def request_stop_after_cycle(self, cycle_count):
        """Add a stop ramp at the end of the specified cycle."""
        if (
            isinstance(cycle_count, bool)
            or not isinstance(cycle_count, (int, np.integer))
            or int(cycle_count) < 1
        ):
            raise ValueError("stop cycle must be a positive integer")
        if self._stop_after_cycle is not None:
            raise ValueError("a periodic stop ramp is already scheduled and cannot be scheduled again")
        self._stop_after_cycle = int(cycle_count)
        self.duration_s = (
            self._stop_after_cycle * self.source_duration_s
            + self.endpoint_ramp_s
        ) / self.time_scale
        return self.duration_s

    def copy_for_run(self):
        """Copy a lightweight sampler for one start without copying trajectory knots."""
        return RepeatingJointTrajectorySamples(
            self.sampler,
            self.source_duration_s,
            self.endpoint_ramp_s,
            self.sample_period_s,
            self.time_scale,
            self.limit_diagnostics,
        )

    def sample_at(self, execution_time_s):
        """Sample by the execution clock; start smoothing occurs only on the first run."""
        execution_time = float(execution_time_s)
        if not math.isfinite(execution_time):
            raise ValueError("periodic trajectory sample time must be a finite number")
        execution_time = max(0.0, execution_time)
        scaled_time = execution_time * self.time_scale
        ramp = self.endpoint_ramp_s

        if self._stop_after_cycle is not None:
            scaled_duration = (
                self._stop_after_cycle * self.source_duration_s + ramp
            )
            scaled_time = min(scaled_time, scaled_duration)
            if ramp <= 0.0:
                source_time = scaled_time % self.source_duration_s
                source_rate = self.time_scale
                source_acceleration = 0.0
                source_jerk = 0.0
                if scaled_time >= scaled_duration:
                    source_time = 0.0
                    source_rate = 0.0
            else:
                stop_start = self._stop_after_cycle * self.source_duration_s
                if scaled_time > stop_start:
                    phase = min(1.0, (scaled_time - stop_start) / ramp)
                    rate, integral, acceleration, jerk = _phase_rate_ease(phase)
                    source_time = (
                        self._stop_after_cycle * self.source_duration_s
                        - 0.5 * ramp
                        + ramp * (phase - integral)
                    )
                    source_rate = (1.0 - rate) * self.time_scale
                    source_acceleration = (
                        -acceleration * self.time_scale**2 / ramp
                    )
                    source_jerk = -jerk * self.time_scale**3 / ramp**2
                elif scaled_time >= ramp:
                    source_time = (
                        scaled_time - 0.5 * ramp
                    ) % self.source_duration_s
                    source_rate = self.time_scale
                    source_acceleration = 0.0
                    source_jerk = 0.0
                else:
                    phase = scaled_time / ramp
                    rate, integral, acceleration, jerk = _phase_rate_ease(phase)
                    source_time = ramp * integral
                    source_rate = rate * self.time_scale
                    source_acceleration = acceleration * self.time_scale**2 / ramp
                    source_jerk = jerk * self.time_scale**3 / ramp**2

            values = self.sampler(source_time)
            if not isinstance(values, (tuple, list)) or len(values) != 4:
                raise ValueError("periodic trajectory sampler must return q, dq, ddq, and jerk")
            q, dq, ddq, jerk = tuple(np.asarray(value, dtype=float) for value in values)
            if any(
                value.shape != (7,) or not np.all(np.isfinite(value))
                for value in (q, dq, ddq, jerk)
            ):
                raise ValueError("periodic trajectory sampler must return four finite seven-axis vectors")
            output_dq = dq * source_rate
            output_ddq = ddq * source_rate**2 + dq * source_acceleration
            return q, output_dq, output_ddq

        if ramp > 0.0 and scaled_time < ramp:
            phase = scaled_time / ramp
            rate, integral, acceleration, jerk = _phase_rate_ease(phase)
            source_time = ramp * integral
            source_rate = rate * self.time_scale
            source_acceleration = acceleration * self.time_scale**2 / ramp
            source_jerk = jerk * self.time_scale**3 / (ramp**2)
        else:
            source_time = (scaled_time - 0.5 * ramp) % self.source_duration_s
            source_rate = self.time_scale
            source_acceleration = 0.0
            source_jerk = 0.0

        values = self.sampler(source_time)
        if not isinstance(values, (tuple, list)) or len(values) != 4:
            raise ValueError("periodic trajectory sampler must return q, dq, ddq, and jerk")
        q, dq, ddq, jerk = tuple(np.asarray(value, dtype=float) for value in values)
        if any(
            value.shape != (7,) or not np.all(np.isfinite(value))
            for value in (q, dq, ddq, jerk)
        ):
            raise ValueError("periodic trajectory sampler must return four finite seven-axis vectors")

        output_dq = dq * source_rate
        output_ddq = ddq * source_rate**2 + dq * source_acceleration
        output_jerk = (
            jerk * source_rate**3
            + 3.0 * ddq * source_rate * source_acceleration
            + dq * source_jerk
        )
        return q, output_dq, output_ddq


class PeriodicJointSplineSampler:
    """Sample a closed joint spline by period and return position, velocity, acceleration, and jerk."""

    def __init__(self, path, parameters, period_s):
        points = np.asarray(path, dtype=float)
        knots = np.asarray(parameters, dtype=float)
        period = float(period_s)
        if points.ndim != 2 or points.shape[1] != 7 or points.shape[0] < 4:
            raise ValueError("periodic joint path must contain at least three seven-axis knots and a repeated closing endpoint")
        if knots.shape != (points.shape[0],):
            raise ValueError("periodic joint path knot parameter count mismatch")
        if not np.all(np.isfinite(points)) or not np.all(np.isfinite(knots)):
            raise ValueError("periodic joint path and knot parameters must be finite numbers")
        if not math.isfinite(period) or period <= 0.0:
            raise ValueError("period must be a finite positive number")
        if abs(float(knots[0])) > 1e-12 or abs(float(knots[-1]) - 1.0) > 1e-12:
            raise ValueError("periodic joint path parameters must increase continuously from 0 to 1")
        if np.any(np.diff(knots) <= 0.0):
            raise ValueError("periodic joint path parameters must be strictly increasing")
        if float(np.max(np.abs(points[0] - points[-1]))) > 1e-8:
            raise ValueError("joint positions at the start and end of the periodic joint path must close")

        self._points = points[:-1].copy()
        self._knots = knots[:-1].copy()
        self._period_s = period
        count = len(self._points)
        if count < 3:
            raise ValueError("periodic joint spline requires at least three distinct knots")

        intervals = np.diff(knots)
        matrix = np.zeros((count, count), dtype=float)
        right_hand_side = np.zeros_like(self._points)
        for index in range(count):
            previous = (index - 1) % count
            following = (index + 1) % count
            previous_interval = intervals[previous]
            next_interval = intervals[index]
            matrix[index, index] += 2.0 * (previous_interval + next_interval)
            matrix[index, previous] += previous_interval
            matrix[index, following] += next_interval

            previous_point = self._points[previous]
            current_point = self._points[index]
            next_point = self._points[following]
            right_hand_side[index] = 6.0 * (
                (next_point - current_point) / next_interval
                - (current_point - previous_point) / previous_interval
            )
        try:
            self._second = np.linalg.solve(matrix, right_hand_side)
        except np.linalg.LinAlgError as exc:
            raise ValueError("periodic joint spline equations cannot be solved") from exc

    @property
    def period_s(self):
        """Return the source period duration of this periodic joint spline."""
        return self._period_s

    @property
    def path_points(self):
        """Return a copy of the periodic joint path knots including the closing endpoint."""
        return np.vstack((self._points, self._points[0])).copy()

    def sample_path(self, subdivisions=4):
        """Uniformly subdivide the geometric path of the periodic spline for post-planning safety checks."""
        if isinstance(subdivisions, bool) or int(subdivisions) < 1:
            raise ValueError("periodic path subdivisions must be a positive integer")
        count = len(self._points) * int(subdivisions)
        times = np.linspace(0.0, self._period_s, count + 1)
        return np.asarray([self(time_s)[0] for time_s in times], dtype=float)

    def __call__(self, time_s):
        """Sample at a time within the period; derivatives of each order use rad/s units."""
        time_value = float(time_s)
        if not math.isfinite(time_value):
            raise ValueError("periodic sample time must be a finite number")
        phase = (time_value % self._period_s) / self._period_s
        nearest_knot = int(np.searchsorted(self._knots, phase))
        for knot_index in (nearest_knot - 1, nearest_knot):
            if 0 <= knot_index < len(self._knots):
                knot = float(self._knots[knot_index])
                if abs(phase - knot) <= 1e-12:
                    phase = knot
                    break
        if phase >= 1.0 - 1e-12:
            phase = 0.0

        index = bisect.bisect_right(self._knots, phase) - 1
        index = min(max(index, 0), len(self._points) - 1)
        following = (index + 1) % len(self._points)
        start = float(self._knots[index])
        end = float(self._knots[following]) if following else 1.0
        if following == 0:
            end = 1.0
        interval = end - start
        u = min(1.0, max(0.0, (phase - start) / interval))
        remaining = 1.0 - u

        q0 = self._points[index]
        q1 = self._points[following]
        m0 = self._second[index]
        m1 = self._second[following]
        position = (
            remaining * q0 + u * q1
            + (interval**2 / 6.0)
            * ((remaining**3 - remaining) * m0 + (u**3 - u) * m1)
        )
        first = (q1 - q0) / interval + (interval / 6.0) * (
            (-3.0 * remaining**2 + 1.0) * m0 + (3.0 * u**2 - 1.0) * m1
        )
        second = remaining * m0 + u * m1
        third = (m1 - m0) / interval
        return (
            position,
            first / self._period_s,
            second / self._period_s**2,
            third / self._period_s**3,
        )


def _ease_endpoint_time_array(time_s, source_duration, ramp_s):
    """Vectorized endpoint time mapping for dense dynamic-limit checks."""
    t = np.clip(np.asarray(time_s, dtype=float), 0.0, source_duration + 2.0 * ramp_s)
    source = np.empty_like(t)
    rate = np.empty_like(t)
    acceleration = np.zeros_like(t)
    jerk = np.zeros_like(t)
    ramp_duration = 2.0 * ramp_s
    start = t < ramp_duration
    middle = (t >= ramp_duration) & (t <= source_duration)
    end = t > source_duration
    for mask, reverse in ((start, False), (end, True)):
        if not np.any(mask):
            continue
        u = t[mask] / ramp_duration if not reverse else (t[mask] - source_duration) / ramp_duration
        r = 1.0 - u if reverse else u
        p = 2.0 * r**3 - r**4
        dp = 6.0 * r**2 - 4.0 * r**3
        ddp = 12.0 * r - 12.0 * r**2
        dddp = 12.0 - 24.0 * r
        source[mask] = source_duration - ramp_s * p if reverse else ramp_s * p
        rate[mask] = 0.5 * dp
        acceleration[mask] = (-1.0 if reverse else 1.0) * ddp / (4.0 * ramp_s)
        jerk[mask] = dddp / (8.0 * ramp_s**2)
    source[middle] = t[middle] - ramp_s
    rate[middle] = 1.0
    return source, rate, acceleration, jerk


def _evaluate_cubic_spline_array(times, coefficients, query_times):
    """Vectorized spline evaluation used by the replay limit checker."""
    query_times = np.clip(np.asarray(query_times, dtype=float), times[0], times[-1])
    index = np.clip(np.searchsorted(times, query_times, side="right") - 1, 0, len(times) - 2)
    h = times[index + 1] - times[index]
    u = (query_times - times[index]) / h
    c = coefficients[index]
    q = ((c[:, 3] * u[:, None] + c[:, 2]) * u[:, None] + c[:, 1]) * u[:, None] + c[:, 0]
    dq = ((3.0 * c[:, 3] * u[:, None] + 2.0 * c[:, 2]) * u[:, None] + c[:, 1]) / h[:, None]
    ddq = (6.0 * c[:, 3] * u[:, None] + 2.0 * c[:, 2]) / h[:, None]**2
    jerk = 6.0 * c[:, 3] / h[:, None]**3
    return q, dq, ddq, jerk


def _recorded_cubic_bounds(times, positions, coefficients, source_duration, ramp_s, check_step_s):
    """Check cubic-spline position extrema and densely bound eased dynamics."""
    axes = positions.shape[1]
    lower_path = np.min(positions, axis=0)
    upper_path = np.max(positions, axis=0)
    for segment, (start, end) in enumerate(zip(times[:-1], times[1:])):
        c = coefficients[segment]
        for axis in range(axes):
            for root in _real_roots_inside_unit_interval((c[1, axis], 2.0 * c[2, axis], 3.0 * c[3, axis])):
                value = float(((c[3, axis] * root + c[2, axis]) * root + c[1, axis]) * root + c[0, axis])
                lower_path[axis] = min(lower_path[axis], value)
                upper_path[axis] = max(upper_path[axis], value)

    duration = source_duration + 2.0 * ramp_s
    count = max(2, int(math.ceil(duration / check_step_s)) + 1)
    playback_times = np.linspace(0.0, duration, count)
    source_times, rate, rate_acceleration, rate_jerk = _ease_endpoint_time_array(
        playback_times, source_duration, ramp_s,
    )
    _, dq, ddq, jerk = _evaluate_cubic_spline_array(times, coefficients, source_times)
    velocities = dq * rate[:, None]
    accelerations = ddq * rate[:, None]**2 + dq * rate_acceleration[:, None]
    jerks = (
        jerk * rate[:, None]**3
        + 3.0 * ddq * rate[:, None] * rate_acceleration[:, None]
        + dq * rate_jerk[:, None]
    )
    dynamic_values = {
        "velocity": (velocities, 1),
        "acceleration": (accelerations, 2),
        "jerk": (jerks, 3),
    }
    maxima = {}
    details = {}
    for name, (values, _) in dynamic_values.items():
        magnitudes = np.abs(values)
        axes_at_peak = np.argmax(magnitudes, axis=0)
        peaks = magnitudes[axes_at_peak, np.arange(axes)]
        maxima[name] = peaks
        per_axis = []
        for axis, sample_index in enumerate(axes_at_peak):
            source_time = float(source_times[sample_index])
            segment_index = max(0, min(bisect.bisect_right(times, source_time) - 1, len(times) - 2))
            per_axis.append({
                "time_s": float(playback_times[sample_index]),
                "source_time_s": source_time,
                "time_start_s": float(playback_times[max(0, sample_index - 1)]),
                "time_end_s": float(playback_times[min(count - 1, sample_index + 1)]),
                "segment_index": segment_index,
                "value": float(values[sample_index, axis]),
            })
        details[name] = per_axis
    return lower_path, upper_path, maxima, details


class _RecordedJointSourceSampler:
    """Generate the taught trajectory and its derivatives from the original timestamps and endpoint ramps."""

    def __init__(self, times, coefficients, source_duration, endpoint_ramp_s):
        self.times = np.asarray(times, dtype=float)
        self.coefficients = np.asarray(coefficients, dtype=float)
        self.source_duration_s = float(source_duration)
        self.endpoint_ramp_s = float(endpoint_ramp_s)
        self.duration_s = self.source_duration_s + 2.0 * self.endpoint_ramp_s

    def __call__(self, trajectory_time):
        source_time, rate, rate_acceleration, rate_jerk = _ease_endpoint_time(
            trajectory_time, self.source_duration_s, self.endpoint_ramp_s,
        )
        q, dq, ddq, jerk = _evaluate_cubic_spline(
            self.times, self.coefficients, source_time,
        )
        return (
            q,
            dq * rate,
            ddq * rate**2 + dq * rate_acceleration,
            jerk * rate**3
            + 3.0 * ddq * rate * rate_acceleration
            + dq * rate_jerk,
        )


class _RecordedJointSamples:
    """Lazily read the uniformly time-scaled taught trajectory at a fixed period."""

    def __init__(self, sampler, trajectory_duration, period, time_scale):
        self.sampler = sampler
        self.trajectory_duration_s = float(trajectory_duration)
        self.sample_period_s = float(period)
        requested_time_scale = float(time_scale)
        if (
            not math.isfinite(self.trajectory_duration_s)
            or self.trajectory_duration_s <= 0.0
            or not math.isfinite(self.sample_period_s)
            or self.sample_period_s <= 0.0
            or not math.isfinite(requested_time_scale)
            or requested_time_scale <= 0.0
        ):
            raise ValueError("taught trajectory duration, sample period, and time scale must be finite positive numbers")

        requested_duration = self.trajectory_duration_s / requested_time_scale
        self._sample_count = max(
            2, int(math.ceil(requested_duration / self.sample_period_s)),
        )
        self.duration_s = self._sample_count * self.sample_period_s
        # Fold the end control-period alignment error into the time scale so the last sample lands exactly on the trajectory end.
        self.time_scale = self.trajectory_duration_s / self.duration_s
        self.global_time_scale = self.time_scale

    def __len__(self):
        return self._sample_count + 1

    def _evaluate(self, playback_time):
        source_time = min(
            self.trajectory_duration_s,
            max(0.0, float(playback_time) * self.time_scale),
        )
        q, dq, ddq, _ = self.sampler(source_time)
        return (
            q,
            dq * self.time_scale,
            ddq * self.time_scale**2,
        )

    def sample_at(self, playback_time):
        """Sample by elapsed playback time, returning seven-axis position, velocity, and acceleration."""
        return self._evaluate(playback_time)

    def __getitem__(self, index):
        if isinstance(index, slice):
            return [self[item] for item in range(*index.indices(len(self)))]
        index = int(index)
        if index < 0:
            index += len(self)
        if index < 0 or index >= len(self):
            raise IndexError(index)
        return self.sample_at(min(self.duration_s, index * self.sample_period_s))

    def __iter__(self):
        for index in range(len(self)):
            yield self[index]


def _real_roots_inside_unit_interval(coefficients):
    coefficients = np.asarray(coefficients, dtype=float)
    while len(coefficients) > 1 and abs(float(coefficients[-1])) <= 1e-13:
        coefficients = coefficients[:-1]
    if len(coefficients) <= 1:
        return ()
    roots = np.polynomial.polynomial.polyroots(coefficients)
    return tuple(
        float(root.real) for root in roots
        if abs(float(root.imag)) <= 1e-8 and 1e-10 < float(root.real) < 1.0 - 1e-10
    )


def plan_recorded_joint_trajectory(
    times_s,
    waypoints,
    limits,
    period,
    lower,
    upper,
    *,
    speed_scale=1.0,
    feedback_timestamps_s=None,
    feedback_gap_limit_s=None,
    sample_velocity_limits=None,
    record_hz=100.0,
    knot_hz=30.0,
    smoothing_window=31,
    smoothing_polyorder=3,
    smoothing_passes=1,
    cancel_check=None,
):
    """Build a smoothed C2 cubic replay and retime only when limits require it."""
    times = np.asarray(times_s, dtype=float)
    positions = np.asarray(waypoints, dtype=float)
    if times.ndim != 1 or positions.ndim != 2 or positions.shape[1:] != (7,) or len(times) != len(positions):
        raise ValueError("recorded trajectory requires matching timestamps and seven-joint samples")
    if len(times) < 2 or not np.all(np.isfinite(times)) or not np.all(np.isfinite(positions)):
        raise ValueError("recorded trajectory requires at least two finite timestamped samples")
    if not math.isfinite(float(period)) or period <= 0.0:
        raise ValueError("control period must be finite and positive")
    speed_scale = float(speed_scale)
    if not math.isfinite(speed_scale) or not 0.01 <= speed_scale <= 1.0:
        raise ValueError("recorded replay speed_scale must be in [0.01, 1]")
    if isinstance(smoothing_window, bool) or int(smoothing_window) < 1:
        raise ValueError("smoothing_window must be a positive integer")
    if isinstance(smoothing_passes, bool) or int(smoothing_passes) < 1:
        raise ValueError("smoothing_passes must be a positive integer")
    record_hz = float(record_hz)
    knot_hz = float(knot_hz)
    if not math.isfinite(record_hz) or record_hz <= 0.0:
        raise ValueError("record_hz must be finite and positive")
    if not math.isfinite(knot_hz) or knot_hz <= 0.0 or knot_hz > record_hz:
        raise ValueError("knot_hz must be finite, positive, and no greater than record_hz")
    smoothing_polyorder = int(smoothing_polyorder)
    if smoothing_polyorder < 1:
        raise ValueError("smoothing_polyorder must be at least 1")

    feedback_times = None
    feedback_duplicate_counts = np.zeros(7, dtype=int)
    feedback_max_gaps = np.zeros(7, dtype=float)
    if feedback_timestamps_s is not None:
        feedback_times = np.asarray(feedback_timestamps_s, dtype=float)
        if feedback_times.shape != positions.shape or not np.all(np.isfinite(feedback_times)):
            raise ValueError("feedback_timestamps_s must be a finite N x 7 array matching waypoints")
        if len(feedback_times) != len(times):
            raise ValueError("feedback_timestamps_s must have one row per recorded joint sample")
        for axis in range(7):
            axis_times = feedback_times[:, axis]
            axis_q = positions[:, axis]
            axis_deltas = np.diff(axis_times)
            backwards = np.flatnonzero(axis_deltas < -_FEEDBACK_TIMESTAMP_TOLERANCE_S)
            if backwards.size:
                pair = int(backwards[0])
                raise ValueError(
                    f"joint{axis + 1} feedback timestamps moved backwards at sample pair "
                    f"{pair + 1}/{len(axis_deltas)} by {abs(axis_deltas[pair]):.9f}s"
                )
            # Reception time is reconstructed as stamp_monotonic - age_s;
            # allow up to 1 microsecond of floating-point jitter and treat it as the same packet,
            # consistent with the recorder's tolerance for time moving backwards.
            duplicate = axis_deltas <= _FEEDBACK_TIMESTAMP_TOLERANCE_S
            if np.any(np.abs(np.diff(axis_q)[duplicate]) > 1e-7):
                raise ValueError(
                    f"joint{axis + 1} position changed without a new feedback timestamp; sample data is inconsistent"
                )
            feedback_duplicate_counts[axis] = int(np.count_nonzero(duplicate))
            unique = np.r_[True, axis_deltas > _FEEDBACK_TIMESTAMP_TOLERANCE_S]
            unique_times = axis_times[unique]
            unique_q = axis_q[unique]
            if len(unique_times) < 2:
                raise ValueError(f"joint{axis + 1} has fewer than two distinct feedback packets")
            gaps = np.diff(unique_times)
            feedback_max_gaps[axis] = float(np.max(gaps))
            if feedback_gap_limit_s is not None:
                gap_limit = float(feedback_gap_limit_s)
                if not math.isfinite(gap_limit) or gap_limit <= 0.0:
                    raise ValueError("feedback_gap_limit_s must be finite and positive")
                gap_index = int(np.argmax(gaps))
                if gaps[gap_index] > gap_limit:
                    raise ValueError(
                        f"joint{axis + 1} feedback gap {gaps[gap_index]:.4f}s exceeds "
                        f"the configured {gap_limit:.4f}s freshness limit"
                    )
            if sample_velocity_limits is not None:
                velocity_limits = np.asarray(sample_velocity_limits, dtype=float)
                if velocity_limits.shape != (7,) or not np.all(np.isfinite(velocity_limits)) or np.any(velocity_limits <= 0.0):
                    raise ValueError("sample_velocity_limits must contain seven positive finite values")
                measured_velocity = np.abs(np.diff(unique_q) / gaps)
                peak_index = int(np.argmax(measured_velocity))
                allowed_velocity = float(velocity_limits[axis]) * 1.5
                if measured_velocity[peak_index] > allowed_velocity:
                    raise ValueError(
                        f"joint{axis + 1} feedback jump is implausible: "
                        f"delta_q={unique_q[peak_index + 1] - unique_q[peak_index]:+.5f}rad over "
                        f"{gaps[peak_index]:.5f}s ({measured_velocity[peak_index]:.2f}rad/s), "
                        f"motor feedback range allows about {allowed_velocity:.2f}rad/s"
                    )

    time_differences = np.diff(times)
    if np.any(time_differences < -1e-9):
        raise ValueError("recorded timestamps must be monotonic")
    keep = np.r_[True, time_differences > 1e-9]
    if np.any(np.abs(np.diff(positions, axis=0)[~keep[1:]]) > 1e-7):
        raise ValueError("joint positions changed without an advancing trajectory timestamp")
    times, positions = times[keep], positions[keep]
    if feedback_times is not None:
        feedback_times = feedback_times[keep]
    if len(times) < 2:
        raise ValueError("recorded trajectory duration is too short after duplicate timestamps are removed")
    if np.any(np.diff(times) <= 0.0):
        raise ValueError("recorded timestamps must be strictly increasing")
    timestamp_origin = float(times[0])
    times = times - timestamp_origin
    if feedback_times is not None:
        feedback_times = feedback_times - timestamp_origin
    if times[-1] <= 1e-6:
        raise ValueError("recorded trajectory duration must be greater than 1 microsecond")
    if feedback_gap_limit_s is not None:
        largest_gap = int(np.argmax(np.diff(times)))
        if np.diff(times)[largest_gap] > float(feedback_gap_limit_s):
            raise ValueError(
                f"recording has a {np.diff(times)[largest_gap]:.4f}s trajectory gap at "
                f"{times[largest_gap]:.4f}s; refusing to interpolate across stale feedback"
            )

    lower = np.asarray(lower, dtype=float)
    upper = np.asarray(upper, dtype=float)
    outside = np.argwhere((positions < lower[None, :] - 1e-9) | (positions > upper[None, :] + 1e-9))
    if outside.size:
        point, axis = (int(value) for value in outside[0])
        raise ValueError(
            f"recorded trajectory exceeds joint{axis + 1} limits at point {point + 1}/{len(positions)}: "
            f"{positions[point, axis]:.6f} rad, allowed [{lower[axis]:.6f}, {upper[axis]:.6f}] rad"
        )

    # First reconstruct and smooth the evenly spaced signal, then resample it into uniformly distributed position knots.
    # Use the same C2 cubic spline for q, dq, and ddq so all three are consistent.
    uniform_count = max(5, int(math.ceil(float(times[-1]) * record_hz)) + 1)
    uniform_times = np.linspace(float(times[0]), float(times[-1]), uniform_count)
    if feedback_times is None:
        uniform_positions = np.column_stack([
            np.interp(uniform_times, times, positions[:, axis]) for axis in range(7)
        ])
    else:
        # Before smoothing, align each axis by its own packet reception time;
        # the combined seven-axis snapshot on U2CAN is not sampled strictly simultaneously.
        uniform_positions = np.empty((uniform_count, 7), dtype=float)
        for axis in range(7):
            axis_t = feedback_times[:, axis]
            axis_q = positions[:, axis]
            unique = np.r_[True, np.diff(axis_t) > 1e-9]
            uniform_positions[:, axis] = np.interp(
                uniform_times, axis_t[unique], axis_q[unique],
            )
    window = min(max(3, int(smoothing_window)), uniform_count if uniform_count % 2 else uniform_count - 1)
    if window % 2 == 0:
        window -= 1
    polyorder = min(smoothing_polyorder, window - 1)
    smoothed = _savgol_filter_uniform(
        uniform_times, uniform_positions, window, polyorder, smoothing_passes,
    )
    source_duration = float(times[-1] - times[0])
    source_node_count = max(2, int(math.ceil(source_duration * knot_hz)) + 1)
    source_times = np.linspace(0.0, source_duration, source_node_count)
    source_positions = np.column_stack([
        np.interp(source_times, uniform_times, smoothed[:, axis]) for axis in range(7)
    ])
    # Preserve the exact endpoints of the taught trajectory to ensure continuous position handover.
    source_positions[0] = positions[0]
    source_positions[-1] = positions[-1]
    _, source_coefficients = _natural_cubic_spline(source_times, source_positions)

    # Only extend the first and last 0.2 seconds into C2-continuous fade-in and fade-out segments.
    endpoint_ramp_s = min(0.20, source_duration * 0.25)
    base_duration = source_duration + 2.0 * endpoint_ramp_s
    check_step_s = min(0.001, float(period) * 0.25)
    path_lower, path_upper, dynamic_peaks, peak_details = _recorded_cubic_bounds(
        source_times, source_positions, source_coefficients,
        source_duration, endpoint_ramp_s, check_step_s,
    )
    outside = np.flatnonzero((path_lower < lower - 1e-9) | (path_upper > upper + 1e-9))
    if outside.size:
        axis = int(outside[0])
        raise ValueError(
            f"C2 cubic interpolation exceeds joint{axis + 1} limits between recorded samples: "
            f"[{path_lower[axis]:.6f}, {path_upper[axis]:.6f}] rad, "
            f"allowed [{lower[axis]:.6f}, {upper[axis]:.6f}] rad"
        )

    velocity_limits = np.asarray([float(item["velocity"]) for item in limits])
    acceleration_limits = np.asarray([float(item["acceleration"]) for item in limits])
    jerk_limits = np.asarray([float(item["jerk"]) for item in limits])
    for name, values in (("velocity", velocity_limits), ("acceleration", acceleration_limits), ("jerk", jerk_limits)):
        if np.any(~np.isfinite(values)) or np.any(values <= 0.0):
            raise ValueError(f"configured joint {name} limits must be positive and finite")

    # Use uniform time scaling across the whole taught replay, so a local speed envelope cannot propagate local derivative spikes into a large slowdown of the entire segment.
    bound_margin = 1.02
    source_sampler = _RecordedJointSourceSampler(
        source_times, source_coefficients, source_duration, endpoint_ramp_s,
    )
    raw_peaks = {
        "velocity": dynamic_peaks["velocity"] * speed_scale * bound_margin,
        "acceleration": dynamic_peaks["acceleration"] * speed_scale**2 * bound_margin,
        "jerk": dynamic_peaks["jerk"] * speed_scale**3 * bound_margin,
    }
    configured_limits = {
        "velocity": velocity_limits,
        "acceleration": acceleration_limits,
        "jerk": jerk_limits,
    }
    powers = {"velocity": 1, "acceleration": 2, "jerk": 3}
    units = {"velocity": "rad/s", "acceleration": "rad/s^2", "jerk": "rad/s^3"}
    required_stretches = {
        "velocity": float(np.max(raw_peaks["velocity"] / velocity_limits)),
        "acceleration": math.sqrt(
            float(np.max(raw_peaks["acceleration"] / acceleration_limits)),
        ),
        "jerk": math.cbrt(float(np.max(raw_peaks["jerk"] / jerk_limits))),
    }
    required_time_stretch = max(1.0, *required_stretches.values())
    requested_time_scale = speed_scale / required_time_stretch
    samples = _RecordedJointSamples(
        source_sampler, base_duration, period, requested_time_scale,
    )
    global_time_scale = samples.time_scale

    limit_diagnostics = {}
    for key, power in powers.items():
        ratios = raw_peaks[key] / configured_limits[key]
        axis = int(np.argmax(ratios))
        actual_peak = dynamic_peaks[key][axis] * global_time_scale**power
        limit_diagnostics[key] = {
            "joint": axis + 1,
            "peak": float(raw_peaks[key][axis]),
            "limit": float(configured_limits[key][axis]),
            "ratio": float(ratios[axis]),
            "actual_peak": float(actual_peak),
            "continuous_peak": float(dynamic_peaks[key][axis] * speed_scale**power),
            "check_margin": bound_margin,
            "unit": units[key],
            "uniform_time_stretch": float(required_time_stretch),
        }
        details = peak_details[key][axis]
        if details is not None:
            limit_diagnostics[key]["source"] = dict(details)

    samples.source_duration_s = source_duration
    samples.local_speed_scale_min = 1.0
    samples.global_fallback_ratio = 1.0
    samples.raw_sample_count = len(positions)
    samples.knot_count = len(source_times)
    samples.endpoint_ramp_s = endpoint_ramp_s
    samples.recording_quality = {
        "feedback_duplicate_counts": tuple(int(value) for value in feedback_duplicate_counts),
        "feedback_max_gaps_s": tuple(float(value) for value in feedback_max_gaps),
        "feedback_max_skew_s": (
            float(np.max(np.ptp(feedback_times, axis=1))) if feedback_times is not None else None
        ),
        "endpoint_ramp_s": endpoint_ramp_s,
    }
    samples.limit_diagnostics = limit_diagnostics
    return samples, samples.sample_period_s, samples.duration_s
