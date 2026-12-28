# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import math
import logging
import time

import numpy as np

from ..errors import IKError, MotionError, PathPlanningError
from ..kinematics.collision import SelfCollisionChecker
from ..kinematics.pose import Pose, interpolate_pose, matrix_to_quaternion, pose_to_matrix, quaternion_to_matrix, slerp
from .trajectory import (
    BidirectionalJointPathSampler,
    LocallyAdaptiveTrajectorySamples,
    PeriodicJointSplineSampler,
    RepeatingJointTrajectorySamples,
    TimeSampledJointTrajectory,
    plan_joint_path,
    plan_recorded_joint_trajectory,
)


_IK_PATH_SMOOTHING_WINDOW = 7
_IK_PATH_SMOOTHING_PASSES = 4
_IK_PATH_ROUGHNESS_TRIGGER = 6.0
_CARTESIAN_REDUNDANCY_OPTIMIZATION_PASSES = 4
_BACKGROUND_THREAD_YIELD_INTERVAL_S = 0.005
_LOGGER = logging.getLogger("arm7aix")


def _rotation_distance(q0, q1):
    a = np.asarray(q0, dtype=float)
    b = np.asarray(q1, dtype=float)
    return 2.0 * math.acos(float(np.clip(abs(np.dot(a / np.linalg.norm(a), b / np.linalg.norm(b))), -1.0, 1.0)))


def _transform(position, quaternion):
    result = np.eye(4)
    result[:3, :3] = quaternion_to_matrix(quaternion)
    result[:3, 3] = position
    return result


def _append_line(output, start, goal, position_step, rotation_step):
    a = Pose.from_matrix(start)
    b = Pose.from_matrix(goal)
    p0, p1 = np.asarray(a.position), np.asarray(b.position)
    distance = float(np.linalg.norm(p1 - p0))
    angle = _rotation_distance(a.quaternion_xyzw, b.quaternion_xyzw)
    count = max(1, int(math.ceil(distance / position_step)), int(math.ceil(angle / rotation_step)))
    for i in range(1, count + 1):
        output.append(interpolate_pose(start, goal, i / count))


def _blend_waypoints(poses, radius, position_step, rotation_step):
    matrices = [pose_to_matrix(pose) for pose in poses]
    if len(matrices) < 2:
        raise MotionError("movep requires at least two waypoints")
    positions = [matrix[:3, 3] for matrix in matrices]
    incoming = [p.copy() for p in positions]
    outgoing = [p.copy() for p in positions]
    if radius > 0.0:
        for i in range(1, len(positions) - 1):
            before, after = positions[i] - positions[i - 1], positions[i + 1] - positions[i]
            len_before, len_after = np.linalg.norm(before), np.linalg.norm(after)
            if len_before < 1e-9 or len_after < 1e-9:
                continue
            blend = min(float(radius), 0.45 * len_before, 0.45 * len_after)
            incoming[i] = positions[i] - before / len_before * blend
            outgoing[i] = positions[i] + after / len_after * blend

    output = [matrices[0]]
    for i in range(len(matrices) - 1):
        segment_start = outgoing[i]
        segment_end = incoming[i + 1]
        start_pose = _transform(segment_start, matrix_to_quaternion(matrices[i][:3, :3]))
        end_pose = _transform(segment_end, matrix_to_quaternion(matrices[i + 1][:3, :3]))
        _append_line(output, start_pose, end_pose, position_step, rotation_step)

        corner = i + 1
        if corner < len(matrices) - 1:
            p0, p1, p2 = incoming[corner], positions[corner], outgoing[corner]
            estimated_length = np.linalg.norm(p1 - p0) + np.linalg.norm(p2 - p1)
            count = max(4, int(math.ceil(estimated_length / position_step)))
            orientation = matrix_to_quaternion(matrices[corner][:3, :3])
            for j in range(1, count + 1):
                u = j / count
                position = (1.0 - u) ** 2 * p0 + 2.0 * (1.0 - u) * u * p1 + u**2 * p2
                output.append(_transform(position, orientation))
    return output


def _spline_waypoints(poses, position_step, rotation_step, tangent_scale):
    """Sample a waypoint-interpolating Catmull-Rom spline and SLERP orientation."""
    matrices = [pose_to_matrix(pose) for pose in poses]
    if len(matrices) < 2:
        raise MotionError("moves requires at least one target waypoint")
    points = [matrix[:3, 3] for matrix in matrices]
    orientations = [matrix_to_quaternion(matrix[:3, :3]) for matrix in matrices]
    output = [matrices[0]]
    scale = float(tangent_scale)
    for segment in range(len(matrices) - 1):
        p0, p1 = points[segment], points[segment + 1]
        previous = points[max(0, segment - 1)]
        following = points[min(len(points) - 1, segment + 2)]
        m0 = scale * (p1 - previous)
        m1 = scale * (following - p0)
        angle = _rotation_distance(orientations[segment], orientations[segment + 1])
        chord = float(np.linalg.norm(p1 - p0))
        count = max(4, int(math.ceil(chord / position_step)), int(math.ceil(angle / rotation_step)))
        for sample in range(1, count + 1):
            u = sample / count
            u2, u3 = u * u, u * u * u
            h00 = 2.0 * u3 - 3.0 * u2 + 1.0
            h10 = u3 - 2.0 * u2 + u
            h01 = -2.0 * u3 + 3.0 * u2
            h11 = u3 - u2
            position = h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1
            quaternion = slerp(orientations[segment], orientations[segment + 1], u)
            output.append(_transform(position, quaternion))
    return output


def _circular_arc_waypoints(
    start_transform,
    waypoint_poses,
    position_step,
    rotation_step,
):
    """Generate a continuous circular arc or closed-circle trajectory from three points."""
    try:
        waypoint_poses = list(waypoint_poses)
    except TypeError as exc:
        raise PathPlanningError(
            "movec requires via_pose and target_pose, or at least two arc poses in order"
        ) from exc
    if len(waypoint_poses) < 2:
        raise PathPlanningError(
            "movec requires at least one via point on the arc and one target point"
        )

    matrices = [start_transform]
    try:
        matrices.extend(pose_to_matrix(pose) for pose in waypoint_poses)
    except (TypeError, ValueError, MotionError) as exc:
        raise PathPlanningError(f"movec pose is invalid: {exc}") from exc

    positions = [matrix[:3, 3] for matrix in matrices]
    start = positions[0]
    first = positions[1]
    second = positions[2]
    a = first - start
    b = second - start
    normal = np.cross(a, b)
    normal_squared = float(np.dot(normal, normal))
    scale = max(float(np.linalg.norm(a)), float(np.linalg.norm(b)), 1.0)
    if normal_squared <= (1e-9 * scale**2) ** 2:
        raise PathPlanningError(
            "movec start, via, and target points are approximately collinear; the arc cannot be uniquely determined"
        )

    center_offset = (
        float(np.dot(a, a)) * np.cross(b, normal)
        + float(np.dot(b, b)) * np.cross(normal, a)
    ) / (2.0 * normal_squared)
    center = start + center_offset
    radius = float(np.linalg.norm(start - center))
    normal_unit = normal / math.sqrt(normal_squared)
    basis_u = (start - center) / radius
    basis_v = np.cross(normal_unit, basis_u)

    position_tolerance = max(1e-5, min(1e-4, float(position_step) * 0.02))
    angles = [0.0]
    for index, position in enumerate(positions[1:], start=1):
        radial = position - center
        plane_error = abs(float(np.dot(radial, normal_unit)))
        radius_error = abs(float(np.linalg.norm(radial)) - radius)
        if plane_error > position_tolerance or radius_error > position_tolerance:
            raise PathPlanningError(
                f"movec via point {index}/{len(positions) - 1} is not on the same circle: "
                f"plane deviation={plane_error:.6f} m, radius deviation={radius_error:.6f} m,"
                f"allowed deviation={position_tolerance:.6f} m"
            )

        angle = math.atan2(
            float(np.dot(radial, basis_v)),
            float(np.dot(radial, basis_u)),
        )
        if angle < 0.0:
            angle += 2.0 * math.pi
        while angle <= angles[-1] + 1e-8:
            angle += 2.0 * math.pi
        angles.append(angle)

    closed = (
        float(np.linalg.norm(positions[-1] - start)) <= position_tolerance
        and _rotation_distance(
            matrix_to_quaternion(start_transform[:3, :3]),
            matrix_to_quaternion(matrices[-1][:3, :3]),
        ) <= 1e-3
    )
    total_angle = angles[-1]
    if closed:
        if abs(total_angle - 2.0 * math.pi) > 1e-3:
            raise PathPlanningError(
                "movec closed-circle trajectory must go exactly once around in the same direction"
            )
        total_angle = 2.0 * math.pi
        angles[-1] = total_angle
        matrices[-1] = start_transform.copy()
    elif total_angle >= 2.0 * math.pi - 1e-8:
        raise PathPlanningError(
            "movec open arc cannot make a full revolution; for a closed circle, use the start point as the final pose"
        )

    start_pose = Pose.from_matrix(start_transform)
    end_pose = Pose.from_matrix(matrices[-1])
    orientation_angle = _rotation_distance(
        start_pose.quaternion_xyzw,
        end_pose.quaternion_xyzw,
    )
    transforms = []
    fractions = [0.0]
    previous_angle = 0.0
    for next_angle in angles[1:]:
        delta_angle = next_angle - previous_angle
        position_distance = radius * delta_angle
        count = max(
            1,
            int(math.ceil(position_distance / float(position_step))),
            int(math.ceil(orientation_angle * delta_angle
                          / total_angle / float(rotation_step))),
        )
        for sample_index in range(1, count + 1):
            angle = previous_angle + delta_angle * sample_index / count
            fraction = angle / total_angle
            position = center + radius * (
                basis_u * math.cos(angle) + basis_v * math.sin(angle)
            )
            transform = interpolate_pose(
                start_transform,
                matrices[-1],
                fraction,
            )
            transform[:3, 3] = position
            transforms.append(transform)
            fractions.append(fraction)
        previous_angle = next_angle

    if not transforms:
        raise PathPlanningError("movec did not generate any valid arc sample points")
    return transforms, fractions, radius, total_angle, closed


class MotionPlanner:
    def __init__(self, kinematics, ik, config):
        self.kinematics = kinematics
        self.ik = ik
        self.config = config
        self._collision_checker = SelfCollisionChecker(kinematics, config["kinematics"]["self_collision"])
        self._cancel_event = None
        self._next_background_yield_at = time.monotonic()

    def set_cancel_event(self, event):
        """Set the cancellation token used by the current serialized planning task."""
        self._cancel_event = event

    def _check_cancelled(self):
        if self._cancel_event is not None and self._cancel_event.is_set():
            raise PathPlanningError("motion planning cancelled")
        now = time.monotonic()
        if now >= self._next_background_yield_at:
            # Yield the interpreter periodically during planning so feedback reception and control monitor threads are not delayed.
            time.sleep(0)
            self._next_background_yield_at = (
                time.monotonic() + _BACKGROUND_THREAD_YIELD_INTERVAL_S
            )
        if self._cancel_event is not None and self._cancel_event.is_set():
            raise PathPlanningError("motion planning cancelled")

    def _limits(self):
        return [dict(motor["limits"]) for motor in self.config["motors"].values()]

    @staticmethod
    def _validated_speed_scale(speed_scale):
        try:
            value = float(speed_scale)
        except (TypeError, ValueError) as exc:
            raise PathPlanningError("speed_scale must be a finite number in [0.01, 1]") from exc
        if isinstance(speed_scale, bool) or not math.isfinite(value) or not 0.01 <= value <= 1.0:
            raise PathPlanningError("speed_scale must be a finite number in [0.01, 1]")
        return value

    @staticmethod
    def _validated_positive_speed(value, name):
        try:
            speed = float(value)
        except (TypeError, ValueError) as exc:
            raise PathPlanningError(f"{name} must be a finite positive number") from exc
        if isinstance(value, bool) or not math.isfinite(speed) or speed <= 0.0:
            raise PathPlanningError(f"{name} must be a finite positive number")
        return speed

    def _limits_for_speed(self, speed_scale, slowdown=1.0, joint_speed_rad_s=None):
        scale = self._validated_speed_scale(speed_scale)
        try:
            slowdown = float(slowdown)
        except (TypeError, ValueError) as exc:
            raise PathPlanningError("internal slowdown must be a finite number in (0, 1]") from exc
        if not math.isfinite(slowdown) or not 0.0 < slowdown <= 1.0:
            raise PathPlanningError("internal slowdown must be a finite number in (0, 1]")
        limits = self._limits()
        requested_joint_speed = (
            None if joint_speed_rad_s is None else
            self._validated_positive_speed(joint_speed_rad_s, "joint_speed_rad_s")
        )
        for joint_limits in limits:
            if requested_joint_speed is not None:
                configured_velocity = float(joint_limits["velocity"])
                joint_limits["velocity"] = min(
                    configured_velocity, requested_joint_speed,
                )
            joint_limits["velocity"] *= scale * slowdown
            joint_limits["acceleration"] *= scale * slowdown**2
            joint_limits["jerk"] *= scale * slowdown**3
        return limits

    def _limits_for_cartesian_speed(self, speed_scale, slowdown=1.0):
        """Build Cartesian-path joint limits without applying movej speed caps.

        A Cartesian m/s request is independent of the YAML joint velocity
        limits.  The derived joint velocity is only bounded here by the motor
        protocol's representable dq range; joint acceleration and jerk remain
        host-side trajectory constraints.
        """
        scale = self._validated_speed_scale(speed_scale)
        try:
            slowdown = float(slowdown)
        except (TypeError, ValueError) as exc:
            raise PathPlanningError("internal slowdown must be a finite number in (0, 1]") from exc
        if not math.isfinite(slowdown) or not 0.0 < slowdown <= 1.0:
            raise PathPlanningError("internal slowdown must be a finite number in (0, 1]")
        limits = self._limits()
        for joint_limits, motor in zip(limits, self.config["motors"].values()):
            gear_ratio = float(motor["gear_ratio"])
            protocol_velocity = float(motor["protocol"]["dq_max"]) / gear_ratio
            joint_limits["velocity"] = protocol_velocity * scale * slowdown
            joint_limits["acceleration"] *= scale**2 * slowdown**2
            joint_limits["jerk"] *= scale**3 * slowdown**3
        return limits

    @staticmethod
    def _pose_description(transform):
        pose = Pose.from_matrix(transform)
        return (
            f"xyz=({pose.x:.4f}, {pose.y:.4f}, {pose.z:.4f}) m, "
            f"rpy=({pose.roll:.4f}, {pose.pitch:.4f}, {pose.yaw:.4f}) rad"
        )

    def _singularity_error(self, motion_name, samples, ratios, index, reason):
        q = samples[index]
        pose = self.kinematics.forward(q)
        return PathPlanningError(
            f"{motion_name} path singularity check failed: joint path sample {index + 1}/{len(samples)}, "
            f"singularity_ratio={ratios[index]:.6f}, "
            f"threshold={self.ik.cfg['singularity_minimum_ratio']:.6f}; "
            f"{self._pose_description(pose)}; {reason}"
        )

    def _ik_failure_diagnostic(self, seed, goal):
        """Report measurable IK context without guessing a single root cause."""
        seed = np.asarray(seed, dtype=float)
        lower, upper = self.ik.lower, self.ik.upper
        clearance = np.minimum(seed - lower, upper - seed)
        axis = int(np.argmin(clearance))
        side = "lower" if seed[axis] - lower[axis] <= upper[axis] - seed[axis] else "upper"
        ratio = float(self.ik.singularity_ratio(seed))
        current = self.kinematics.forward(seed)
        goal_matrix = pose_to_matrix(goal)
        position_error = float(np.linalg.norm(goal_matrix[:3, 3] - current[:3, 3]))
        rotation_error = _rotation_distance(
            matrix_to_quaternion(current[:3, :3]), matrix_to_quaternion(goal_matrix[:3, :3]),
        )
        minimum_ratio = float(self.ik.cfg["singularity_minimum_ratio"])
        warning_ratio = float(self.ik.cfg["singularity_warning_ratio"])
        if ratio < minimum_ratio:
            singularity_status = "current IK seed is already within the singularity rejection threshold"
        elif ratio < warning_ratio:
            singularity_status = "current IK seed is near the singularity warning threshold"
        else:
            singularity_status = "current IK seed is not within the configured singularity thresholds; the target may still be unreachable or constrained by joint limits"
        return (
            f"diagnostic={singularity_status}, seed_singularity_ratio={ratio:.6f}; "
            f"nearest joint limit=joint{axis + 1} {side}, margin={clearance[axis]:.6f} rad; "
            f"residual from current seed to target delta_xyz={position_error:.6f} m, delta_R={rotation_error:.6f} rad"
        )

    def _validate_joint_limits_path(self, path, *, motion_name):
        lower = np.asarray([m["limits"]["q_min"] for m in self.config["motors"].values()])
        upper = np.asarray([m["limits"]["q_max"] for m in self.config["motors"].values()])
        for point_index, point in enumerate(path, start=1):
            q = np.asarray(point, dtype=float)
            if q.shape != lower.shape or not np.all(np.isfinite(q)):
                raise PathPlanningError(
                    f"{motion_name} path joint data is invalid: path point {point_index}/{len(path)} "
                    f"must contain 7 finite joint angles; trajectory not dispatched"
                )
            outside = np.flatnonzero((q < lower - 1e-9) | (q > upper + 1e-9))
            if outside.size:
                axis = int(outside[0])
                raise PathPlanningError(
                    f"{motion_name} path joint limit violation: path point {point_index}/{len(path)}, "
                    f"joint{axis + 1}={q[axis]:.6f} rad, allowed range "
                    f"[{lower[axis]:.6f}, {upper[axis]:.6f}] rad; trajectory not dispatched"
                )

    @staticmethod
    def _validate_repeat(repeat, motion_name):
        if not isinstance(repeat, bool):
            raise PathPlanningError(f"{motion_name} repeat must be a bool")
        return repeat

    def _repeat_out_and_back(
        self, current_q, planned, repeat, *, motion_name, cartesian_motion,
    ):
        """Preflight one out-and-back cycle, then keep running with a sampler instead of copying the trajectory per cycle."""
        if not repeat:
            return planned

        samples, _, _ = planned
        try:
            sampler = BidirectionalJointPathSampler(samples)
        except (TypeError, ValueError) as exc:
            raise PathPlanningError(f"{motion_name} periodic trajectory construction failed: {exc}") from exc

        checked = self.plan_sampled_joint_trajectory(
            current_q,
            sampler,
            sampler.period_s,
            repeat_period_s=sampler.period_s,
            speed_scale=1.0,
            cartesian_motion=cartesian_motion,
        )
        checked_samples, sample_period, _ = checked
        repeating_samples = RepeatingJointTrajectorySamples(
            sampler,
            sampler.period_s,
            0.0,
            sample_period,
            time_scale=checked_samples.time_scale,
            limit_diagnostics=checked_samples.limit_diagnostics,
        )
        return repeating_samples, sample_period, math.inf

    def movej(
        self, current_q, target_q, *, speed_scale=1.0,
        joint_speed_rad_s=None, linear_speed_m_s=None, repeat=False,
        motion_name="movej",
    ):
        repeat = self._validate_repeat(repeat, motion_name)
        path = self.movej_path(current_q, target_q)
        planned = self._retime(
            path,
            motion_name=motion_name,
            check_singularity=False,
            speed_scale=speed_scale,
            joint_speed_rad_s=joint_speed_rad_s,
            linear_speed_m_s=linear_speed_m_s,
        )
        return self._repeat_out_and_back(
            current_q, planned, repeat,
            motion_name=motion_name, cartesian_motion=False,
        )

    def movej_path(self, current_q, target_q):
        """Generate only the movej joint-space geometric path without time parameterization."""
        current = np.asarray(current_q, dtype=float)
        target = np.asarray(target_q, dtype=float)
        lower = np.asarray([m["limits"]["q_min"] for m in self.config["motors"].values()])
        upper = np.asarray([m["limits"]["q_max"] for m in self.config["motors"].values()])
        if current.shape != (7,) or not np.all(np.isfinite(current)):
            raise PathPlanningError("movej path start point is invalid: 7 finite joint angles are required")
        if target.shape != (7,) or not np.all(np.isfinite(target)):
            raise PathPlanningError("movej path target point is invalid: 7 finite joint angles are required")
        outside = np.flatnonzero((target < lower) | (target > upper))
        if outside.size:
            index = int(outside[0])
            name = f"joint{index + 1}"
            raise PathPlanningError(
                f"movej path is unreachable: {name} target angle {target[index]:.6f} rad is outside limits "
                f"[{lower[index]:.6f}, {upper[index]:.6f}] rad"
            )
        return np.vstack((current, target))

    def movep_endpoint(
        self,
        current_q,
        target_pose,
        *,
        linear_speed_m_s=None,
        speed_scale=1.0,
    ):
        """Solve for the TCP endpoint and reach it along a joint-space trajectory under the linear speed limit; intermediate TCP path is unconstrained."""
        current = np.asarray(current_q, dtype=float)
        if current.shape != (7,) or not np.all(np.isfinite(current)):
            raise PathPlanningError("movep endpoint start point is invalid: 7 finite joint angles are required")
        self.movej_path(current, current)
        goal = pose_to_matrix(target_pose)
        lower = np.asarray(self.ik.lower, dtype=float)
        upper = np.asarray(self.ik.upper, dtype=float)
        span = np.maximum(upper - lower, 1e-9)

        seeds = [current.copy(), 0.5 * (lower + upper)]
        rng = np.random.default_rng(73041)
        local = current + rng.normal(0.0, 0.55, size=(6, 7))
        global_seeds = rng.uniform(lower, upper, size=(16, 7))
        seeds.extend(np.clip(row, lower, upper) for row in local)
        seeds.extend(global_seeds)
        seed_array = np.asarray(seeds, dtype=float)
        goals = np.repeat(goal[None, :, :], len(seed_array), axis=0)
        self._check_cancelled()
        solutions, converged = self.ik.solve_matrices_batch(
            goals,
            seed_array,
            cancel_event=self._cancel_event,
        )
        position_tolerance = float(self.ik.cfg["position_tolerance_m"])
        rotation_tolerance = float(self.ik.cfg["rotation_tolerance_rad"])
        candidates = []
        best_residual = None
        best_residual_score = math.inf
        for index, solution in enumerate(solutions):
            self._check_cancelled()
            q = np.asarray(solution, dtype=float)
            if q.shape != (7,) or not np.all(np.isfinite(q)):
                continue
            actual = self.kinematics.forward(q)
            position_error = float(np.linalg.norm(goal[:3, 3] - actual[:3, 3]))
            rotation_error = _rotation_distance(
                matrix_to_quaternion(actual[:3, :3]),
                matrix_to_quaternion(goal[:3, :3]),
            )
            residual_score = (
                position_error / max(position_tolerance, 1e-12)
                + rotation_error / max(rotation_tolerance, 1e-12)
            )
            if residual_score < best_residual_score:
                best_residual_score = residual_score
                best_residual = (position_error, rotation_error)
            if (
                not converged[index]
                or position_error > position_tolerance
                or rotation_error > rotation_tolerance
                or np.any(q < lower - 1e-9)
                or np.any(q > upper + 1e-9)
            ):
                continue

            normalized_travel = float(np.linalg.norm((q - current) / span))
            normalized_margin = np.minimum((q - lower) / span, (upper - q) / span)
            limit_cost = float(np.sum(1.0 / np.maximum(normalized_margin, 0.02) ** 2))
            singularity_ratio = float(self.ik.singularity_ratio(q))
            score = (
                normalized_travel
                + 0.002 * limit_cost
                + 0.01 / max(singularity_ratio, 1e-3)
            )
            candidates.append((score, q.copy(), position_error, rotation_error, singularity_ratio))

        if not candidates:
            position_error, rotation_error = best_residual or (math.inf, math.inf)
            raise PathPlanningError(
                "movep endpoint target IK found no solution satisfying joint limits and accuracy requirements: "
                f"tried {len(seed_array)} initial seeds, best residual delta_xyz={position_error:.6f} m, "
                f"delta_R={rotation_error:.6f} rad; the target may be unreachable or the current IK seeds may not cover it; trajectory not dispatched"
            )

        _, target_q, position_error, rotation_error, singularity_ratio = min(
            candidates,
            key=lambda item: item[0],
        )
        _LOGGER.info(
            "[MoveP endpoint IK] selected joint solution q=%s; TCP residual delta_xyz=%.6f m, delta_R=%.6f rad; "
            "singularity_ratio=%.6f; candidates=%d",
            np.array2string(target_q, precision=4, separator=", "),
            position_error,
            rotation_error,
            singularity_ratio,
            len(candidates),
        )
        if linear_speed_m_s is None:
            linear_speed_m_s = float(self.config["motion"]["cartesian_velocity_m_s"])
        return self.movej(
            current,
            target_q,
            speed_scale=speed_scale,
            linear_speed_m_s=linear_speed_m_s,
            motion_name="movep_endpoint",
        )

    def replay_joint_trajectory(
        self, current_q, times_s, waypoints, *, speed_scale=1.0,
        feedback_timestamps_s=None, record_hz=100.0, knot_hz=30.0,
        smoothing_window=31, smoothing_polyorder=3, smoothing_passes=1,
        check_self_collision=False,
    ):
        """Replay timestamped joint samples, retaining their timing unless limits require slowing."""
        current = np.asarray(current_q, dtype=float)
        path = np.asarray(waypoints, dtype=float)
        if current.shape != (7,) or not np.all(np.isfinite(current)):
            raise PathPlanningError("continuous trajectory replay start joint feedback is invalid: 7 finite angles are required")
        if path.ndim != 2 or path.shape[1:] != (7,) or len(path) < 2:
            raise PathPlanningError("continuous trajectory replay requires at least two seven-axis joint samples")
        if not np.all(np.isfinite(path)):
            raise PathPlanningError("continuous trajectory replay contains non-finite joint angles")
        position_tolerance = float(self.config["motion"]["settle_position_tolerance_rad"])
        start_error = float(np.max(np.abs(path[0] - current)))
        if start_error > position_tolerance:
            raise PathPlanningError(
                f"continuous trajectory replay start is discontinuous with the current position: maximum joint difference {start_error:.6f} rad, "
                f"allowed {position_tolerance:.6f} rad; movej to the recorded start point first"
            )

        period = 1.0 / float(self.config["transport"]["loop_hz"])
        lower = np.asarray([motor["limits"]["q_min"] for motor in self.config["motors"].values()])
        upper = np.asarray([motor["limits"]["q_max"] for motor in self.config["motors"].values()])
        try:
            planned = plan_recorded_joint_trajectory(
                times_s,
                path,
                self._limits(),
                period,
                lower,
                upper,
                speed_scale=speed_scale,
                feedback_timestamps_s=feedback_timestamps_s,
                feedback_gap_limit_s=float(self.config["transport"]["feedback_timeout_s"]),
                sample_velocity_limits=[
                    float(motor["protocol"]["dq_max"]) / float(motor["gear_ratio"])
                    for motor in self.config["motors"].values()
                ],
                record_hz=record_hz,
                knot_hz=knot_hz,
                smoothing_window=smoothing_window,
                smoothing_polyorder=smoothing_polyorder,
                smoothing_passes=smoothing_passes,
                cancel_check=self._check_cancelled,
            )
        except (TypeError, ValueError) as exc:
            raise PathPlanningError(f"continuous trajectory replay planning failed: {exc}") from exc
        samples, _, _ = planned
        if check_self_collision:
            dense_path = np.asarray([samples[index][0] for index in range(len(samples))])
            self._validate_self_collision_path(dense_path, motion_name="continuous trajectory replay")
        return planned

    def plan_sampled_joint_trajectory(
        self,
        current_q,
        sampler,
        duration_s,
        *,
        endpoint_ramp_s=0.0,
        repeat_period_s=None,
        speed_scale=1.0,
        auto_scale=True,
        cartesian_motion=False,
    ):
        """Plan a callback-defined joint trajectory without storing its samples.

        ``sampler(t)`` returns ``(q, dq, ddq, jerk)`` for source time ``t``.
        Repeated trajectories are preflighted over one period and their two
        endpoint ramps, regardless of how many cycles will execute.
        """
        current = np.asarray(current_q, dtype=float)
        if current.shape != (7,) or not np.all(np.isfinite(current)):
            raise PathPlanningError("sampled trajectory requires seven finite current joint positions")
        if not callable(sampler):
            raise PathPlanningError("sampler must be a callable time function")
        try:
            source_duration = float(duration_s)
            ramp = float(endpoint_ramp_s)
        except (TypeError, ValueError) as exc:
            raise PathPlanningError("duration_s and endpoint_ramp_s must be finite numbers") from exc
        if isinstance(duration_s, bool) or not math.isfinite(source_duration) or source_duration <= 0.0:
            raise PathPlanningError("duration_s must be finite and greater than zero")
        if isinstance(endpoint_ramp_s, bool) or not math.isfinite(ramp) or ramp < 0.0:
            raise PathPlanningError("endpoint_ramp_s must be finite and non-negative")
        if ramp >= source_duration:
            raise PathPlanningError("endpoint_ramp_s must be shorter than the source trajectory duration")
        requested_scale = self._validated_speed_scale(speed_scale)
        if not isinstance(auto_scale, bool):
            raise PathPlanningError("auto_scale must be a bool")
        if not isinstance(cartesian_motion, bool):
            raise PathPlanningError("cartesian_motion must be a bool")

        repeat_period = None
        if repeat_period_s is not None:
            try:
                repeat_period = float(repeat_period_s)
            except (TypeError, ValueError) as exc:
                raise PathPlanningError("repeat_period_s must be a finite positive number") from exc
            if (
                isinstance(repeat_period_s, bool)
                or not math.isfinite(repeat_period)
                or repeat_period <= 0.0
            ):
                raise PathPlanningError("repeat_period_s must be a finite positive number")
            cycles = round(source_duration / repeat_period)
            if cycles < 1 or not math.isclose(
                source_duration, cycles * repeat_period, rel_tol=1e-9, abs_tol=1e-9,
            ):
                raise PathPlanningError("duration_s must be an integer number of repeat_period_s cycles")

        period = 1.0 / float(self.config["transport"]["loop_hz"])
        trajectory = TimeSampledJointTrajectory(
            sampler, source_duration, ramp, period, repeat_period_s=repeat_period,
        )
        try:
            first = trajectory._source_sample(0.0)
            last = trajectory._source_sample(source_duration)
        except Exception as exc:
            raise PathPlanningError(f"sampled trajectory callback failed: {exc}") from exc

        position_tolerance = float(self.config["motion"]["settle_position_tolerance_rad"])
        start_error = float(np.max(np.abs(first[0] - current)))
        if start_error > position_tolerance:
            raise PathPlanningError(
                f"sampled trajectory start differs from measured joints by {start_error:.6f} rad; "
                f"allowed {position_tolerance:.6f} rad. Move to the trajectory start first."
            )
        if ramp == 0.0:
            for label, values in (("start", first), ("end", last)):
                if np.max(np.abs(values[1])) > 1e-6 or np.max(np.abs(values[2])) > 1e-5:
                    raise PathPlanningError(
                        f"sampled trajectory {label} must have zero velocity and acceleration "
                        "when endpoint_ramp_s is zero"
                    )
        if repeat_period is not None:
            tolerances = (1e-7, 1e-6, 1e-5, 1e-4)
            labels = ("position", "velocity", "acceleration", "jerk")
            cycle_offsets = {0.0, max(0, cycles - 2) * repeat_period}
            for cycle_offset in cycle_offsets:
                for fraction in np.linspace(0.0, 1.0, 9):
                    source_time = cycle_offset + float(fraction * repeat_period)
                    try:
                        at_start = trajectory._source_sample(source_time)
                        at_end = trajectory._source_sample(source_time + repeat_period)
                    except Exception as exc:
                        raise PathPlanningError(
                            f"sampled trajectory callback failed during repeat check at "
                            f"t={source_time:.6f}s: {exc}"
                        ) from exc
                    for label, left, right, tolerance in zip(labels, at_start, at_end, tolerances):
                        mismatch = float(np.max(np.abs(left - right)))
                        if mismatch > tolerance:
                            raise PathPlanningError(
                                f"sampler does not repeat at repeat_period_s for {label}: "
                                f"difference at t={source_time:.6f}s is {mismatch:.6g}"
                            )
            for label, at_start, at_end, tolerance in zip(labels, first, last, tolerances):
                mismatch = float(np.max(np.abs(at_start - at_end)))
                if mismatch > tolerance:
                    raise PathPlanningError(
                        f"sampler endpoint does not close for repeated trajectory {label}: "
                        f"difference {mismatch:.6g}"
                    )

        motors = list(self.config["motors"].values())
        lower = np.asarray([motor["limits"]["q_min"] for motor in motors], dtype=float)
        upper = np.asarray([motor["limits"]["q_max"] for motor in motors], dtype=float)
        velocity_limits = np.asarray([
            (
                float(motor["protocol"]["dq_max"]) / float(motor["gear_ratio"])
                if cartesian_motion else
                min(
                    float(motor["limits"]["velocity"]),
                    float(motor["protocol"]["dq_max"]) / float(motor["gear_ratio"]),
                )
            )
            for motor in motors
        ])
        acceleration_limits = np.asarray([float(motor["limits"]["acceleration"]) for motor in motors])
        jerk_limits = np.asarray([float(motor["limits"]["jerk"]) for motor in motors])
        for name, limits in (
            ("velocity", velocity_limits),
            ("acceleration", acceleration_limits),
            ("jerk", jerk_limits),
        ):
            if np.any(~np.isfinite(limits)) or np.any(limits <= 0.0):
                raise PathPlanningError(f"configured joint {name} limits must be positive and finite")

        try:
            if isinstance(sampler, LocallyAdaptiveTrajectorySamples):
                local_sampler = sampler
            else:
                local_sampler = LocallyAdaptiveTrajectorySamples(
                    sampler,
                    source_duration,
                    period,
                    repeat_period_s=repeat_period,
                    check_period_s=min(0.002, period * 0.5),
                )
            if auto_scale:
                local_sampler.adapt_to_limits(
                    velocity_limits,
                    acceleration_limits,
                    jerk_limits,
                    margin=1.02,
                    cancel_check=self._check_cancelled,
                )
            sampler = local_sampler
            source_duration = local_sampler.duration_s
            repeat_period = local_sampler.repeat_period_s
            cycles = (
                None if repeat_period is None else
                int(round(source_duration / repeat_period))
            )
            trajectory = TimeSampledJointTrajectory(
                sampler,
                source_duration,
                ramp,
                period,
                repeat_period_s=repeat_period,
            )
        except (TypeError, ValueError, FloatingPointError) as exc:
            raise PathPlanningError(f"locally adaptive speed planning failed: {exc}") from exc

        # Before planning, check densely at >= 1 kHz, but keep only the peak results.
        # For long periodic motions, check only one period rather than iterating over all periods.
        check_step = min(0.001, period * 0.25)
        if repeat_period is not None:
            check_step = min(check_step, repeat_period / 256.0)
        if repeat_period is None:
            check_ranges = [(0.0, trajectory.base_duration_s)]
        elif ramp == 0.0:
            check_ranges = [(0.0, repeat_period)]
        else:
            check_ranges = [(0.0, ramp)]
            body_start = ramp
            body_end = min(source_duration, body_start + repeat_period)
            if body_end > body_start:
                check_ranges.append((body_start, body_end))
            check_ranges.append((source_duration, trajectory.base_duration_s))

        peak_velocity = np.zeros(7, dtype=float)
        peak_acceleration = np.zeros(7, dtype=float)
        peak_jerk = np.zeros(7, dtype=float)
        for range_start, range_end in check_ranges:
            self._check_cancelled()
            intervals = max(1, int(math.ceil((range_end - range_start) / check_step)))
            execution_times = np.linspace(range_start, range_end, intervals + 1)
            for start in range(0, len(execution_times), 512):
                self._check_cancelled()
                times = execution_times[start:start + 512]
                try:
                    q_values, dq_values, ddq_values, jerk_values = (
                        trajectory.evaluate_many(times, time_scale=1.0)
                    )
                except Exception as exc:
                    raise PathPlanningError(
                        f"sampled trajectory callback failed at "
                        f"t={times[0]:.6f}s: {exc}"
                    ) from exc
                outside = np.argwhere(
                    (q_values < lower[None, :] - 1e-9)
                    | (q_values > upper[None, :] + 1e-9)
                )
                if outside.size:
                    row, axis = (int(value) for value in outside[0])
                    raise PathPlanningError(
                        f"sampled trajectory exceeds joint{axis + 1} limits at "
                        f"t={times[row]:.6f}s: {q_values[row, axis]:.6f} rad, "
                        f"allowed [{lower[axis]:.6f}, {upper[axis]:.6f}] rad"
                    )
                peak_velocity = np.maximum(
                    peak_velocity,
                    np.max(np.abs(dq_values), axis=0),
                )
                peak_acceleration = np.maximum(
                    peak_acceleration,
                    np.max(np.abs(ddq_values), axis=0),
                )
                peak_jerk = np.maximum(
                    peak_jerk,
                    np.max(np.abs(jerk_values), axis=0),
                )
        dynamic_peaks = {
            "velocity": peak_velocity,
            "acceleration": peak_acceleration,
            "jerk": peak_jerk,
        }
        limits_by_name = {
            "velocity": velocity_limits,
            "acceleration": acceleration_limits,
            "jerk": jerk_limits,
        }
        exponents = {"velocity": 1, "acceleration": 2, "jerk": 3}
        margin = 1.02
        requested_peaks = {
            name: values * requested_scale**exponents[name] * margin
            for name, values in dynamic_peaks.items()
        }
        ratios = {
            name: requested_peaks[name] / limits_by_name[name]
            for name in dynamic_peaks
        }
        stretch = max(
            1.0,
            float(np.max(ratios["velocity"])),
            float(np.max(np.sqrt(ratios["acceleration"]))),
            float(np.max(np.cbrt(ratios["jerk"]))),
        )
        if stretch > 1.0 and not auto_scale:
            metric = max(ratios, key=lambda name: float(np.max(ratios[name])))
            axis = int(np.argmax(ratios[metric]))
            units = {"velocity": "rad/s", "acceleration": "rad/s^2", "jerk": "rad/s^3"}
            raise PathPlanningError(
                f"sampled trajectory exceeds joint{axis + 1} {metric} limit: "
                f"{requested_peaks[metric][axis]:.4f}/{limits_by_name[metric][axis]:.4f} "
                f"{units[metric]} with speed_scale={requested_scale:.4f}"
            )
        time_scale = requested_scale / stretch
        if repeat_period is not None:
            minimum_period = 20.0 * period
            if repeat_period / time_scale < minimum_period:
                sampling_scale = repeat_period / minimum_period
                if not auto_scale:
                    raise PathPlanningError(
                        f"sampled trajectory period after scaling is shorter than 20 control cycles "
                        f"({repeat_period / time_scale:.6f}s < {minimum_period:.6f}s)"
                    )
                time_scale = min(time_scale, sampling_scale)
        minimum_duration = float(self.config["motion"]["minimum_duration_s"])
        if trajectory.base_duration_s / time_scale < minimum_duration:
            time_scale = min(time_scale, trajectory.base_duration_s / minimum_duration)

        diagnostics = {}
        for name, exponent in exponents.items():
            ratio = ratios[name]
            axis = int(np.argmax(ratio))
            diagnostics[name] = {
                "joint": axis + 1,
                "peak": float(requested_peaks[name][axis]),
                "limit": float(limits_by_name[name][axis]),
                "ratio": float(ratio[axis]),
                "actual_peak": float(dynamic_peaks[name][axis] * time_scale**exponent),
                "source_peak": float(dynamic_peaks[name][axis]),
                "check_margin": margin,
            }
        diagnostics["local_adaptation"] = {
            "minimum_speed_scale": float(local_sampler.minimum_local_speed_scale),
            "residual_global_scale": float(time_scale / requested_scale),
        }

        if self._collision_checker.enabled:
            collision_cfg = self.config["kinematics"]["self_collision"]
            joint_step = float(collision_cfg["sample_step_rad"])
            max_velocity = max(float(np.max(peak_velocity)), 1e-6)
            collision_step = min(0.01, joint_step / (2.0 * max_velocity))
            collision_duration = repeat_period if repeat_period is not None else source_duration
            collision_intervals = max(1, int(math.ceil(collision_duration / collision_step)))
            for sample_index in range(collision_intervals + 1):
                self._check_cancelled()
                source_time = collision_duration * sample_index / collision_intervals
                try:
                    q = trajectory._source_sample(source_time)[0]
                except Exception as exc:
                    raise PathPlanningError(
                        f"sampled trajectory callback failed during collision check "
                        f"at t={source_time:.6f}s: {exc}"
                    ) from exc
                hit = self._collision_checker.check(q)
                if hit is not None:
                    pose = self.kinematics.forward(q)
                    detail = (
                        f"URDF envelopes overlap by about {hit.penetration_m:.4f} m"
                        if hit.envelope_overlap else
                        f"URDF envelope clearance {hit.distance_m:.4f} m is below "
                        f"{hit.required_distance_m:.4f} m"
                    )
                    raise PathPlanningError(
                        f"sampled trajectory self-collision at sample {sample_index + 1}/"
                        f"{collision_intervals + 1}: {hit.link_a} and {hit.link_b}; {detail}; "
                        f"{self._pose_description(pose)}"
                    )

        trajectory = TimeSampledJointTrajectory(
            sampler,
            source_duration,
            ramp,
            period,
            time_scale,
            repeat_period_s=repeat_period,
            limit_diagnostics=diagnostics,
        )
        return trajectory, trajectory.sample_period_s, trajectory.duration_s

    def _cartesian_path_quality(self, path, ratios=None):
        """Return a geometric score: discrete jerk, limit margin, then singularity."""
        values = np.asarray(path, dtype=float)
        lower = np.asarray(self.ik.lower, dtype=float)
        upper = np.asarray(self.ik.upper, dtype=float)
        span = np.maximum(upper - lower, 1e-9)
        clearance = np.minimum(values - lower, upper - values) / span
        minimum_clearance = float(np.min(clearance))
        limit_cost = float(np.mean((0.12 / np.maximum(clearance, 0.02)) ** 2))
        if ratios is None:
            ratios = self.ik.singularity_ratios(values)
        ratios = np.asarray(ratios, dtype=float)
        minimum_ratio = float(np.min(ratios))
        warning = float(self.ik.cfg["singularity_warning_ratio"])
        minimum = float(self.ik.cfg["singularity_minimum_ratio"])
        singularity_cost = float(np.mean(np.where(
            ratios < minimum,
            5.0,
            np.maximum(0.0, (warning - ratios) / max(warning, 1e-12)),
        )))
        if len(values) >= 4:
            third_difference = np.diff(values, n=3, axis=0)
            # The geometric estimate guides whole-path redundancy optimization;
            # the retimer still checks actual time-parameterized joint jerk.
            jerk_cost = float(np.mean(np.sum(third_difference**2, axis=1))) * 1e9
        else:
            jerk_cost = 0.0
        score = jerk_cost + 0.1 * limit_cost + 0.25 * singularity_cost
        return score, jerk_cost, minimum_clearance, minimum_ratio

    def _validate_cartesian_joint_steps(self, path, *, motion_name):
        values = np.asarray(path, dtype=float)
        if len(values) < 2:
            return
        steps = np.abs(np.diff(values, axis=0))
        point, joint = np.unravel_index(int(np.argmax(steps)), steps.shape)
        maximum = float(self.config["motion"]["maximum_joint_step_rad"])
        if float(steps[point, joint]) > maximum + 1e-9:
            raise PathPlanningError(
                f"{motion_name} path continuity check failed after smoothing: sample point {point + 1}/"
                f"{len(values) - 1}, joint{joint + 1} change="
                f"{values[point + 1, joint] - values[point, joint]:+.6f} rad, "
                f"allowed value={maximum:.6f} rad"
            )

    def _cartesian_path_single_direct(
        self, current_q, transforms, *, motion_name,
    ):
        """Build and optimize one continuous IK path without a candidate beam."""
        current_q = np.asarray(current_q, dtype=float)
        transforms = tuple(transforms)
        if not transforms:
            return current_q.reshape(1, -1)
        path, transforms_used = self._cartesian_path_direct(
            current_q,
            transforms,
            motion_name=motion_name,
            return_transforms=True,
        )
        try:
            optimized = self._optimize_cartesian_redundancy_path(
                path,
                transforms_used,
                motion_name=motion_name,
            )
        except (IKError, ValueError, FloatingPointError, np.linalg.LinAlgError) as exc:
            _LOGGER.warning(
                "[redundant posture optimization] %s optimizer numerical solve failed; keeping the initial continuous IK path: %s",
                motion_name,
                exc,
            )
            optimized = path

        def validate(candidate):
            self._validate_joint_limits_path(candidate, motion_name=motion_name)
            self._validate_cartesian_joint_steps(candidate, motion_name=motion_name)
            self._validate_singularity_path(candidate, motion_name=motion_name)

        try:
            validate(optimized)
        except PathPlanningError as optimized_error:
            if np.max(np.abs(optimized - path)) <= 1e-9:
                raise
            try:
                validate(path)
            except PathPlanningError:
                raise optimized_error
            _LOGGER.warning(
                "[redundant posture optimization] %s optimization result failed path hard constraints; keeping the initial continuous IK path: %s",
                motion_name,
                optimized_error,
            )
            optimized = path
        return optimized

    def _optimize_cartesian_redundancy_path(
        self, path, transforms, *, motion_name, closed=False,
    ):
        """Optimize one complete IK path in its task-space null space."""
        values = np.asarray(path, dtype=float).copy()
        try:
            transform_matrices = np.asarray(transforms, dtype=float)
        except (TypeError, ValueError):
            transform_matrices = np.stack(
                [pose_to_matrix(transform) for transform in transforms], axis=0,
            )
        if transform_matrices.shape != (len(transforms), 4, 4):
            transform_matrices = np.stack(
                [pose_to_matrix(transform) for transform in transforms], axis=0,
            )
        if values.ndim != 2 or values.shape[1:] != (7,):
            raise PathPlanningError(f"{motion_name} redundancy optimization requires a seven-axis joint path")
        if values.shape[0] != len(transform_matrices) + 1:
            raise PathPlanningError(f"{motion_name} redundancy optimization path nodes do not match the Cartesian targets")
        if closed and np.max(np.abs(values[0] - values[-1])) > 1e-8:
            raise PathPlanningError(f"{motion_name} closed path start and end joint positions do not match")
        if len(values) < 4:
            return values

        original = values.copy()
        lower = np.asarray(self.ik.lower, dtype=float)
        upper = np.asarray(self.ik.upper, dtype=float)
        span = np.maximum(upper - lower, 1e-9)
        warning_ratio = float(self.ik.cfg["singularity_warning_ratio"])
        singularity_band = max(1.5 * warning_ratio, 1e-9)
        configured_step = float(self.ik.cfg.get("nullspace_step_rad", 0.01))
        if configured_step <= 0.0:
            return values
        step_limit = min(0.03, max(0.005, 2.0 * configured_step))
        maximum_joint_step = float(self.config["motion"]["maximum_joint_step_rad"])

        def objective(candidate):
            scored_path = candidate[:-1] if closed else candidate
            ratios = self.ik.singularity_ratios(scored_path)
            clearance = np.minimum(
                scored_path - lower,
                upper - scored_path,
            ) / span
            singularity_risk = np.clip(
                (singularity_band - ratios) / singularity_band,
                0.0,
                1.0,
            )
            singularity_cost = float(np.mean(singularity_risk**2))
            limit_cost = float(np.mean(
                (0.12 / np.maximum(clearance, 0.02)) ** 2
            ))
            if closed:
                third = (
                    np.roll(scored_path, -3, axis=0)
                    - 3.0 * np.roll(scored_path, -2, axis=0)
                    + 3.0 * np.roll(scored_path, -1, axis=0)
                    - scored_path
                )
            else:
                third = np.diff(scored_path, n=3, axis=0)
            jerk_cost = (
                float(np.mean(np.sum(third**2, axis=1)))
                if third.size else 0.0
            )
            score = 25.0 * singularity_cost + 0.05 * limit_cost + 1e6 * jerk_cost
            return score, singularity_cost, float(np.min(ratios))

        current_objective, current_singularity_cost, current_minimum_ratio = objective(values)
        initial_minimum_ratio = current_minimum_ratio
        accepted_iterations = 0

        for _ in range(_CARTESIAN_REDUNDANCY_OPTIMIZATION_PASSES):
            self._check_cancelled()
            scored_path = values[:-1] if closed else values
            mutable = values[1:-1] if closed else values[1:]
            goals = transform_matrices[:-1] if closed else transform_matrices
            ratios = self.ik.singularity_ratios(scored_path)
            mutable_ratios = ratios[1:]
            band = np.clip(
                (singularity_band - mutable_ratios) / singularity_band,
                0.0,
                1.0,
            )

            singularity_gradient = np.zeros_like(mutable)
            active_singularity = band > 1e-6
            if np.any(active_singularity):
                singularity_gradient[active_singularity] = (
                    self.ik.singularity_ratio_gradients(
                        mutable[active_singularity]
                    )
                )
            singularity_norm = np.linalg.norm(
                singularity_gradient, axis=1, keepdims=True,
            )
            singularity_direction = np.divide(
                singularity_gradient,
                singularity_norm,
                out=np.zeros_like(singularity_gradient),
                where=singularity_norm > 1e-12,
            )
            singularity_direction *= band[:, None]

            fraction = np.clip((mutable - lower) / span, 1e-4, 1.0 - 1e-4)
            clearance = np.minimum(fraction, 1.0 - fraction)
            limit_direction = (
                1.0 / fraction - 1.0 / (1.0 - fraction)
            ) / span
            limit_norm = np.linalg.norm(limit_direction, axis=1, keepdims=True)
            limit_direction = np.divide(
                limit_direction,
                limit_norm,
                out=np.zeros_like(limit_direction),
                where=limit_norm > 1e-12,
            )
            limit_pressure = np.clip((0.18 - clearance) / 0.18, 0.0, 1.0)
            limit_direction *= limit_pressure

            if closed:
                third = (
                    np.roll(scored_path, -3, axis=0)
                    - 3.0 * np.roll(scored_path, -2, axis=0)
                    + 3.0 * np.roll(scored_path, -1, axis=0)
                    - scored_path
                )
                jerk_gradient = (
                    -2.0 * third
                    + np.roll(6.0 * third, 1, axis=0)
                    - np.roll(6.0 * third, 2, axis=0)
                    + np.roll(2.0 * third, 3, axis=0)
                )
                smooth_gradient = -jerk_gradient[1:-1]
            else:
                third = np.diff(scored_path, n=3, axis=0)
                jerk_gradient = np.zeros_like(scored_path)
                jerk_gradient[:-3] -= 2.0 * third
                jerk_gradient[1:-2] += 6.0 * third
                jerk_gradient[2:-1] -= 6.0 * third
                jerk_gradient[3:] += 2.0 * third
                smooth_gradient = -jerk_gradient[1:]
            smooth_norm = np.linalg.norm(smooth_gradient, axis=1, keepdims=True)
            smooth_direction = np.divide(
                smooth_gradient,
                smooth_norm,
                out=np.zeros_like(smooth_gradient),
                where=smooth_norm > 1e-12,
            )

            gradient = (
                singularity_direction
                + 0.2 * limit_direction
                + 0.2 * smooth_direction
            )
            if closed:
                jacobian_positions = values[1:-1]
            else:
                jacobian_positions = values[1:]
            jacobian_batch = getattr(self.kinematics, "jacobian_batch", None)
            if callable(jacobian_batch):
                jacobians = np.asarray(jacobian_batch(jacobian_positions), dtype=float)
            else:
                jacobians = np.asarray(
                    [self.kinematics.jacobian(q) for q in jacobian_positions],
                    dtype=float,
                )
            jacobians[:, 3:, :] *= float(
                self.ik.cfg["singularity_characteristic_length_m"]
            )
            inverse = np.linalg.pinv(jacobians, rcond=1e-6)
            projectors = (
                np.eye(values.shape[1])[None, :, :]
                - inverse @ jacobians
            )
            projected = np.einsum(
                "nij,nj->ni", projectors, gradient, optimize=True,
            )
            projected_norm = np.linalg.norm(projected, axis=1, keepdims=True)
            step = projected * np.minimum(
                1.0,
                step_limit / np.maximum(projected_norm, 1e-15),
            )
            if not np.any(np.linalg.norm(step, axis=1) > 1e-8):
                break

            accepted = False
            for scale in (1.0, 0.5, 0.25):
                self._check_cancelled()
                seeds = np.clip(
                    mutable + scale * step,
                    lower,
                    upper,
                )
                solutions, converged = self.ik.solve_matrices_batch(
                    goals,
                    seeds,
                    cancel_event=self._cancel_event,
                )
                if not np.all(converged):
                    continue
                candidate = values.copy()
                if closed:
                    candidate[1:-1] = solutions
                    candidate[-1] = candidate[0]
                else:
                    candidate[1:] = solutions
                if np.max(np.abs(np.diff(candidate, axis=0))) > maximum_joint_step + 1e-9:
                    continue
                (
                    candidate_objective,
                    candidate_singularity_cost,
                    candidate_minimum_ratio,
                ) = objective(candidate)
                if (
                    candidate_singularity_cost
                    <= current_singularity_cost + 1e-12
                    and candidate_minimum_ratio >= current_minimum_ratio - 1e-8
                    and candidate_objective < current_objective - 1e-10
                ):
                    values = candidate
                    current_objective = candidate_objective
                    current_singularity_cost = candidate_singularity_cost
                    current_minimum_ratio = candidate_minimum_ratio
                    accepted_iterations += 1
                    accepted = True
                    break
            if not accepted:
                break

        final_minimum_ratio = current_minimum_ratio
        if accepted_iterations:
            _LOGGER.info(
                "[redundant posture optimization] %s completed %d updates along the whole path, minimum singularity ratio %.6f -> %.6f",
                motion_name,
                accepted_iterations,
                initial_minimum_ratio,
                final_minimum_ratio,
            )
        return values

    def _cartesian_path_source(
        self, current_q, transforms, *, motion_name,
    ):
        current_q = np.asarray(current_q, dtype=float)
        transforms = tuple(transforms)
        try:
            path = self._cartesian_path_single_direct(
                current_q, transforms, motion_name=motion_name,
            )
            return path, True
        except PathPlanningError as direct_error:
            if self._cancel_event is not None and self._cancel_event.is_set():
                raise
            if not self.config["motion"]["singularity_escape_enabled"]:
                raise
            try:
                escaped = self._cartesian_path_via_redundant_posture(
                    current_q, transforms, motion_name=motion_name,
                )
            except PathPlanningError as escape_error:
                raise PathPlanningError(
                    f"{direct_error}; automatic null-space singularity avoidance optimization failed: {escape_error}"
                ) from direct_error
            except (IKError, ValueError, FloatingPointError, np.linalg.LinAlgError) as escape_error:
                raise PathPlanningError(
                    f"{direct_error}; numerical error in automatic null-space singularity avoidance optimization: {escape_error}"
                ) from direct_error
            _LOGGER.warning(
                "[automatic singularity avoidance] %s direct path optimization found no feasible solution; adding an equivalent end-effector posture transition; "
                "the transition path checks joint limits and singularity only, not collisions",
                motion_name,
            )
            # The configured equivalent-posture transition deliberately checks
            # joint limits and singularity only; it does not run self-collision.
            return escaped, False

    def _cartesian_path(self, current_q, transforms, *, motion_name):
        """Plan one continuous Cartesian path with whole-path redundancy optimization."""
        path, _checks_self_collision = self._cartesian_path_source(
            current_q, transforms, motion_name=motion_name,
        )
        return path

    def _cartesian_path_via_redundant_posture(
        self, current_q, transforms, *, motion_name,
    ):
        """Optimize a redundant transition at the current TCP pose, then retry the path."""
        if not transforms:
            raise PathPlanningError("no Cartesian target points available for automatic singularity avoidance planning")
        motion_cfg = self.config["motion"]
        initial = np.asarray(current_q, dtype=float)
        start_pose = self.kinematics.forward(initial)
        initial_ratio = float(self.ik.singularity_ratio(initial))
        minimum_ratio = float(self.ik.cfg["singularity_minimum_ratio"])
        progress_tolerance = float(
            self.ik.cfg["singularity_escape_progress_tolerance"]
        )
        max_delta = float(motion_cfg["singularity_escape_max_joint_delta_rad"])
        iteration_count = int(motion_cfg["singularity_escape_max_iterations"])
        configured_step = float(self.ik.cfg.get("nullspace_step_rad", 0.01))
        if configured_step <= 0.0:
            raise PathPlanningError("null-space optimization step is 0; cannot automatically plan a singularity-avoidance transition")

        posture = initial.copy()
        posture_path = [posture.copy()]
        step_size = min(0.05, max(0.01, 4.0 * configured_step))
        for _ in range(iteration_count):
            self._check_cancelled()
            ratio = float(self.ik.singularity_ratio(posture))
            ratio_gradient = self.ik.singularity_ratio_gradients(posture)[0]
            ratio_norm = float(np.linalg.norm(ratio_gradient))
            if ratio_norm <= 1e-12:
                break
            ratio_gradient /= ratio_norm

            span = np.maximum(self.ik.upper - self.ik.lower, 1e-9)
            fraction = np.clip(
                (posture - self.ik.lower) / span,
                1e-4,
                1.0 - 1e-4,
            )
            limit_direction = (
                1.0 / fraction - 1.0 / (1.0 - fraction)
            ) / span
            limit_norm = float(np.linalg.norm(limit_direction))
            if limit_norm > 1e-12:
                limit_direction /= limit_norm

            jacobian = np.asarray(self.kinematics.jacobian(posture), dtype=float).copy()
            jacobian[3:, :] *= float(
                self.ik.cfg["singularity_characteristic_length_m"]
            )
            projector = np.eye(len(posture)) - np.linalg.pinv(
                jacobian, rcond=1e-6,
            ) @ jacobian
            direction = projector @ (ratio_gradient + 0.2 * limit_direction)
            direction_norm = float(np.linalg.norm(direction))
            if direction_norm <= 1e-12:
                break
            direction /= direction_norm

            improved = False
            for scale in (1.0, 0.5, 0.25, 0.125):
                seed = np.clip(
                    posture + scale * step_size * direction,
                    self.ik.lower,
                    self.ik.upper,
                )
                try:
                    candidate = self.ik.solve_single(
                        start_pose,
                        seed,
                        cancel_event=self._cancel_event,
                        reference=posture,
                    )
                except (IKError, ValueError, FloatingPointError):
                    continue
                candidate_ratio = float(self.ik.singularity_ratio(candidate))
                if (
                    candidate_ratio <= ratio + progress_tolerance
                    or float(np.max(np.abs(candidate - initial))) > max_delta
                ):
                    continue
                posture = np.asarray(candidate, dtype=float)
                posture_path.append(posture.copy())
                improved = True
                break
            if not improved:
                break

        final_ratio = float(self.ik.singularity_ratio(posture))
        if (
            final_ratio < minimum_ratio
            or final_ratio <= initial_ratio + progress_tolerance
        ):
            raise PathPlanningError(
                f"null-space gradient optimization failed to move the current posture out of the singular region: "
                f"singularity_ratio={initial_ratio:.6f}->{final_ratio:.6f}, "
                f"required at least {minimum_ratio:.6f}"
            )

        step_limit = float(self.config["motion"]["singularity_check_step_rad"])
        transition_samples = [posture_path[0]]
        for start, end in zip(posture_path, posture_path[1:]):
            count = max(
                1,
                int(math.ceil(float(np.max(np.abs(end - start))) / step_limit)),
            )
            transition_samples.extend(np.linspace(start, end, count + 1)[1:])
        transition = np.asarray(transition_samples, dtype=float)
        self._validate_joint_limits_path(
            transition, motion_name=f"{motion_name} automatic intermediate posture",
        )
        self._validate_singularity_path(
            transition, motion_name=f"{motion_name} automatic intermediate posture",
        )

        try:
            suffix = self._cartesian_path_single_direct(
                posture, transforms, motion_name=motion_name,
            )
        except PathPlanningError as exc:
            raise PathPlanningError(
                f"the start posture was improved by null-space optimization, but the subsequent Cartesian path is still infeasible: {exc}"
            ) from exc
        combined = np.vstack((transition[:-1], suffix))
        self._validate_joint_limits_path(combined, motion_name=motion_name)
        self._validate_cartesian_joint_steps(combined, motion_name=motion_name)
        self._validate_singularity_path(combined, motion_name=motion_name)
        return combined

    def _retimed_cartesian_path_score(self, path, planned, *, speed_scale):
        """Rank a feasible branch by actual peak jerk, then geometry quality."""
        samples, _, duration = planned
        evaluate_many = getattr(samples, "evaluate_many", None)
        if callable(evaluate_many):
            try:
                dynamic_times = getattr(samples, "_dynamic_check_times", None)
                if callable(dynamic_times):
                    times = np.asarray(
                        dynamic_times(float(duration), 0.002), dtype=float,
                    )
                else:
                    count = max(
                        257,
                        min(8193, int(math.ceil(float(duration) / 0.002)) + 1),
                    )
                    times = np.linspace(0.0, float(duration), count)
                _, _, _, jerk = evaluate_many(times)
                limits = self._limits_for_cartesian_speed(speed_scale)
                jerk_limits = np.asarray([item["jerk"] for item in limits], dtype=float)
                jerk_ratio = float(np.max(np.abs(jerk) / jerk_limits[None, :]))
            except (TypeError, ValueError, FloatingPointError, AttributeError):
                jerk_ratio = math.inf
        else:
            jerk_ratio = math.inf

        quality = self._cartesian_path_quality(path)
        return jerk_ratio, -quality[2], -quality[3], quality[0]

    def _plan_cartesian_path(
        self,
        current_q,
        transforms,
        *,
        motion_name,
        speed_scale=1.0,
        linear_speed_m_s=None,
        check_self_collision=True,
    ):
        """Retiming-check the optimized continuous IK path at the requested speed."""
        transforms = tuple(transforms)
        path, path_checks_self_collision = self._cartesian_path_source(
            current_q, transforms, motion_name=motion_name,
        )
        failures = []
        feasible = []

        def try_path(path, *, path_checks_self_collision):
            try:
                planned = self._retime(
                    path,
                    motion_name=motion_name,
                    speed_scale=speed_scale,
                    linear_speed_m_s=linear_speed_m_s,
                    cartesian=True,
                    check_self_collision=(
                        check_self_collision and path_checks_self_collision
                    ),
                )
            except PathPlanningError as exc:
                failures.append(str(exc))
                return
            except (IKError, ValueError, FloatingPointError, np.linalg.LinAlgError) as exc:
                failures.append(f"numerical error during path time parameterization or constraint checks: {exc}")
                return
            score = self._retimed_cartesian_path_score(
                path, planned, speed_scale=speed_scale,
            )
            feasible.append((score, np.asarray(path, dtype=float), planned))

        self._check_cancelled()
        try_path(
            path,
            path_checks_self_collision=path_checks_self_collision,
        )

        # Try one optimized redundant posture transition if the direct path
        # violates its hard dynamic or singularity limits.
        if (
            not feasible
            and path_checks_self_collision
            and self.config["motion"]["singularity_escape_enabled"]
        ):
            try:
                escape = self._cartesian_path_via_redundant_posture(
                    current_q, transforms, motion_name=motion_name,
                )
                if not np.array_equal(np.asarray(escape), np.asarray(path)):
                    try_path(escape, path_checks_self_collision=False)
            except PathPlanningError as exc:
                failures.append(str(exc))
            except (IKError, ValueError, FloatingPointError, np.linalg.LinAlgError) as exc:
                failures.append(f"numerical error in automatic null-space singularity avoidance optimization: {exc}")

        if not feasible:
            detail = failures[-1] if failures else "no feasible continuous IK path was generated"
            raise PathPlanningError(
                f"{motion_name} continuous IK path failed dynamic limits at the requested speed; "
                f"not automatically slowing down, trajectory not dispatched. Last diagnostic: {detail}"
            )

        feasible.sort(key=lambda item: item[0])
        score, selected_path, planned = feasible[0]
        _LOGGER.info(
            "[path planning] %s whole-path redundancy-optimized path satisfies dynamic limits; "
            "peak joint jerk ratio=%.3f, minimum limit margin=%.4f, minimum singularity ratio=%.6f",
            motion_name,
            score[0],
            -score[1],
            -score[2],
        )
        return selected_path, planned

    def _cartesian_path_direct(
        self, current_q, transforms, *, motion_name, return_transforms=False,
    ):
        path = [np.asarray(current_q, dtype=float)]
        seed = path[0]
        max_joint_step = float(self.config["motion"]["maximum_joint_step_rad"])
        pending = [(transform, 0) for transform in transforms]
        index = 0
        maximum_refinements = int(
            self.config["motion"].get("cartesian_ik_max_refinements", 3)
        )
        while index < len(pending):
            transform, refinement = pending[index]
            self._check_cancelled()
            try:
                q = self.ik.solve_single(
                    transform,
                    seed,
                    cancel_event=self._cancel_event,
                )
            except (IKError, ValueError, FloatingPointError) as exc:
                if refinement < maximum_refinements:
                    previous_transform = (
                        self.kinematics.forward(seed)
                        if index == 0 else pending[index - 1][0]
                    )
                    midpoint = interpolate_pose(previous_transform, transform, 0.5)
                    pending[index:index + 1] = [
                        (midpoint, refinement + 1),
                        (transform, refinement + 1),
                    ]
                    continue
                diagnostic = self._ik_failure_diagnostic(seed, transform)
                raise PathPlanningError(
                    f"{motion_name} path IK did not converge or the target is unreachable: Cartesian sample point "
                    f"{index + 1}/{len(pending)}, {self._pose_description(transform)}; "
                    f"{diagnostic}; solver info: {exc}; trajectory not dispatched"
                ) from exc
            delta = q - seed
            worst_joint = int(np.argmax(np.abs(delta)))
            if abs(float(delta[worst_joint])) > max_joint_step:
                if refinement < maximum_refinements:
                    previous_transform = (
                        self.kinematics.forward(seed)
                        if index == 0 else pending[index - 1][0]
                    )
                    midpoint = interpolate_pose(previous_transform, transform, 0.5)
                    pending[index:index + 1] = [
                        (midpoint, refinement + 1),
                        (transform, refinement + 1),
                    ]
                    continue
                seed_ratio = self.ik.singularity_ratio(seed)
                solution_ratio = self.ik.singularity_ratio(q)
                raise PathPlanningError(
                    f"{motion_name} path continuity check failed, suspected singular region or IK solution jump: Cartesian sample point "
                    f"{index + 1}/{len(pending)}, joint{worst_joint + 1} change="
                    f"{delta[worst_joint]:+.6f} rad, allowed value={max_joint_step:.6f} rad, "
                    f"singularity_ratio={seed_ratio:.6f}->{solution_ratio:.6f}; "
                    f"{self._pose_description(transform)}"
                )
            path.append(q)
            seed = q
            index += 1
        refined = self._refine_cartesian_ik_path(
            path,
            [transform for transform, _ in pending],
            motion_name=motion_name,
            closed=False,
        )
        if return_transforms:
            return refined, tuple(transform for transform, _ in pending)
        return refined

    def _refine_cartesian_ik_path(
        self,
        path,
        transforms,
        *,
        motion_name,
        closed,
    ):
        """Smooth local jumps in redundant IK solutions and re-project them onto the original Cartesian sample points."""
        values = np.asarray(path, dtype=float)
        transforms = tuple(transforms)
        try:
            transform_matrices = np.asarray(transforms, dtype=float)
        except (TypeError, ValueError):
            transform_matrices = np.stack(
                [pose_to_matrix(transform) for transform in transforms],
                axis=0,
            )
        if transform_matrices.shape != (len(transforms), 4, 4):
            transform_matrices = np.stack(
                [pose_to_matrix(transform) for transform in transforms],
                axis=0,
            )
        if values.ndim != 2 or values.shape[1:] != (7,):
            raise PathPlanningError(f"{motion_name} IK path must be a seven-axis joint sequence")
        if values.shape[0] != len(transforms) + 1:
            raise PathPlanningError(f"{motion_name} IK node count does not match the Cartesian sample point count")
        if closed and np.max(np.abs(values[0] - values[-1])) > 1e-8:
            raise PathPlanningError(f"{motion_name} periodic IK path start and end joint positions are not closed")

        window = _IK_PATH_SMOOTHING_WINDOW
        if len(values) < window + 1:
            return values
        half_window = window // 2
        offsets = np.arange(-half_window, half_window + 1, dtype=float)
        design = np.vander(offsets, N=4, increasing=True)
        weights = np.linalg.pinv(design)[0]

        def roughness(candidate):
            if closed:
                unique = candidate[:-1]
                second = (
                    np.roll(unique, -1, axis=0)
                    - 2.0 * unique
                    + np.roll(unique, 1, axis=0)
                )
                steps = np.roll(unique, -1, axis=0) - unique
            else:
                second = candidate[2:] - 2.0 * candidate[1:-1] + candidate[:-2]
                steps = np.diff(candidate, axis=0)
            if second.size == 0 or steps.size == 0:
                return 0.0
            scale = np.maximum(np.max(np.abs(steps), axis=0), 1e-6)
            return float(np.max(np.max(np.abs(second), axis=0) / scale))

        if closed:
            unique = values[:-1]
            second = (
                np.roll(unique, -1, axis=0)
                - 2.0 * unique
                + np.roll(unique, 1, axis=0)
            )
        else:
            second = values[2:] - 2.0 * values[1:-1] + values[:-2]
        if second.size == 0:
            return values
        median = np.median(np.abs(second), axis=0)
        peak = np.max(np.abs(second), axis=0)
        irregular = np.any(
            (peak > _IK_PATH_ROUGHNESS_TRIGGER * np.maximum(median, 1e-5))
            & (peak > 1e-4)
        )
        if not irregular:
            return values

        original = values.copy()
        original_roughness = roughness(original)
        candidate = original
        max_joint_step = float(self.config["motion"]["maximum_joint_step_rad"])
        for _ in range(_IK_PATH_SMOOTHING_PASSES):
            self._check_cancelled()
            filtered = candidate.copy()
            if closed:
                unique = candidate[:-1]
                indices = (
                    np.arange(len(unique))[:, None]
                    + np.arange(-half_window, half_window + 1)[None, :]
                ) % len(unique)
                filtered[:-1] = np.einsum(
                    "w,nwj->nj",
                    weights,
                    unique[indices],
                    optimize=True,
                )
                filtered[0] = original[0]
                filtered[-1] = original[-1]
            else:
                indices = np.clip(
                    np.arange(1, len(candidate) - 1)[:, None]
                    + np.arange(-half_window, half_window + 1)[None, :],
                    0,
                    len(candidate) - 1,
                )
                filtered[1:-1] = np.einsum(
                    "w,nwj->nj",
                    weights,
                    candidate[indices],
                    optimize=True,
                )

            projected = candidate.copy()
            try:
                self._check_cancelled()
                goal_matrices = transform_matrices[:len(candidate) - 2]
                solutions = filtered[1:-1].copy()
                converged = np.zeros(len(solutions), dtype=bool)
                for start in range(0, len(solutions), 256):
                    self._check_cancelled()
                    end = min(start + 256, len(solutions))
                    batch_solutions, batch_converged = (
                        self.ik.solve_matrices_batch(
                            goal_matrices[start:end],
                            filtered[start + 1:end + 1],
                            cancel_event=self._cancel_event,
                        )
                    )
                    solutions[start:end] = batch_solutions
                    converged[start:end] = batch_converged
                projected[1:-1] = solutions
                for offset in np.flatnonzero(~converged):
                    self._check_cancelled()
                    index = int(offset) + 1
                    projected[index] = self.ik.solve_single(
                        transforms[index - 1],
                        filtered[index],
                        cancel_event=self._cancel_event,
                    )
            except (IKError, ValueError, FloatingPointError):
                # Keep the previously converged IK path when the smoothed seeds fail to converge.
                return original
            if closed:
                projected[-1] = projected[0]
            candidate = projected

        steps = np.diff(candidate, axis=0)
        outside = np.argwhere(np.abs(steps) > max_joint_step)
        if outside.size:
            _, axis = (int(value) for value in outside[0])
            return original
        motors = list(self.config["motors"].values())
        lower = np.asarray([motor["limits"]["q_min"] for motor in motors])
        upper = np.asarray([motor["limits"]["q_max"] for motor in motors])
        if np.any(candidate < lower[None, :] - 1e-9) or np.any(
            candidate > upper[None, :] + 1e-9
        ):
            return original
        if roughness(candidate) >= original_roughness:
            return original
        return candidate

    @staticmethod
    def _sample_joint_path(path, step_limit):
        path = [np.asarray(q, dtype=float) for q in path]
        samples = [path[0]]
        distance_since_sample = 0.0
        for start, end in zip(path, path[1:]):
            delta = end - start
            segment_length = float(np.max(np.abs(delta)))
            if segment_length <= 1e-15:
                continue

            traversed = 0.0
            while distance_since_sample + segment_length - traversed >= step_limit:
                traversed += step_limit - distance_since_sample
                samples.append(start + delta * (traversed / segment_length))
                distance_since_sample = 0.0
            distance_since_sample += segment_length - traversed

        if float(np.max(np.abs(path[-1] - samples[-1]))) > 1e-12:
            samples.append(path[-1])
        return samples

    @staticmethod
    def _iter_sample_joint_path(path, step_limit):
        """Resample a joint path lazily, retaining only the current segment."""
        iterator = iter(path)
        try:
            start = np.asarray(next(iterator), dtype=float)
        except StopIteration:
            return
        yield start
        last_sample = start
        distance_since_sample = 0.0
        for raw_end in iterator:
            end = np.asarray(raw_end, dtype=float)
            delta = end - start
            segment_length = float(np.max(np.abs(delta)))
            if segment_length > 1e-15:
                traversed = 0.0
                while distance_since_sample + segment_length - traversed >= step_limit:
                    traversed += step_limit - distance_since_sample
                    last_sample = start + delta * (traversed / segment_length)
                    yield last_sample
                    distance_since_sample = 0.0
                distance_since_sample += segment_length - traversed
            start = end
        if float(np.max(np.abs(start - last_sample))) > 1e-12:
            yield start

    def _sample_joint_path_for_singularity(self, path):
        step_limit = float(self.config["motion"]["singularity_check_step_rad"])
        return self._sample_joint_path(path, step_limit)

    def _validate_self_collision_path(self, path, *, motion_name):
        if not self._collision_checker.enabled:
            return
        collision_cfg = self.config["kinematics"]["self_collision"]
        samples = self._sample_joint_path(path, float(collision_cfg["sample_step_rad"]))
        for index, q in enumerate(samples, start=1):
            self._check_cancelled()
            hit = self._collision_checker.check(q)
            if hit is None:
                continue
            pose = self.kinematics.forward(q)
            if hit.envelope_overlap:
                collision_reason = (
                    f"URDF collision bounding boxes of {hit.link_a} and {hit.link_b} intersect, "
                    f"SAT penetration depth estimated at {hit.penetration_m:.4f} m"
                )
            else:
                collision_reason = (
                    f"URDF collision bounding box clearance between {hit.link_a} and {hit.link_b} "
                    f"is about {hit.distance_m:.4f} m, less than the configured safety clearance {hit.required_distance_m:.4f} m"
                )
            raise PathPlanningError(
                f"{motion_name} path self-collision check failed: sample point {index}/{len(samples)}, "
                f"{collision_reason}; {self._pose_description(pose)}. Trajectory not dispatched"
            )

    def _validate_self_collision_stream(self, path, *, motion_name):
        if not self._collision_checker.enabled:
            return
        collision_cfg = self.config["kinematics"]["self_collision"]
        samples = self._iter_sample_joint_path(path, float(collision_cfg["sample_step_rad"]))
        for index, q in enumerate(samples, start=1):
            self._check_cancelled()
            hit = self._collision_checker.check(q)
            if hit is None:
                continue
            pose = self.kinematics.forward(q)
            if hit.envelope_overlap:
                collision_reason = (
                    f"URDF collision envelopes of {hit.link_a} and {hit.link_b} overlap, "
                    f"SAT penetration depth about {hit.penetration_m:.4f} m"
                )
            else:
                collision_reason = (
                    f"URDF collision envelope clearance between {hit.link_a} and {hit.link_b} is about "
                    f"{hit.distance_m:.4f} m, less than the required clearance {hit.required_distance_m:.4f} m"
                )
            raise PathPlanningError(
                f"{motion_name} periodic path self-collision check failed: sample point {index}; "
                f"{collision_reason}; {self._pose_description(pose)}. Trajectory not dispatched"
            )

    def _validate_singularity_path(self, path, *, motion_name):
        samples = self._sample_joint_path_for_singularity(path)
        minimum_ratio = float(self.ik.cfg["singularity_minimum_ratio"])
        progress_tolerance = float(self.ik.cfg["singularity_escape_progress_tolerance"])
        positions = np.asarray(samples, dtype=float)
        ratios = []
        for start in range(0, len(positions), 256):
            self._check_cancelled()
            ratios.extend(
                self.ik.singularity_ratios(positions[start:start + 256])
            )

        initial_below_threshold = ratios[0] < minimum_ratio
        cleared_threshold = not initial_below_threshold
        previous_ratio = ratios[0]

        for index, ratio in enumerate(ratios[1:], start=1):
            self._check_cancelled()
            if ratio < minimum_ratio:
                if cleared_threshold:
                    raise self._singularity_error(
                        motion_name, samples, ratios, index,
                        "path enters a singular region; execution refused",
                    )
                if not initial_below_threshold or ratio + progress_tolerance < previous_ratio:
                    raise self._singularity_error(
                        motion_name, samples, ratios, index,
                        "start point is near a singular region and the path does not continuously move away from it",
                    )
            else:
                cleared_threshold = True
            previous_ratio = ratio

        if not cleared_threshold:
            raise self._singularity_error(
                motion_name, samples, ratios, len(samples) - 1,
                "the entire path never leaves the singular region; execution refused",
            )
        return ratios

    def movel(
        self, current_q, goal_pose, *, speed_scale=1.0,
        linear_speed_m_s=None, repeat=False,
    ):
        repeat = self._validate_repeat(repeat, "movel")
        _, planned = self._plan_cartesian_path(
            current_q,
            self._movel_transforms(current_q, goal_pose),
            motion_name="movel",
            speed_scale=speed_scale,
            linear_speed_m_s=linear_speed_m_s,
        )
        return self._repeat_out_and_back(
            current_q, planned, repeat,
            motion_name="movel", cartesian_motion=True,
        )

    def _movel_transforms(self, current_q, goal_pose):
        start = self.kinematics.forward(current_q)
        goal = pose_to_matrix(goal_pose)
        start_pose, goal_pose = Pose.from_matrix(start), Pose.from_matrix(goal)
        distance = np.linalg.norm(np.asarray(goal_pose.position) - np.asarray(start_pose.position))
        angle = _rotation_distance(start_pose.quaternion_xyzw, goal_pose.quaternion_xyzw)
        motion_cfg = self.config["motion"]
        count = max(1, int(math.ceil(distance / motion_cfg["cartesian_position_step_m"])),
                    int(math.ceil(angle / motion_cfg["cartesian_rotation_step_rad"])))
        return [interpolate_pose(start, goal, i / count) for i in range(1, count + 1)]

    def movel_path(self, current_q, goal_pose):
        """Sample and solve only the movel geometric path without time parameterization."""
        return self._cartesian_path(
            current_q,
            self._movel_transforms(current_q, goal_pose),
            motion_name="movel",
        )

    def movec(
        self,
        current_q,
        via_pose,
        target_pose=None,
        *,
        speed_scale=1.0,
        linear_speed_m_s=None,
        cycles=1,
    ):
        """Move along the circular arc defined by a via point and a target point; a closed circle can repeat for multiple revolutions."""
        if isinstance(cycles, bool) or not isinstance(cycles, (int, np.integer)):
            raise PathPlanningError("movec cycles must be an integer from 1 to 100000")
        cycle_count = int(cycles)
        if not 1 <= cycle_count <= 100000:
            raise PathPlanningError("movec cycles must be an integer from 1 to 100000")

        start_transform = self.kinematics.forward(current_q)
        if target_pose is None:
            waypoints = via_pose
        else:
            waypoints = [via_pose, target_pose]
        motion_cfg = self.config["motion"]
        transforms, fractions, radius, total_angle, closed = _circular_arc_waypoints(
            start_transform,
            waypoints,
            motion_cfg["cartesian_position_step_m"],
            motion_cfg["cartesian_rotation_step_rad"],
        )
        if cycle_count > 1 and not closed:
            raise PathPlanningError(
                "movec cycles greater than 1 are allowed only for a closed-circle trajectory whose endpoint returns to the start point"
            )

        if not closed:
            _, planned = self._plan_cartesian_path(
                current_q,
                transforms,
                motion_name="movec",
                speed_scale=speed_scale,
                linear_speed_m_s=linear_speed_m_s,
            )
            return planned

        seed = np.asarray(current_q, dtype=float)
        max_joint_step = float(motion_cfg["maximum_joint_step_rad"])
        try:
            open_path = self._cartesian_path_single_direct(
                seed, transforms[:-1], motion_name="movec",
            )
        except PathPlanningError as exc:
            raise PathPlanningError(f"movec closed-circle continuous IK path optimization failed: {exc}") from exc

        configured_speed = float(motion_cfg["cartesian_velocity_m_s"])
        requested_speed = (
            configured_speed if linear_speed_m_s is None else
            self._validated_positive_speed(linear_speed_m_s, "linear_speed_m_s")
        )
        cartesian_acceleration = float(motion_cfg["cartesian_acceleration_m_s2"])
        if not math.isfinite(cartesian_acceleration) or cartesian_acceleration <= 0.0:
            raise PathPlanningError("the YAML Cartesian acceleration limit must be a finite positive number")
        linear_speed = min(requested_speed, configured_speed)
        circumference = total_angle * radius
        centripetal_speed_limit = math.sqrt(
            0.7 * cartesian_acceleration * radius
        )
        if linear_speed > centripetal_speed_limit * (1.0 + 1e-9):
            raise PathPlanningError(
                f"movec requested linear speed {linear_speed:.4f} m/s would make the arc centripetal acceleration exceed "
                f"the limit: v^2/r={linear_speed**2 / radius:.4f}/"
                f"{0.7 * cartesian_acceleration:.4f} m/s^2; not automatically slowing down, trajectory not dispatched"
            )
        control_period = 1.0 / float(self.config["transport"]["loop_hz"])
        minimum_period = max(0.2, 40.0 * control_period)
        period = circumference / linear_speed
        if period < minimum_period:
            raise PathPlanningError(
                f"movec requested linear speed corresponds to a period of {period:.4f}s, shorter than the minimum sampling period "
                f"requirement of {minimum_period:.4f}s; not automatically slowing down, trajectory not dispatched"
            )
        source_duration = period * cycle_count
        if not math.isfinite(source_duration):
            raise PathPlanningError("movec total run duration exceeds the finite numeric range")
        endpoint_ramp = max(
            0.05,
            1.875 * linear_speed / (0.7 * cartesian_acceleration),
        )
        if endpoint_ramp >= period:
            raise PathPlanningError(
                "movec start/stop smoothing time is not less than the single-revolution period; reduce the linear speed or adjust the acceleration limit"
            )

        self._check_cancelled()
        delta = seed - np.asarray(open_path[-1], dtype=float)
        worst_joint = int(np.argmax(np.abs(delta)))
        if abs(float(delta[worst_joint])) > max_joint_step:
            raise PathPlanningError(
                f"movec closed seam joint{worst_joint + 1} change={delta[worst_joint]:+.6f} rad, "
                f"exceeds the per-sample-point limit {max_joint_step:.6f} rad"
            )
        q_path = np.vstack((open_path, seed))
        try:
            q_path = self._refine_cartesian_ik_path(
                q_path,
                transforms,
                motion_name="movec",
                closed=True,
            )
            initial_closed_path = q_path.copy()
            try:
                q_path = self._optimize_cartesian_redundancy_path(
                    q_path,
                    transforms,
                    motion_name="movec",
                    closed=True,
                )
            except (IKError, ValueError, FloatingPointError, np.linalg.LinAlgError) as exc:
                _LOGGER.warning(
                    "[redundant posture optimization] movec closed-path numerical optimization failed; keeping the original closed path: %s",
                    exc,
                )
                q_path = initial_closed_path
            try:
                self._validate_joint_limits_path(q_path, motion_name="movec")
                self._validate_cartesian_joint_steps(q_path, motion_name="movec")
                ratios = self._validate_singularity_path(q_path, motion_name="movec")
            except PathPlanningError as optimization_error:
                q_path = initial_closed_path
                try:
                    self._validate_joint_limits_path(q_path, motion_name="movec")
                    self._validate_cartesian_joint_steps(q_path, motion_name="movec")
                    ratios = self._validate_singularity_path(q_path, motion_name="movec")
                except PathPlanningError as initial_error:
                    raise optimization_error from initial_error
                _LOGGER.warning(
                    "[redundant posture optimization] movec closed-path optimization result failed hard constraints; keeping the original closed path: %s",
                    optimization_error,
                )
            sampler = PeriodicJointSplineSampler(q_path, fractions, period)
            planned = self.plan_sampled_joint_trajectory(
                current_q,
                sampler,
                source_duration,
                endpoint_ramp_s=endpoint_ramp,
                repeat_period_s=period,
                speed_scale=speed_scale,
                auto_scale=False,
                cartesian_motion=True,
            )
            score = self._retimed_cartesian_path_score(
                q_path, planned, speed_scale=speed_scale,
            )
            self._cartesian_path_quality(q_path, ratios)
        except PathPlanningError as exc:
            raise PathPlanningError(
                "movec closed-circle continuous IK path failed constraints at the requested speed; "
                f"not automatically slowing down, trajectory not dispatched. Diagnostic: {exc}"
            ) from exc
        _LOGGER.info(
            "[redundant posture optimization] movec closed circle uses the continuous IK path optimized over the whole path, "
            "peak joint jerk ratio=%.3f",
            score[0],
        )
        return planned

    def movep(
        self, current_q, waypoint_poses, *, speed_scale=1.0,
        linear_speed_m_s=None, repeat=False,
    ):
        repeat = self._validate_repeat(repeat, "movep")
        _, planned = self._plan_cartesian_path(
            current_q,
            self._movep_transforms(current_q, waypoint_poses),
            motion_name="movep",
            speed_scale=speed_scale,
            linear_speed_m_s=linear_speed_m_s,
        )
        return self._repeat_out_and_back(
            current_q, planned, repeat,
            motion_name="movep", cartesian_motion=True,
        )

    def movec_path(
        self, current_q, via_pose, target_pose=None, *, cycles=1,
    ):
        """Generate and solve only one movec joint-space geometric path without time parameterization."""
        if isinstance(cycles, bool) or not isinstance(cycles, (int, np.integer)):
            raise PathPlanningError("movec cycles must be an integer from 1 to 100000")
        cycle_count = int(cycles)
        if not 1 <= cycle_count <= 100000:
            raise PathPlanningError("movec cycles must be an integer from 1 to 100000")

        start_transform = self.kinematics.forward(current_q)
        waypoints = via_pose if target_pose is None else [via_pose, target_pose]
        motion_cfg = self.config["motion"]
        transforms, _, _, _, closed = _circular_arc_waypoints(
            start_transform,
            waypoints,
            motion_cfg["cartesian_position_step_m"],
            motion_cfg["cartesian_rotation_step_rad"],
        )
        if cycle_count > 1 and not closed:
            raise PathPlanningError(
                "movec cycles greater than 1 are allowed only for a closed-circle trajectory whose endpoint returns to the start point"
            )
        if not closed:
            return self._cartesian_path(current_q, transforms, motion_name="movec")

        seed = np.asarray(current_q, dtype=float)
        max_joint_step = float(motion_cfg["maximum_joint_step_rad"])
        open_path = self._cartesian_path_single_direct(
            seed, transforms[:-1], motion_name="movec",
        )
        self._check_cancelled()
        delta = seed - np.asarray(open_path[-1], dtype=float)
        worst_joint = int(np.argmax(np.abs(delta)))
        if abs(float(delta[worst_joint])) > max_joint_step:
            raise PathPlanningError(
                f"movec closed seam joint{worst_joint + 1} change={delta[worst_joint]:+.6f} rad, "
                f"exceeds the per-sample-point limit {max_joint_step:.6f} rad"
            )
        q_path = np.vstack((open_path, seed))
        q_path = self._refine_cartesian_ik_path(
            q_path,
            transforms,
            motion_name="movec",
            closed=True,
        )
        initial_closed_path = q_path.copy()
        try:
            q_path = self._optimize_cartesian_redundancy_path(
                q_path,
                transforms,
                motion_name="movec",
                closed=True,
            )
        except (IKError, ValueError, FloatingPointError, np.linalg.LinAlgError) as exc:
            _LOGGER.warning(
                "[redundant posture optimization] movec closed-path numerical optimization failed; keeping the original closed path: %s",
                exc,
            )
            q_path = initial_closed_path
        try:
            self._validate_joint_limits_path(q_path, motion_name="movec")
            self._validate_cartesian_joint_steps(q_path, motion_name="movec")
            self._validate_singularity_path(q_path, motion_name="movec")
        except PathPlanningError as optimization_error:
            q_path = initial_closed_path
            try:
                self._validate_joint_limits_path(q_path, motion_name="movec")
                self._validate_cartesian_joint_steps(q_path, motion_name="movec")
                self._validate_singularity_path(q_path, motion_name="movec")
            except PathPlanningError as initial_error:
                raise optimization_error from initial_error
            _LOGGER.warning(
                "[redundant posture optimization] movec closed-path optimization result failed hard constraints; keeping the original closed path: %s",
                optimization_error,
            )
        return q_path

    def movep_path(self, current_q, waypoint_poses):
        """Sample and solve only the movep geometric path without time parameterization."""
        return self._cartesian_path(
            current_q,
            self._movep_transforms(current_q, waypoint_poses)[1:],
            motion_name="movep",
        )

    def _movep_transforms(self, current_q, waypoint_poses):
        motion_cfg = self.config["motion"]
        waypoint_poses = list(waypoint_poses)
        if not waypoint_poses:
            raise MotionError("movep requires at least one target waypoint")
        start_pose = self.kinematics.forward(current_q)
        transforms = _blend_waypoints(
            [start_pose, *waypoint_poses], motion_cfg["movep_blend_radius_m"], motion_cfg["cartesian_position_step_m"],
            motion_cfg["cartesian_rotation_step_rad"],
        )
        return transforms

    def moves(
        self, current_q, waypoint_poses, *, speed_scale=1.0,
        linear_speed_m_s=None, repeat=False,
    ):
        repeat = self._validate_repeat(repeat, "moves")
        _, planned = self._plan_cartesian_path(
            current_q,
            self._moves_transforms(current_q, waypoint_poses)[1:],
            motion_name="moves",
            speed_scale=speed_scale,
            linear_speed_m_s=linear_speed_m_s,
        )
        return self._repeat_out_and_back(
            current_q, planned, repeat,
            motion_name="moves", cartesian_motion=True,
        )

    def moves_path(self, current_q, waypoint_poses):
        """Sample and solve only the moves geometric path without time parameterization."""
        return self._cartesian_path(
            current_q,
            self._moves_transforms(current_q, waypoint_poses)[1:],
            motion_name="moves",
        )

    def _moves_transforms(self, current_q, waypoint_poses):
        motion_cfg = self.config["motion"]
        waypoint_poses = list(waypoint_poses)
        if not waypoint_poses:
            raise MotionError("moves requires at least one target waypoint")
        start_pose = self.kinematics.forward(current_q)
        return _spline_waypoints(
            [start_pose, *waypoint_poses], motion_cfg["cartesian_position_step_m"],
            motion_cfg["cartesian_rotation_step_rad"], motion_cfg["moves_tangent_scale"],
        )

    def _cartesian_speed_and_acceleration(self, planned):
        samples, sample_period, _ = planned
        if len(samples) < 2:
            return 0.0, 0.0
        max_speed = 0.0
        max_acceleration = 0.0
        previous_velocity = None
        batch_size = 512
        for start in range(0, len(samples), batch_size):
            self._check_cancelled()
            batch = [samples[index] for index in range(start, min(start + batch_size, len(samples)))]
            trajectory_q = np.stack([sample[0] for sample in batch])
            trajectory_dq = np.stack([sample[1] for sample in batch])
            velocities = self.kinematics.linear_velocity_batch(trajectory_q, trajectory_dq)
            if velocities.size == 0:
                continue
            max_speed = max(
                max_speed,
                float(np.max(np.linalg.norm(velocities, axis=1))),
            )
            if previous_velocity is not None:
                velocities = np.vstack((previous_velocity, velocities))
            if len(velocities) >= 2:
                accelerations = np.diff(velocities, axis=0) / float(sample_period)
                max_acceleration = max(
                    max_acceleration,
                    float(np.max(np.linalg.norm(accelerations, axis=1))),
                )
            previous_velocity = velocities[-1].copy()
        # Keep a small margin for extrema that may occur between controller sampling instants.
        return max_speed * 1.01, max_acceleration * 1.05

    def _cartesian_motion_diagnostics(self, planned):
        """Return Cartesian velocity and acceleration peaks with their execution times and end-effector positions."""
        samples, sample_period, duration = planned
        maximum_speed = 0.0
        maximum_acceleration = 0.0
        speed_time = None
        acceleration_time = None
        speed_q = None
        acceleration_q = None
        previous_velocity = None
        for start in range(0, len(samples), 256):
            self._check_cancelled()
            end = min(start + 256, len(samples))
            batch = [samples[index] for index in range(start, end)]
            positions = np.stack([sample[0] for sample in batch])
            joint_velocities = np.stack([sample[1] for sample in batch])
            cartesian_velocities = self.kinematics.linear_velocity_batch(
                positions, joint_velocities,
            )
            if not len(cartesian_velocities):
                continue
            speeds = np.linalg.norm(cartesian_velocities, axis=1)
            local_speed_index = int(np.argmax(speeds))
            local_speed = float(speeds[local_speed_index])
            if local_speed > maximum_speed:
                sample_index = start + local_speed_index
                maximum_speed = local_speed
                speed_time = min(
                    float(duration), sample_index * float(sample_period),
                )
                speed_q = positions[local_speed_index].copy()

            if previous_velocity is None:
                velocity_differences = np.diff(cartesian_velocities, axis=0)
                acceleration_offset = 1
            else:
                velocity_differences = np.diff(
                    np.vstack((previous_velocity, cartesian_velocities)),
                    axis=0,
                )
                acceleration_offset = 0
            if len(velocity_differences):
                accelerations = (
                    np.linalg.norm(velocity_differences, axis=1)
                    / float(sample_period)
                )
                local_acceleration_index = int(np.argmax(accelerations))
                local_acceleration = float(accelerations[local_acceleration_index])
                if local_acceleration > maximum_acceleration:
                    sample_index = start + acceleration_offset + local_acceleration_index
                    position_index = min(
                        len(positions) - 1,
                        max(0, sample_index - start),
                    )
                    maximum_acceleration = local_acceleration
                    acceleration_time = min(
                        float(duration), sample_index * float(sample_period),
                    )
                    acceleration_q = positions[position_index].copy()
            previous_velocity = cartesian_velocities[-1].copy()
        speed_details = None
        if speed_q is not None:
            pose = Pose.from_matrix(self.kinematics.forward(speed_q))
            speed_details = {
                "time_s": speed_time,
                "xyz_m": (pose.x, pose.y, pose.z),
            }
        acceleration_details = None
        if acceleration_q is not None:
            pose = Pose.from_matrix(self.kinematics.forward(acceleration_q))
            acceleration_details = {
                "time_s": acceleration_time,
                "xyz_m": (pose.x, pose.y, pose.z),
            }
        return {
            "peak_speed_m_s": maximum_speed,
            "peak_acceleration_m_s2": maximum_acceleration,
            "speed_peak": speed_details,
            "acceleration_peak": acceleration_details,
        }

    def _retime(
        self, path, *, motion_name, check_singularity=True, check_self_collision=True, speed_scale=1.0,
        joint_speed_rad_s=None, linear_speed_m_s=None, cartesian=False,
    ):
        motion_cfg = self.config["motion"]
        self._check_cancelled()
        requested_speed_scale = self._validated_speed_scale(speed_scale)
        requested_linear_speed = (
            None if linear_speed_m_s is None else
            self._validated_positive_speed(linear_speed_m_s, "linear_speed_m_s")
        )
        limits = (
            self._limits_for_cartesian_speed(requested_speed_scale)
            if cartesian else
            self._limits_for_speed(
                requested_speed_scale, joint_speed_rad_s=joint_speed_rad_s,
            )
        )
        configured_cartesian_limit = float(motion_cfg["cartesian_velocity_m_s"])
        cartesian_limit = configured_cartesian_limit
        if requested_linear_speed is not None:
            cartesian_limit = min(cartesian_limit, requested_linear_speed)
        cartesian_limit *= requested_speed_scale
        cartesian_acceleration_limit = (
            float(motion_cfg["cartesian_acceleration_m_s2"])
            * requested_speed_scale**2
        )
        lower = [m["limits"]["q_min"] for m in self.config["motors"].values()]
        upper = [m["limits"]["q_max"] for m in self.config["motors"].values()]
        try:
            self._validate_joint_limits_path(path, motion_name=motion_name)
            if check_self_collision:
                self._validate_self_collision_path(path, motion_name=motion_name)
            period = 1.0 / float(self.config["transport"]["loop_hz"])
            minimum_duration = float(motion_cfg["minimum_duration_s"])
            planned = plan_joint_path(
                path,
                limits,
                period,
                minimum_duration / requested_speed_scale,
                lower,
                upper,
                cancel_check=self._check_cancelled,
                output_velocity_fn=(
                    self.kinematics.linear_velocity_batch
                    if check_singularity or requested_linear_speed is not None else None
                ),
                output_speed_limit=(
                    cartesian_limit
                    if check_singularity or requested_linear_speed is not None
                    else None
                ),
                allow_speed_adaptation=not cartesian,
            )
            if not check_singularity:
                if requested_linear_speed is not None:
                    samples = planned[0]
                    diagnostics = None
                    for _ in range(5):
                        diagnostics = self._cartesian_motion_diagnostics(planned)
                        peak_speed = float(diagnostics["peak_speed_m_s"])
                        peak_acceleration = float(
                            diagnostics["peak_acceleration_m_s2"]
                        )
                        speed_ratio = peak_speed / max(cartesian_limit, 1e-12)
                        acceleration_ratio = peak_acceleration / max(
                            cartesian_acceleration_limit, 1e-12,
                        )
                        if (
                            speed_ratio <= 1.0 + 1e-6
                            and acceleration_ratio <= 1.0 + 1e-6
                        ):
                            break
                        scale_for_speed = 0.98 / max(speed_ratio, 1.0)
                        scale_for_acceleration = math.sqrt(
                            0.98 / max(acceleration_ratio, 1.0)
                        )
                        slowdown = min(
                            0.98,
                            scale_for_speed,
                            scale_for_acceleration,
                        )
                        scale_time = getattr(samples, "scale_time", None)
                        if not callable(scale_time):
                            break
                        scale_time(slowdown)
                        planned = (samples, planned[1], samples.duration_s)

                    diagnostics = self._cartesian_motion_diagnostics(planned)
                    peak_speed = float(diagnostics["peak_speed_m_s"])
                    peak_acceleration = float(
                        diagnostics["peak_acceleration_m_s2"]
                    )
                    if (
                        peak_speed > cartesian_limit * (1.0 + 1e-6)
                        or peak_acceleration
                        > cartesian_acceleration_limit * (1.0 + 1e-6)
                    ):
                        speed_peak = diagnostics.get("speed_peak") or {}
                        acceleration_peak = (
                            diagnostics.get("acceleration_peak") or {}
                        )
                        raise PathPlanningError(
                            f"{motion_name} joint-space trajectory does not satisfy TCP linear dynamic limits: "
                            f"linear velocity={peak_speed:.4f}/{cartesian_limit:.4f} m/s, "
                            f"linear acceleration/deceleration={peak_acceleration:.4f}/"
                            f"{cartesian_acceleration_limit:.4f} m/s^2; "
                            f"velocity peak position={speed_peak.get('xyz_m')}, "
                            f"acceleration peak position={acceleration_peak.get('xyz_m')}; "
                            "trajectory not dispatched"
                        )
                    samples.planning_diagnostics = {
                        "requested_linear_speed_m_s": float(requested_linear_speed),
                        "effective_linear_speed_limit_m_s": float(cartesian_limit),
                        "peak_linear_speed_m_s": peak_speed,
                        "effective_linear_acceleration_limit_m_s2": float(
                            cartesian_acceleration_limit
                        ),
                        "peak_linear_acceleration_m_s2": peak_acceleration,
                        "duration_s": float(planned[2]),
                        "speed_peak": diagnostics.get("speed_peak"),
                        "acceleration_peak": diagnostics.get("acceleration_peak"),
                    }
                    _LOGGER.info(
                        "[%s TCP dynamic limits] linear velocity peak=%.3f/%.3f m/s | "
                        "linear acceleration/deceleration peak=%.3f/%.3f m/s^2 | "
                        "execution duration=%.2f s; "
                        "intermediate TCP path is unconstrained",
                        motion_name,
                        peak_speed,
                        cartesian_limit,
                        peak_acceleration,
                        cartesian_acceleration_limit,
                        planned[2],
                    )
                return planned
            # Check the geometric path at fixed joint-space intervals.
            # This check applies only to Cartesian paths; joint-space motion is not blocked by Jacobian singularity,
            # but joint limits and collisions must still be checked.
            self._validate_singularity_path(path, motion_name=motion_name)

            # Requested Cartesian speed is no longer automatically reduced for singularity or dynamic constraints; if a constraint is violated, dispatch is refused.
            if check_singularity:
                samples = planned[0]
                cartesian_diagnostics = self._cartesian_motion_diagnostics(planned)
                final_speed = float(cartesian_diagnostics["peak_speed_m_s"])
                final_acceleration = float(
                    cartesian_diagnostics["peak_acceleration_m_s2"]
                )
                if (
                    final_speed > cartesian_limit * (1.0 + 1e-6)
                    or final_acceleration > cartesian_acceleration_limit * (1.0 + 1e-6)
                ):
                    speed_peak = cartesian_diagnostics.get("speed_peak") or {}
                    acceleration_peak = (
                        cartesian_diagnostics.get("acceleration_peak") or {}
                    )
                    raise PathPlanningError(
                        f"{motion_name} exceeds Cartesian dynamic limits at the requested speed: "
                        f"linear velocity={final_speed:.4f}/{cartesian_limit:.4f} m/s, "
                        f"linear acceleration={final_acceleration:.4f}/"
                        f"{cartesian_acceleration_limit:.4f} m/s^2; "
                        f"automatic slowdown is disabled, trajectory not dispatched; "
                        f"velocity limit position={speed_peak.get('xyz_m')} @"
                        f"{speed_peak.get('time_s')}s, "
                        f"acceleration limit position={acceleration_peak.get('xyz_m')} @"
                        f"{acceleration_peak.get('time_s')}s"
                    )
                joint_diagnostics = getattr(samples, "retiming_diagnostics", None)
                candidates = []
                if joint_diagnostics is not None:
                    joint_limiter = joint_diagnostics.get("limiting")
                    if joint_limiter is not None:
                        candidates.append((
                            float(joint_diagnostics["maximum_pace_ratio"]),
                            dict(joint_limiter),
                        ))

                speed_peak = cartesian_diagnostics.get("speed_peak") or {}
                speed_ratio = (
                    cartesian_diagnostics["peak_speed_m_s"]
                    / max(cartesian_limit, 1e-12)
                )
                candidates.append((speed_ratio, {
                    "constraint": "cartesian_velocity",
                    "execution_time_s": speed_peak.get("time_s", 0.0),
                    "xyz_m": speed_peak.get("xyz_m"),
                    "actual": cartesian_diagnostics["peak_speed_m_s"],
                    "limit": cartesian_limit,
                }))
                acceleration_peak = (
                    cartesian_diagnostics.get("acceleration_peak") or {}
                )
                acceleration_ratio = math.sqrt(
                    cartesian_diagnostics["peak_acceleration_m_s2"]
                    / max(cartesian_acceleration_limit, 1e-12)
                )
                candidates.append((acceleration_ratio, {
                    "constraint": "cartesian_acceleration",
                    "execution_time_s": acceleration_peak.get("time_s", 0.0),
                    "xyz_m": acceleration_peak.get("xyz_m"),
                    "actual": cartesian_diagnostics["peak_acceleration_m_s2"],
                    "limit": cartesian_acceleration_limit,
                }))
                _, limiting = max(candidates, key=lambda item: item[0])

                limiting_time = float(limiting.get("execution_time_s", 0.0))
                if limiting.get("xyz_m") is None:
                    q_at_limit = samples.sample_at(limiting_time)[0]
                    pose_at_limit = Pose.from_matrix(
                        self.kinematics.forward(q_at_limit),
                    )
                    limiting["xyz_m"] = (
                        pose_at_limit.x,
                        pose_at_limit.y,
                        pose_at_limit.z,
                    )

                planning_diagnostics = {
                    "requested_linear_speed_m_s": float(
                        requested_linear_speed or configured_cartesian_limit
                    ),
                    "effective_linear_speed_limit_m_s": float(cartesian_limit),
                    "peak_linear_speed_m_s": float(
                        cartesian_diagnostics["peak_speed_m_s"]
                    ),
                    "peak_linear_acceleration_m_s2": float(
                        cartesian_diagnostics["peak_acceleration_m_s2"]
                    ),
                    "duration_s": float(planned[2]),
                    "local_minimum_speed_scale": float(
                        getattr(samples, "minimum_local_speed_scale", 1.0)
                    ),
                    "global_speed_scale": float(
                        getattr(samples, "_global_speed_scale", 1.0)
                    ),
                    "limiting": limiting,
                }
                samples.planning_diagnostics = planning_diagnostics
                limiter = planning_diagnostics["limiting"]
                xyz = limiter.get("xyz_m")
                xyz_text = (
                    "position unknown" if xyz is None else
                    f"xyz=({xyz[0]:+.3f},{xyz[1]:+.3f},{xyz[2]:+.3f})m"
                )
                constraint_names = {
                    "velocity": ("joint velocity", "rad/s"),
                    "acceleration": ("joint acceleration", "rad/s^2"),
                    "jerk": ("joint jerk", "rad/s^3"),
                    "cartesian_velocity": ("Cartesian linear velocity", "m/s"),
                    "cartesian_acceleration": ("Cartesian linear acceleration", "m/s^2"),
                }
                constraint_name, constraint_unit = constraint_names.get(
                    limiter.get("constraint"),
                    (str(limiter.get("constraint", "unknown constraint")), ""),
                )
                _LOGGER.info(
                    "[planning diagnostics] requested linear velocity=%.3f m/s | effective limit=%.3f m/s | "
                    "planned peak=%.3f m/s | execution duration=%.2f s | local minimum scale=%.3f | "
                    "limiter=%s%s",
                    planning_diagnostics["requested_linear_speed_m_s"],
                    cartesian_limit,
                    planning_diagnostics["peak_linear_speed_m_s"],
                    planning_diagnostics["duration_s"],
                    planning_diagnostics["local_minimum_speed_scale"],
                    constraint_name,
                    f" joint{limiter['joint']}"
                    if limiter.get("joint") is not None else "",
                )
                _LOGGER.info(
                    "[planning limiting location] %s | trajectory time=%.3f s | "
                    "constraint value=%.4g/%.4g %s",
                    xyz_text,
                    float(limiter.get("execution_time_s", 0.0)),
                    float(limiter.get("actual", 0.0)),
                    float(limiter.get("limit", 0.0)),
                    constraint_unit,
                )
                speed_shortfall = (
                    planning_diagnostics["peak_linear_speed_m_s"]
                    < 0.90 * cartesian_limit
                )
                if speed_shortfall:
                    _LOGGER.warning(
                        "[Cartesian velocity did not reach the requested limit] requested=%.3f m/s, limit=%.3f m/s, "
                        "peak=%.3f m/s, execution=%.2f s, peak ratio=%.1f%%; "
                        "no automatic slowdown applied, limiter=%s%s, position=%s, "
                        "trajectory time=%.3f s, constraint value=%.4g/%.4g %s",
                        planning_diagnostics["requested_linear_speed_m_s"],
                        cartesian_limit,
                        planning_diagnostics["peak_linear_speed_m_s"],
                        planning_diagnostics["duration_s"],
                        100.0 * speed_ratio,
                        constraint_name,
                        f" joint{limiter['joint']}"
                        if limiter.get("joint") is not None else "",
                        xyz_text,
                        float(limiter.get("execution_time_s", 0.0)),
                        float(limiter.get("actual", 0.0)),
                        float(limiter.get("limit", 0.0)),
                        constraint_unit,
                    )
            return planned
        except (ValueError, FloatingPointError) as exc:
            raise PathPlanningError(f"{motion_name} trajectory time parameterization failed: {exc}; trajectory not dispatched") from exc
