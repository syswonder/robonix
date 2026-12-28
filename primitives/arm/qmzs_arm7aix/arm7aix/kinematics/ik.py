# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import math
import time

import numpy as np

from ..errors import IKError
from .pose import pose_to_matrix, rotation_vector


class DampedLeastSquaresIK:
    """Inverse kinematics solver based on the geometric Jacobian and damped least squares."""

    def __init__(self, kinematics, joint_limits, config):
        self.kinematics = kinematics
        self.lower = np.asarray([x[0] for x in joint_limits], dtype=float)
        self.upper = np.asarray([x[1] for x in joint_limits], dtype=float)
        self.cfg = dict(config)

    def _error(self, current, goal):
        position = goal[:3, 3] - current[:3, 3]
        rotation = rotation_vector(goal[:3, :3] @ current[:3, :3].T)
        return position, rotation

    def singularity_metrics(self, q):
        """Return scale-normalized Jacobian singular values and condition ratio."""
        jacobian = np.asarray(self.kinematics.jacobian(q), dtype=float).copy()
        return self._singularity_metrics_from_jacobian(jacobian)

    def singularity_ratios(self, joint_positions):
        """Compute normalized Jacobian singularity ratios for multiple joint positions in a batch."""
        positions = np.asarray(joint_positions, dtype=float)
        if positions.ndim != 2 or positions.shape[1] != self.lower.size:
            raise ValueError(
                f"joint_positions must have shape (samples, {self.lower.size})"
            )
        if not np.all(np.isfinite(positions)):
            raise ValueError("joint_positions must contain only finite values")
        if positions.shape[0] == 0:
            return np.empty((0,), dtype=float)

        jacobian_batch = getattr(self.kinematics, "jacobian_batch", None)
        if not callable(jacobian_batch):
            return np.asarray(
                [self.singularity_ratio(position) for position in positions],
                dtype=float,
            )
        jacobians = np.asarray(jacobian_batch(positions), dtype=float).copy()
        if jacobians.shape != (len(positions), 6, self.lower.size):
            raise ValueError("jacobian_batch returned an invalid shape")
        jacobians[:, 3:, :] *= float(
            self.cfg["singularity_characteristic_length_m"]
        )
        singular_values = np.linalg.svd(jacobians, compute_uv=False)
        maximum = singular_values[:, 0]
        minimum = singular_values[:, -1]
        return np.divide(
            minimum,
            maximum,
            out=np.zeros_like(minimum),
            where=maximum > 0.0,
        )

    def _singularity_metrics_from_jacobian(self, jacobian):
        jacobian = np.asarray(jacobian, dtype=float).copy()
        jacobian[3:, :] *= float(self.cfg["singularity_characteristic_length_m"])
        singular_values = np.linalg.svd(jacobian, compute_uv=False)
        maximum = float(singular_values[0]) if singular_values.size else 0.0
        minimum = float(singular_values[-1]) if singular_values.size else 0.0
        ratio = minimum / maximum if maximum > 0.0 else 0.0
        return {
            "minimum_scaled_singular_value": minimum,
            "maximum_scaled_singular_value": maximum,
            "singularity_ratio": ratio,
        }

    def singularity_ratio(self, q):
        return self.singularity_metrics(q)["singularity_ratio"]

    def singularity_ratio_gradients(self, joint_positions):
        """Return finite-difference gradients of the normalized singularity ratio."""
        positions = np.asarray(joint_positions, dtype=float)
        if positions.ndim == 1:
            positions = positions[None, :]
        if positions.ndim != 2 or positions.shape[1] != self.lower.size:
            raise ValueError(
                f"joint_positions must have shape (samples, {self.lower.size})"
            )
        if not np.all(np.isfinite(positions)):
            raise ValueError("joint_positions must contain only finite values")
        if len(positions) == 0:
            return np.empty((0, self.lower.size), dtype=float)

        epsilon = float(self.cfg.get("manipulability_gradient_step_rad", 0.02))
        offsets = np.zeros((2 * self.lower.size, self.lower.size), dtype=float)
        axes = np.arange(self.lower.size)
        offsets[2 * axes, axes] = epsilon
        offsets[2 * axes + 1, axes] = -epsilon
        perturbed = np.clip(
            positions[:, None, :] + offsets[None, :, :],
            self.lower[None, None, :],
            self.upper[None, None, :],
        )
        ratios = self.singularity_ratios(
            perturbed.reshape(-1, self.lower.size)
        ).reshape(len(positions), 2 * self.lower.size)
        baseline = self.singularity_ratios(positions)
        distances = (
            perturbed[:, 2 * axes, axes]
            - perturbed[:, 2 * axes + 1, axes]
        )
        differences = ratios[:, 2 * axes] - ratios[:, 2 * axes + 1]
        gradients = np.divide(
            differences,
            distances,
            out=np.zeros_like(differences),
            where=distances > 1e-12,
        )
        plus_distance = perturbed[:, 2 * axes, axes] - positions[:, axes]
        minus_distance = positions[:, axes] - perturbed[:, 2 * axes + 1, axes]
        plus_gain = np.divide(
            ratios[:, 2 * axes] - baseline[:, None],
            plus_distance,
            out=np.zeros_like(gradients),
            where=plus_distance > 1e-12,
        )
        minus_gain = np.divide(
            ratios[:, 2 * axes + 1] - baseline[:, None],
            minus_distance,
            out=np.zeros_like(gradients),
            where=minus_distance > 1e-12,
        )
        flat = np.abs(gradients) < 1e-8
        choose_plus = plus_gain >= minus_gain
        gradients = np.where(
            flat & (np.maximum(plus_gain, minus_gain) > 0.0),
            np.where(choose_plus, plus_gain, -minus_gain),
            gradients,
        )
        return gradients

    @staticmethod
    def _skew(vector):
        x, y, z = np.asarray(vector, dtype=float)
        return np.array(
            [[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]],
            dtype=float,
        )

    @classmethod
    def _so3_right_jacobian_inverse(cls, rotation_error):
        """Compute the SO(3) right Jacobian inverse for the rotation-vector residual."""
        vector = np.asarray(rotation_error, dtype=float)
        angle = float(np.linalg.norm(vector))
        skew = cls._skew(vector)
        if angle < 1e-5:
            angle_squared = angle * angle
            coefficient = (
                1.0 / 12.0
                + angle_squared / 720.0
                + angle_squared * angle_squared / 30240.0
            )
        else:
            sine = math.sin(angle)
            if abs(sine) < 1e-7:
                coefficient = 1.0 / (angle * angle)
            else:
                coefficient = (
                    1.0 / (angle * angle)
                    - (1.0 + math.cos(angle)) / (2.0 * angle * sine)
                )
        return np.eye(3) + 0.5 * skew + coefficient * (skew @ skew)

    @staticmethod
    def _rotation_vectors_batch(rotations):
        matrices = np.asarray(rotations, dtype=float)
        cosine = np.clip(
            (np.trace(matrices, axis1=1, axis2=2) - 1.0) * 0.5,
            -1.0,
            1.0,
        )
        vee = 0.5 * np.column_stack((
            matrices[:, 2, 1] - matrices[:, 1, 2],
            matrices[:, 0, 2] - matrices[:, 2, 0],
            matrices[:, 1, 0] - matrices[:, 0, 1],
        ))
        sine = np.linalg.norm(vee, axis=1)
        angles = np.arctan2(sine, cosine)
        factors = np.ones_like(angles)
        regular = sine > 1e-10
        factors[regular] = angles[regular] / sine[regular]
        vectors = vee * factors[:, None]
        near_pi = np.flatnonzero((cosine < 0.0) & (sine < 1e-5))
        for index in near_pi:
            vectors[index] = rotation_vector(matrices[index])
        return vectors

    @classmethod
    def _so3_right_jacobian_inverse_batch(cls, rotation_errors):
        vectors = np.asarray(rotation_errors, dtype=float)
        angles = np.linalg.norm(vectors, axis=1)
        skew = np.zeros((len(vectors), 3, 3), dtype=float)
        x, y, z = vectors.T
        skew[:, 0, 1] = -z
        skew[:, 0, 2] = y
        skew[:, 1, 0] = z
        skew[:, 1, 2] = -x
        skew[:, 2, 0] = -y
        skew[:, 2, 1] = x
        angle_squared = angles**2
        coefficient = np.empty_like(angles)
        small = angles < 1e-5
        coefficient[small] = (
            1.0 / 12.0
            + angle_squared[small] / 720.0
            + angle_squared[small] ** 2 / 30240.0
        )
        regular = ~small
        regular_angles = angles[regular]
        sine = np.sin(regular_angles)
        cosine = np.cos(regular_angles)
        near_pi = np.abs(sine) < 1e-7
        regular_coefficients = np.empty_like(regular_angles)
        regular_coefficients[near_pi] = 1.0 / regular_angles[near_pi] ** 2
        regular_coefficients[~near_pi] = (
            1.0 / regular_angles[~near_pi] ** 2
            - (1.0 + cosine[~near_pi])
            / (2.0 * regular_angles[~near_pi] * sine[~near_pi])
        )
        coefficient[regular] = regular_coefficients
        identity = np.broadcast_to(np.eye(3), skew.shape)
        return identity + 0.5 * skew + coefficient[:, None, None] * (
            skew @ skew
        )

    def solve_matrices_batch(self, goals, seeds, *, cancel_event=None):
        """Solve independent target poses in a batch, returning joint solutions and per-item convergence flags."""
        goal_matrices = np.asarray(goals, dtype=float)
        initial = np.asarray(seeds, dtype=float)
        if initial.ndim != 2 or initial.shape[1] != self.lower.size:
            raise ValueError(
                f"seeds must have shape (samples, {self.lower.size})"
            )
        expected_goal_shape = (len(initial), 4, 4)
        if goal_matrices.shape != expected_goal_shape:
            raise ValueError(f"goals must have shape {expected_goal_shape}")
        if not np.all(np.isfinite(goal_matrices)) or not np.all(np.isfinite(initial)):
            raise ValueError("goals and seeds must contain only finite values")
        if len(initial) == 0:
            return initial.copy(), np.empty((0,), dtype=bool)

        forward_jacobian_batch = getattr(
            self.kinematics,
            "forward_and_jacobian_batch",
            None,
        )
        forward_batch = getattr(self.kinematics, "forward_batch", None)
        jacobian_batch = getattr(self.kinematics, "jacobian_batch", None)
        if callable(forward_jacobian_batch):
            evaluate_batch = forward_jacobian_batch
        elif callable(forward_batch) and callable(jacobian_batch):
            evaluate_batch = lambda positions: (
                forward_batch(positions),
                jacobian_batch(positions),
            )
        else:
            solutions = initial.copy()
            converged = np.zeros(len(initial), dtype=bool)
            for index, (goal, seed) in enumerate(zip(goal_matrices, initial)):
                if cancel_event is not None and cancel_event.is_set():
                    raise IKError("inverse-kinematics planning cancelled")
                solution = self._iterate(goal, seed, cancel_event)
                if solution is not None:
                    solutions[index] = solution
                    converged[index] = True
            return solutions, converged

        q = np.clip(initial.copy(), self.lower, self.upper)
        converged = np.zeros(len(q), dtype=bool)
        active = np.ones(len(q), dtype=bool)
        position_weight = float(self.cfg["position_weight"])
        rotation_weight = float(self.cfg["rotation_weight"])
        damping = float(self.cfg["damping"])
        max_step = float(self.cfg["max_step_rad"])
        position_tolerance = float(self.cfg["position_tolerance_m"])
        rotation_tolerance = float(self.cfg["rotation_tolerance_rad"])
        warning_ratio = float(self.cfg["singularity_warning_ratio"])
        max_damping_scale = float(self.cfg["singularity_max_damping_scale"])
        characteristic_length = float(
            self.cfg["singularity_characteristic_length_m"]
        )

        for iteration in range(int(self.cfg["max_iterations"])):
            if iteration > 0 and iteration % 8 == 0:
                time.sleep(0)
            if cancel_event is not None and cancel_event.is_set():
                raise IKError("inverse-kinematics planning cancelled")

            current, geometric_jacobian = evaluate_batch(q)
            current = np.asarray(current, dtype=float)
            geometric_jacobian = np.asarray(geometric_jacobian, dtype=float)
            if current.shape != (len(q), 4, 4):
                raise ValueError("forward_batch returned an invalid shape")
            if geometric_jacobian.shape != (len(q), 6, self.lower.size):
                raise ValueError("jacobian_batch returned an invalid shape")

            position_error = goal_matrices[:, :3, 3] - current[:, :3, 3]
            relative_rotation = (
                goal_matrices[:, :3, :3]
                @ np.swapaxes(current[:, :3, :3], 1, 2)
            )
            rotation_error = self._rotation_vectors_batch(relative_rotation)
            position_norm = np.linalg.norm(position_error, axis=1)
            rotation_norm = np.linalg.norm(rotation_error, axis=1)
            reached = active & (
                (position_norm <= position_tolerance)
                & (rotation_norm <= rotation_tolerance)
            )
            converged[reached] = True
            active[reached] = False
            if not np.any(active):
                break

            error = np.concatenate((
                position_weight * position_error,
                rotation_weight * rotation_error,
            ), axis=1)
            jacobian = geometric_jacobian.copy()
            jacobian[:, :3, :] *= position_weight
            rotation_jacobian = self._so3_right_jacobian_inverse_batch(
                rotation_error
            ) @ geometric_jacobian[:, 3:, :]
            jacobian[:, 3:, :] = rotation_weight * rotation_jacobian

            scaled_jacobian = geometric_jacobian.copy()
            scaled_jacobian[:, 3:, :] *= characteristic_length
            singular_values = np.linalg.svd(
                scaled_jacobian,
                compute_uv=False,
            )
            maximum = singular_values[:, 0]
            minimum = singular_values[:, -1]
            ratios = np.divide(
                minimum,
                maximum,
                out=np.zeros_like(minimum),
                where=maximum > 0.0,
            )
            damping_scales = np.minimum(
                max_damping_scale,
                warning_ratio
                / np.maximum(ratios, warning_ratio / max_damping_scale),
            )
            effective_damping = damping * np.maximum(1.0, damping_scales)
            normal = jacobian @ np.swapaxes(jacobian, 1, 2)
            normal += (
                effective_damping[:, None, None] ** 2
                * np.eye(6)[None, :, :]
            )
            try:
                task_step = np.linalg.solve(normal, error[..., None])[..., 0]
            except np.linalg.LinAlgError as exc:
                raise IKError("singular batched damped least-squares system") from exc
            step = np.einsum(
                "nji,nj->ni",
                jacobian,
                task_step,
                optimize=True,
            )
            step_norm = np.linalg.norm(step, axis=1)
            scale = np.minimum(1.0, max_step / np.maximum(step_norm, 1e-15))
            next_q = np.clip(q + step * scale[:, None], self.lower, self.upper)
            stuck = active & (np.max(np.abs(next_q - q), axis=1) < 1e-10)
            active[stuck] = False
            q[active] = next_q[active]

        return q, converged

    def _joint_limit_direction(self, q):
        """Return a bounded descent direction away from nearby joint limits."""
        span = np.maximum(self.upper - self.lower, 1e-9)
        fraction = np.clip((q - self.lower) / span, 1e-4, 1.0 - 1e-4)
        direction = (1.0 / fraction - 1.0 / (1.0 - fraction)) / span
        norm = float(np.linalg.norm(direction))
        if norm > 1e-12:
            direction /= norm
        return direction

    def _manipulability_direction(self, q):
        """Estimate the gradient of the normalized Jacobian singularity ratio."""
        gradient = self.singularity_ratio_gradients(q)[0]
        norm = float(np.linalg.norm(gradient))
        if norm > 1e-12:
            gradient /= norm
        return gradient

    def _nullspace_step(self, q, jacobian, reference):
        """Use the seventh joint's null space to improve margin and manipulability."""
        max_step = float(self.cfg.get("nullspace_step_rad", 0.02))
        if max_step <= 0.0:
            return np.zeros_like(q)
        limit_direction = self._joint_limit_direction(q)
        manipulability_direction = self._manipulability_direction(q)
        reference_direction = (reference - q) / np.maximum(self.upper - self.lower, 1e-9)
        reference_norm = float(np.linalg.norm(reference_direction))
        if reference_norm > 1e-12:
            reference_direction /= reference_norm
        gradient = (
            0.60 * manipulability_direction
            + 0.30 * limit_direction
            + 0.10 * reference_direction
        )
        norm = float(np.linalg.norm(gradient))
        if norm <= 1e-12:
            return np.zeros_like(q)
        gradient /= norm
        try:
            nullspace = np.eye(len(q)) - np.linalg.pinv(jacobian, rcond=1e-6) @ jacobian
        except np.linalg.LinAlgError:
            return np.zeros_like(q)
        step = nullspace @ (max_step * gradient)
        step_norm = float(np.linalg.norm(step))
        if step_norm > max_step:
            step *= max_step / step_norm
        return step

    def _iterate(self, goal, initial, cancel_event=None, *, reference=None):
        q = np.clip(np.asarray(initial, dtype=float), self.lower, self.upper)
        if reference is None:
            reference = q.copy()
        position_weight = float(self.cfg["position_weight"])
        rotation_weight = float(self.cfg["rotation_weight"])
        damping = float(self.cfg["damping"])
        max_step = float(self.cfg["max_step_rad"])
        pos_tol = float(self.cfg["position_tolerance_m"])
        rot_tol = float(self.cfg["rotation_tolerance_rad"])

        for iteration in range(int(self.cfg["max_iterations"])):
            if iteration > 0 and iteration % 8 == 0:
                # Even when one IK solve takes many iterations, yield so the serial receive and control-monitor threads can run promptly.
                time.sleep(0)
            if cancel_event is not None and cancel_event.is_set():
                raise IKError("inverse-kinematics planning cancelled")
            forward_and_jacobian = getattr(
                self.kinematics,
                "forward_and_jacobian",
                None,
            )
            if callable(forward_and_jacobian):
                current, geometric_jacobian = forward_and_jacobian(q)
            else:
                current = self.kinematics.forward(q)
                geometric_jacobian = self.kinematics.jacobian(q)
            position_error, rotation_error = self._error(current, goal)
            if np.linalg.norm(position_error) <= pos_tol and np.linalg.norm(rotation_error) <= rot_tol:
                return q
            error = np.concatenate((position_weight * position_error, rotation_weight * rotation_error))
            jacobian = np.asarray(geometric_jacobian, dtype=float).copy()
            jacobian[:3, :] *= position_weight
            jacobian[3:, :] = (
                rotation_weight
                * self._so3_right_jacobian_inverse(rotation_error)
                @ jacobian[3:, :]
            )

            singularity_ratio = self._singularity_metrics_from_jacobian(
                geometric_jacobian
            )["singularity_ratio"]
            warning_ratio = float(self.cfg["singularity_warning_ratio"])
            max_damping_scale = float(self.cfg["singularity_max_damping_scale"])
            damping_scale = min(
                max_damping_scale,
                warning_ratio / max(singularity_ratio, warning_ratio / max_damping_scale),
            )
            minimum_damping = damping * max(1.0, damping_scale)
            effective_damping = minimum_damping
            current_cost = float(np.dot(error, error))
            accepted = False
            secondary_step = (
                self._nullspace_step(q, jacobian, reference)
                if singularity_ratio < warning_ratio else np.zeros_like(q)
            )
            for _ in range(5):
                matrix = jacobian @ jacobian.T + (
                    effective_damping * effective_damping
                ) * np.eye(6)
                try:
                    step = jacobian.T @ np.linalg.solve(matrix, error)
                except np.linalg.LinAlgError as exc:
                    raise IKError("singular damped least-squares system") from exc

                if np.any(secondary_step):
                    step += secondary_step * min(
                        1.0, minimum_damping / max(effective_damping, 1e-12)
                    )
                norm = float(np.linalg.norm(step))
                if norm > max_step:
                    step *= max_step / norm

                for backtrack in range(6):
                    candidate = np.clip(
                        q + step * (0.5 ** backtrack), self.lower, self.upper,
                    )
                    if float(np.max(np.abs(candidate - q))) < 1e-10:
                        continue
                    candidate_pose = self.kinematics.forward(candidate)
                    candidate_position_error, candidate_rotation_error = self._error(
                        candidate_pose, goal,
                    )
                    candidate_error = np.concatenate((
                        position_weight * candidate_position_error,
                        rotation_weight * candidate_rotation_error,
                    ))
                    candidate_cost = float(np.dot(candidate_error, candidate_error))
                    if candidate_cost < current_cost - max(1e-14, current_cost * 1e-9):
                        q = candidate
                        accepted = True
                        break
                if accepted:
                    break
                effective_damping *= 4.0

            if not accepted:
                break
        return None

    def solve_single(self, goal, seed, *, cancel_event=None, reference=None):
        """Solve once from a continuous seed without generating restart branches."""
        goal_matrix = pose_to_matrix(goal)
        initial = np.asarray(seed, dtype=float)
        if initial.shape != self.lower.shape or not np.all(np.isfinite(initial)):
            raise IKError("IK seed must contain one finite value per joint")
        initial = np.clip(initial, self.lower, self.upper)
        solution = self._iterate(
            goal_matrix,
            initial,
            cancel_event,
            reference=initial if reference is None else np.asarray(reference, dtype=float),
        )
        if solution is None:
            raise IKError("IK did not converge from the continuous path seed")
        return solution
