# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..errors import ConfigurationError
from .urdf_model import _axis_rotation, _rotation_rpy, _vec


@dataclass(frozen=True)
class LinkInertia:
    mass: float
    center_of_mass: np.ndarray
    inertial_rotation: np.ndarray
    tensor: np.ndarray


class URDFDynamics:
    """Newton-Euler joint-space dynamics using inertial elements in a URDF chain."""

    def __init__(self, kinematics, config, base_rpy):
        self.kinematics = kinematics
        self.joint_names = tuple(kinematics.joint_names)
        self.joint_index = {name: i for i, name in enumerate(self.joint_names)}
        try:
            root = ET.parse(Path(kinematics.path)).getroot()
        except (ET.ParseError, OSError) as exc:
            raise ConfigurationError(f"cannot read dynamics from URDF {kinematics.path}: {exc}") from exc
        self.link_inertias = self._read_link_inertias(root)
        chain_links = {joint.child for joint in kinematics.chain}
        dynamic_links = chain_links.intersection(self.link_inertias)
        if not dynamic_links:
            raise ConfigurationError("configured URDF chain has no link inertial data for dynamics")

        # Match pyarmdyn: base_rpy is the base orientation relative to the world frame,
        # so R(base_rpy)^T transforms the world gravity vector back into the arm base frame.
        self.base_rpy = np.asarray(base_rpy, dtype=float)
        self.gravity_vector = _rotation_rpy(self.base_rpy).T @ np.array([0.0, 0.0, -9.81])
        self.gravity_scale = np.asarray(config["gravity_scale"], dtype=float)
        self.inertia_scale = np.asarray(config["inertia_scale"], dtype=float)
        self.coriolis_scale = np.asarray(config["coriolis_scale"], dtype=float)
        self.coriolis_enabled = bool(config["coriolis_enabled"])
        self.rotor_inertia = np.asarray(config["rotor_inertia_joint_kg_m2"], dtype=float)
        self.payload_mass = float(config["payload_mass_kg"])
        self.payload_com_tool = np.asarray(config["payload_com_tool_m"], dtype=float)
        self.friction = config["friction"]

    @staticmethod
    def _read_link_inertias(root):
        result = {}
        for link in root.findall("link"):
            inertial = link.find("inertial")
            if inertial is None:
                continue
            mass_node = inertial.find("mass")
            inertia_node = inertial.find("inertia")
            if mass_node is None or inertia_node is None:
                raise ConfigurationError(f"URDF link {link.get('name')} inertial needs mass and inertia")
            try:
                mass = float(mass_node.get("value"))
                origin = inertial.find("origin")
                com = _vec(origin.get("xyz") if origin is not None else None, [0.0, 0.0, 0.0])
                rpy = _vec(origin.get("rpy") if origin is not None else None, [0.0, 0.0, 0.0])
                values = {key: float(inertia_node.get(key)) for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
            except (TypeError, ValueError) as exc:
                raise ConfigurationError(f"URDF link {link.get('name')} has invalid inertial values") from exc
            tensor = np.array([
                [values["ixx"], values["ixy"], values["ixz"]],
                [values["ixy"], values["iyy"], values["iyz"]],
                [values["ixz"], values["iyz"], values["izz"]],
            ], dtype=float)
            if not math.isfinite(mass) or mass < 0.0 or not np.all(np.isfinite(tensor)):
                raise ConfigurationError(f"URDF link {link.get('name')} has non-finite or negative inertial values")
            if mass > 0.0 and float(np.min(np.linalg.eigvalsh(tensor))) < -1e-9:
                raise ConfigurationError(f"URDF link {link.get('name')} inertia tensor is not positive semidefinite")
            result[link.get("name", "")] = LinkInertia(mass, com, _rotation_rpy(rpy), tensor)
        return result

    def _inverse_dynamics(self, q, dq, ddq, gravity):
        q = np.asarray(q, dtype=float)
        dq = np.asarray(dq, dtype=float)
        ddq = np.asarray(ddq, dtype=float)
        gravity = np.asarray(gravity, dtype=float)
        joint_count = len(self.joint_names)
        if any(vector.shape != (joint_count,) for vector in (q, dq, ddq)) or gravity.shape != (3,):
            raise ValueError("dynamics expects matching joint vectors and a three-axis gravity vector")
        if any(not np.all(np.isfinite(vector)) for vector in (q, dq, ddq, gravity)):
            raise ValueError("dynamics inputs must be finite")

        base = self.kinematics.chain[0].parent
        transforms = {base: np.eye(4)}
        angular_velocity = {base: np.zeros(3)}
        angular_acceleration = {base: np.zeros(3)}
        linear_acceleration = {base: np.zeros(3)}
        force = {base: np.zeros(3)}
        moment = {base: np.zeros(3)}
        joint_axes = {}

        for joint in self.kinematics.chain:
            parent_transform = transforms[joint.parent]
            parent_position = parent_transform[:3, 3]
            parent_omega = angular_velocity[joint.parent]
            parent_alpha = angular_acceleration[joint.parent]
            parent_linear_accel = linear_acceleration[joint.parent]
            joint_transform = parent_transform @ joint.origin
            joint_position = joint_transform[:3, 3]
            offset = joint_position - parent_position
            child_linear_accel = (
                parent_linear_accel + np.cross(parent_alpha, offset)
                + np.cross(parent_omega, np.cross(parent_omega, offset))
            )
            child_transform = joint_transform.copy()
            child_omega = parent_omega.copy()
            child_alpha = parent_alpha.copy()
            if joint.joint_type in ("revolute", "continuous"):
                index = self.joint_index[joint.name]
                axis = joint_transform[:3, :3] @ joint.axis
                rate = float(dq[index])
                child_transform[:3, :3] = joint_transform[:3, :3] @ _axis_rotation(joint.axis, float(q[index]))
                child_omega = parent_omega + axis * rate
                child_alpha = parent_alpha + axis * float(ddq[index]) + np.cross(parent_omega, axis * rate)
                joint_axes[joint.name] = axis
            transforms[joint.child] = child_transform
            angular_velocity[joint.child] = child_omega
            angular_acceleration[joint.child] = child_alpha
            linear_acceleration[joint.child] = child_linear_accel
            force[joint.child] = np.zeros(3)
            moment[joint.child] = np.zeros(3)

        for joint in self.kinematics.chain:
            body = self.link_inertias.get(joint.child)
            if body is None or body.mass == 0.0:
                continue
            link_transform = transforms[joint.child]
            rotation = link_transform[:3, :3]
            omega = angular_velocity[joint.child]
            alpha = angular_acceleration[joint.child]
            com_offset = rotation @ body.center_of_mass
            com_accel = (
                linear_acceleration[joint.child] + np.cross(alpha, com_offset)
                + np.cross(omega, np.cross(omega, com_offset))
            )
            body_force = body.mass * (com_accel - gravity)
            inertial_rotation = rotation @ body.inertial_rotation
            inertia_world = inertial_rotation @ body.tensor @ inertial_rotation.T
            body_moment_com = inertia_world @ alpha + np.cross(omega, inertia_world @ omega)
            force[joint.child] += body_force
            moment[joint.child] += body_moment_com + np.cross(com_offset, body_force)

        if self.payload_mass > 0.0:
            tool_link = self.kinematics.chain[-1].child
            link_transform = transforms[tool_link]
            tool_transform = link_transform @ self.kinematics.tool_offset
            com_offset = tool_transform[:3, 3] - link_transform[:3, 3] + tool_transform[:3, :3] @ self.payload_com_tool
            omega = angular_velocity[tool_link]
            alpha = angular_acceleration[tool_link]
            com_accel = (
                linear_acceleration[tool_link] + np.cross(alpha, com_offset)
                + np.cross(omega, np.cross(omega, com_offset))
            )
            payload_force = self.payload_mass * (com_accel - gravity)
            force[tool_link] += payload_force
            moment[tool_link] += np.cross(com_offset, payload_force)

        tau = np.zeros(joint_count, dtype=float)
        for joint in reversed(self.kinematics.chain):
            child_force = force[joint.child]
            child_moment = moment[joint.child]
            if joint.joint_type in ("revolute", "continuous"):
                tau[self.joint_index[joint.name]] = float(np.dot(joint_axes[joint.name], child_moment))
            parent_position = transforms[joint.parent][:3, 3]
            child_position = transforms[joint.child][:3, 3]
            force[joint.parent] += child_force
            moment[joint.parent] += child_moment + np.cross(child_position - parent_position, child_force)
        return tau

    def _mass_gravity_coriolis(self, q, dq, *, separate_payload_gravity=False):
        """Compute M(q), G(q), and C(q,dq)dq from shared rigid-body kinematics."""
        q = np.asarray(q, dtype=float)
        dq = np.asarray(dq, dtype=float)
        joint_count = len(self.joint_names)
        if q.shape != (joint_count,) or dq.shape != (joint_count,) or not np.all(np.isfinite(q)) or not np.all(np.isfinite(dq)):
            raise ValueError("dynamics expects finite joint position and velocity vectors")
        base = self.kinematics.chain[0].parent
        transforms = {base: np.eye(4)}
        angular_velocity = {base: np.zeros(3)}
        angular_acceleration = {base: np.zeros(3)}
        linear_acceleration = {base: np.zeros(3)}
        joint_positions = np.zeros((joint_count, 3), dtype=float)
        joint_axes = np.zeros((joint_count, 3), dtype=float)
        joint_segment = np.full(joint_count, -1, dtype=int)
        for segment_index, joint in enumerate(self.kinematics.chain):
            parent_transform = transforms[joint.parent]
            parent_omega = angular_velocity[joint.parent]
            parent_alpha = angular_acceleration[joint.parent]
            parent_linear_accel = linear_acceleration[joint.parent]
            joint_transform = parent_transform @ joint.origin
            offset = joint_transform[:3, 3] - parent_transform[:3, 3]
            child_linear_accel = (
                parent_linear_accel + np.cross(parent_alpha, offset)
                + np.cross(parent_omega, np.cross(parent_omega, offset))
            )
            child_transform = joint_transform.copy()
            child_omega = parent_omega.copy()
            child_alpha = parent_alpha.copy()
            if joint.joint_type in ("revolute", "continuous"):
                index = self.joint_index[joint.name]
                joint_positions[index] = joint_transform[:3, 3]
                axis = joint_transform[:3, :3] @ joint.axis
                joint_axes[index] = axis
                joint_segment[index] = segment_index
                child_transform[:3, :3] = joint_transform[:3, :3] @ _axis_rotation(joint.axis, float(q[index]))
                child_omega = parent_omega + axis * float(dq[index])
                child_alpha = parent_alpha + np.cross(parent_omega, axis * float(dq[index]))
            transforms[joint.child] = child_transform
            angular_velocity[joint.child] = child_omega
            angular_acceleration[joint.child] = child_alpha
            linear_acceleration[joint.child] = child_linear_accel

        mass_matrix = np.zeros((joint_count, joint_count), dtype=float)
        gravity_torque = np.zeros(joint_count, dtype=float)
        payload_gravity_torque = np.zeros(joint_count, dtype=float)
        coriolis_torque = np.zeros(joint_count, dtype=float)

        def accumulate_body(
            mass, center, inertia_world, last_segment, link_name,
            gravity_accumulator=None,
        ):
            if mass <= 0.0:
                return
            jacobian_v = np.zeros((3, joint_count), dtype=float)
            jacobian_w = np.zeros((3, joint_count), dtype=float)
            for index in range(joint_count):
                if joint_segment[index] <= last_segment:
                    axis = joint_axes[index]
                    jacobian_w[:, index] = axis
                    jacobian_v[:, index] = np.cross(axis, center - joint_positions[index])
            mass_matrix[:] += mass * (jacobian_v.T @ jacobian_v) + jacobian_w.T @ inertia_world @ jacobian_w
            gravity_output = gravity_torque if gravity_accumulator is None else gravity_accumulator
            gravity_output[:] += jacobian_v.T @ (-mass * self.gravity_vector)
            omega = angular_velocity[link_name]
            alpha = angular_acceleration[link_name]
            com_offset = center - transforms[link_name][:3, 3]
            linear_accel = (
                linear_acceleration[link_name] + np.cross(alpha, com_offset)
                + np.cross(omega, np.cross(omega, com_offset))
            )
            body_force = mass * linear_accel
            body_moment = inertia_world @ alpha + np.cross(omega, inertia_world @ omega)
            coriolis_torque[:] += jacobian_v.T @ body_force + jacobian_w.T @ body_moment

        for segment_index, joint in enumerate(self.kinematics.chain):
            body = self.link_inertias.get(joint.child)
            if body is None or body.mass == 0.0:
                continue
            link_transform = transforms[joint.child]
            rotation = link_transform[:3, :3]
            center = link_transform[:3, 3] + rotation @ body.center_of_mass
            inertial_rotation = rotation @ body.inertial_rotation
            inertia_world = inertial_rotation @ body.tensor @ inertial_rotation.T
            accumulate_body(body.mass, center, inertia_world, segment_index, joint.child)

        if self.payload_mass > 0.0:
            tool_link = self.kinematics.chain[-1].child
            link_transform = transforms[tool_link]
            tool_transform = link_transform @ self.kinematics.tool_offset
            center = tool_transform[:3, 3] + tool_transform[:3, :3] @ self.payload_com_tool
            accumulate_body(
                self.payload_mass, center, np.zeros((3, 3)),
                len(self.kinematics.chain), tool_link,
                gravity_accumulator=payload_gravity_torque,
            )
        if separate_payload_gravity:
            return mass_matrix, gravity_torque, coriolis_torque, payload_gravity_torque
        return mass_matrix, gravity_torque + payload_gravity_torque, coriolis_torque

    def model_torques(self, q, dq, ddq):
        mass_matrix, arm_gravity, coriolis, payload_gravity = self._mass_gravity_coriolis(
            q, dq, separate_payload_gravity=True,
        )
        inertia = (mass_matrix @ np.asarray(ddq, dtype=float)) * self.inertia_scale
        inertia += self.rotor_inertia * np.asarray(ddq, dtype=float)
        # gravity_scale only calibrates the gravity model of the URDF arm body.
        # The configured payload mass and center of mass are measured external load
        # and compensate gravity at 1:1, so arm-body tuning cannot over- or under-scale it.
        gravity = arm_gravity * self.gravity_scale + payload_gravity
        if not self.coriolis_enabled:
            coriolis[:] = 0.0
        else:
            coriolis = coriolis * self.coriolis_scale
        return {"gravity": gravity, "inertia": inertia, "coriolis": coriolis}

    def friction_torque(self, position_error):
        error = np.asarray(position_error, dtype=float)
        friction = self.friction
        if not friction["enabled"]:
            return np.zeros(len(self.joint_names), dtype=float)
        magnitude = np.asarray(friction["torque_nm"], dtype=float)
        deadband = float(friction["position_error_deadband_rad"])
        return magnitude * np.tanh(error / deadband)

    def friction_velocity_torque(self, velocity):
        """Compensate Coulomb friction in the measured motion direction."""
        dq = np.asarray(velocity, dtype=float)
        friction = self.friction
        if not friction["enabled"]:
            return np.zeros(len(self.joint_names), dtype=float)
        magnitude = np.asarray(friction["torque_nm"], dtype=float)
        smoothing = float(friction["velocity_smoothing_rad_s"])
        return magnitude * np.tanh(dq / smoothing)

    def feedforward(self, q, dq, ddq, measured_q):
        components = self.model_torques(q, dq, ddq)
        components["friction"] = self.friction_torque(
            np.asarray(q, dtype=float) - np.asarray(measured_q, dtype=float)
        )
        return components
