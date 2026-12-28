# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List

import numpy as np

from ..errors import ConfigurationError


def _vec(text, default):
    if text is None:
        return np.asarray(default, dtype=float)
    values = np.fromstring(text, sep=" ", dtype=float)
    if values.shape != (3,) or not np.all(np.isfinite(values)):
        raise ConfigurationError(f"invalid URDF vector: {text!r}")
    return values


def _rotation_rpy(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _origin_transform(xyz, rpy):
    transform = np.eye(4)
    transform[:3, :3] = _rotation_rpy(rpy)
    transform[:3, 3] = xyz
    return transform


def _axis_rotation(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array([
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ])


@dataclass(frozen=True)
class JointSpec:
    name: str
    joint_type: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray


class URDFKinematics:
    """Small URDF chain reader for fixed and revolute joints; no ROS runtime."""

    def __init__(self, urdf_path: Path, base_link: str, tool_link: str, joint_names, tool_offset=None):
        self.path = Path(urdf_path).resolve()
        if not self.path.is_file():
            raise ConfigurationError(f"URDF not found: {self.path}")
        try:
            root = ET.parse(self.path).getroot()
        except (ET.ParseError, OSError) as exc:
            raise ConfigurationError(f"cannot parse URDF {self.path}: {exc}") from exc
        child_joint: Dict[str, JointSpec] = {}
        for joint in root.findall("joint"):
            parent_node, child_node = joint.find("parent"), joint.find("child")
            if parent_node is None or child_node is None:
                raise ConfigurationError(f"URDF joint {joint.get('name')} needs parent and child")
            origin = joint.find("origin")
            xyz = _vec(origin.get("xyz") if origin is not None else None, [0.0, 0.0, 0.0])
            rpy = _vec(origin.get("rpy") if origin is not None else None, [0.0, 0.0, 0.0])
            axis_node = joint.find("axis")
            axis = _vec(axis_node.get("xyz") if axis_node is not None else None, [1.0, 0.0, 0.0])
            if np.linalg.norm(axis) < 1e-12:
                raise ConfigurationError(f"URDF joint {joint.get('name')} has zero axis")
            axis /= np.linalg.norm(axis)
            spec = JointSpec(
                joint.get("name", ""), joint.get("type", "fixed"), parent_node.get("link", ""),
                child_node.get("link", ""), _origin_transform(xyz, rpy), axis,
            )
            if spec.child in child_joint:
                raise ConfigurationError(f"URDF link {spec.child} has multiple parent joints")
            child_joint[spec.child] = spec

        reverse_chain: List[JointSpec] = []
        link = tool_link
        seen = set()
        while link != base_link:
            if link in seen or link not in child_joint:
                raise ConfigurationError(f"no URDF chain from {base_link} to {tool_link}")
            seen.add(link)
            spec = child_joint[link]
            reverse_chain.append(spec)
            link = spec.parent
        self.chain = tuple(reversed(reverse_chain))
        self.base_link = base_link
        self.tool_link = tool_link
        tool_offset = tool_offset or {"xyz": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]}
        self.tool_offset = _origin_transform(
            np.asarray(tool_offset["xyz"], dtype=float), np.asarray(tool_offset["rpy"], dtype=float),
        )
        self.joint_names = tuple(joint_names)
        chain_movable = [j.name for j in self.chain if j.joint_type in ("revolute", "continuous")]
        if tuple(chain_movable) != self.joint_names:
            raise ConfigurationError(f"URDF movable chain {chain_movable} does not match configured joints {self.joint_names}")
        unsupported = [j.name for j in self.chain if j.joint_type not in ("fixed", "revolute", "continuous")]
        if unsupported:
            raise ConfigurationError(f"unsupported URDF joint type on chain: {unsupported}")

    def link_transforms(self, q):
        """Return base-frame transforms for each link in the configured chain."""
        angles = np.asarray(q, dtype=float)
        if angles.shape != (len(self.joint_names),) or not np.all(np.isfinite(angles)):
            raise ValueError(f"q must contain {len(self.joint_names)} finite joint angles")
        transform = np.eye(4)
        transforms = {self.base_link: transform.copy()}
        index = 0
        for joint in self.chain:
            transform = transform @ joint.origin
            if joint.joint_type in ("revolute", "continuous"):
                rotation = np.eye(4)
                rotation[:3, :3] = _axis_rotation(joint.axis, float(angles[index]))
                transform = transform @ rotation
                index += 1
            transforms[joint.child] = transform.copy()
        return transforms

    def forward(self, q) -> np.ndarray:
        return self.forward_and_jacobian(q)[0]

    def forward_and_jacobian(self, q):
        """Compute the end-effector transform and geometric Jacobian in a single chain traversal."""
        angles = np.asarray(q, dtype=float)
        joint_count = len(self.joint_names)
        if angles.shape != (joint_count,) or not np.all(np.isfinite(angles)):
            raise ValueError(f"q must contain {joint_count} finite joint angles")

        transform = np.eye(4)
        axes = []
        origins = []
        index = 0
        for joint in self.chain:
            transform = transform @ joint.origin
            if joint.joint_type in ("revolute", "continuous"):
                axes.append(transform[:3, :3] @ joint.axis)
                origins.append(transform[:3, 3].copy())
                rotation = np.eye(4)
                rotation[:3, :3] = _axis_rotation(
                    joint.axis,
                    float(angles[index]),
                )
                transform = transform @ rotation
                index += 1

        tool_transform = transform @ self.tool_offset
        tool_position = tool_transform[:3, 3]
        jacobian = np.zeros((6, joint_count), dtype=float)
        for column, (axis, origin) in enumerate(zip(axes, origins)):
            jacobian[:3, column] = np.cross(axis, tool_position - origin)
            jacobian[3:, column] = axis
        return tool_transform, jacobian

    def jacobian(self, q) -> np.ndarray:
        """Return the 6xN geometric Jacobian at the configured tool frame.

        The top three rows are tool-origin linear velocity per radian and the
        bottom three rows are angular velocity per radian, both expressed in
        the base frame.
        """
        return self.forward_and_jacobian(q)[1]

    def forward_batch(self, q) -> np.ndarray:
        """Compute end-effector transforms for a batch of seven-axis joint states."""
        angles = np.asarray(q, dtype=float)
        joint_count = len(self.joint_names)
        if angles.ndim != 2 or angles.shape[1] != joint_count:
            raise ValueError(f"q must have shape (samples, {joint_count})")
        if not np.all(np.isfinite(angles)):
            raise ValueError("q must contain only finite values")
        sample_count = angles.shape[0]
        transforms = np.broadcast_to(
            np.eye(4),
            (sample_count, 4, 4),
        ).copy()
        joint_index = 0
        for joint in self.chain:
            transforms = transforms @ joint.origin
            if joint.joint_type not in ("revolute", "continuous"):
                continue
            axis = joint.axis
            angle = angles[:, joint_index]
            cosine = np.cos(angle)
            sine = np.sin(angle)
            one_minus_cosine = 1.0 - cosine
            x, y, z = axis
            rotation = np.empty((sample_count, 3, 3), dtype=float)
            rotation[:, 0, 0] = one_minus_cosine * x * x + cosine
            rotation[:, 0, 1] = one_minus_cosine * x * y - sine * z
            rotation[:, 0, 2] = one_minus_cosine * x * z + sine * y
            rotation[:, 1, 0] = one_minus_cosine * x * y + sine * z
            rotation[:, 1, 1] = one_minus_cosine * y * y + cosine
            rotation[:, 1, 2] = one_minus_cosine * y * z - sine * x
            rotation[:, 2, 0] = one_minus_cosine * x * z - sine * y
            rotation[:, 2, 1] = one_minus_cosine * y * z + sine * x
            rotation[:, 2, 2] = one_minus_cosine * z * z + cosine
            transforms[:, :3, :3] = transforms[:, :3, :3] @ rotation
            joint_index += 1
        return transforms @ self.tool_offset

    def jacobian_batch(self, q) -> np.ndarray:
        """Compute geometric Jacobians in a batch, returning an array of shape (samples, 6, joints)."""
        angles = np.asarray(q, dtype=float)
        joint_count = len(self.joint_names)
        if angles.ndim != 2 or angles.shape[1] != joint_count:
            raise ValueError(f"q must have shape (samples, {joint_count})")
        if not np.all(np.isfinite(angles)):
            raise ValueError("q must contain only finite values")
        sample_count = angles.shape[0]
        transforms = np.broadcast_to(
            np.eye(4),
            (sample_count, 4, 4),
        ).copy()
        axes = []
        origins = []
        joint_index = 0
        for joint in self.chain:
            transforms = transforms @ joint.origin
            if joint.joint_type not in ("revolute", "continuous"):
                continue
            axes.append(
                np.einsum(
                    "nij,j->ni",
                    transforms[:, :3, :3],
                    joint.axis,
                    optimize=True,
                )
            )
            origins.append(transforms[:, :3, 3].copy())
            angle = angles[:, joint_index]
            cosine = np.cos(angle)
            sine = np.sin(angle)
            one_minus_cosine = 1.0 - cosine
            x, y, z = joint.axis
            rotation = np.empty((sample_count, 3, 3), dtype=float)
            rotation[:, 0, 0] = one_minus_cosine * x * x + cosine
            rotation[:, 0, 1] = one_minus_cosine * x * y - sine * z
            rotation[:, 0, 2] = one_minus_cosine * x * z + sine * y
            rotation[:, 1, 0] = one_minus_cosine * x * y + sine * z
            rotation[:, 1, 1] = one_minus_cosine * y * y + cosine
            rotation[:, 1, 2] = one_minus_cosine * y * z - sine * x
            rotation[:, 2, 0] = one_minus_cosine * x * z - sine * y
            rotation[:, 2, 1] = one_minus_cosine * y * z + sine * x
            rotation[:, 2, 2] = one_minus_cosine * z * z + cosine
            transforms[:, :3, :3] = transforms[:, :3, :3] @ rotation
            joint_index += 1

        transforms = transforms @ self.tool_offset
        tool_positions = transforms[:, :3, 3]
        jacobians = np.zeros((sample_count, 6, joint_count), dtype=float)
        for column, (axis, origin) in enumerate(zip(axes, origins)):
            jacobians[:, :3, column] = np.cross(
                axis,
                tool_positions - origin,
            )
            jacobians[:, 3:, column] = axis
        return jacobians

    def forward_and_jacobian_batch(self, q):
        """Traverse the kinematic chain once in a batch to compute end-effector transforms and geometric Jacobians together."""
        angles = np.asarray(q, dtype=float)
        joint_count = len(self.joint_names)
        if angles.ndim != 2 or angles.shape[1] != joint_count:
            raise ValueError(f"q must have shape (samples, {joint_count})")
        if not np.all(np.isfinite(angles)):
            raise ValueError("q must contain only finite values")

        sample_count = len(angles)
        transforms = np.broadcast_to(
            np.eye(4),
            (sample_count, 4, 4),
        ).copy()
        axes = []
        origins = []
        joint_index = 0
        for joint in self.chain:
            transforms = transforms @ joint.origin
            if joint.joint_type not in ("revolute", "continuous"):
                continue
            axes.append(
                np.einsum(
                    "nij,j->ni",
                    transforms[:, :3, :3],
                    joint.axis,
                    optimize=True,
                )
            )
            origins.append(transforms[:, :3, 3].copy())

            angle = angles[:, joint_index]
            cosine = np.cos(angle)
            sine = np.sin(angle)
            one_minus_cosine = 1.0 - cosine
            x, y, z = joint.axis
            rotation = np.empty((sample_count, 3, 3), dtype=float)
            rotation[:, 0, 0] = one_minus_cosine * x * x + cosine
            rotation[:, 0, 1] = one_minus_cosine * x * y - sine * z
            rotation[:, 0, 2] = one_minus_cosine * x * z + sine * y
            rotation[:, 1, 0] = one_minus_cosine * x * y + sine * z
            rotation[:, 1, 1] = one_minus_cosine * y * y + cosine
            rotation[:, 1, 2] = one_minus_cosine * y * z - sine * x
            rotation[:, 2, 0] = one_minus_cosine * x * z - sine * y
            rotation[:, 2, 1] = one_minus_cosine * y * z + sine * x
            rotation[:, 2, 2] = one_minus_cosine * z * z + cosine
            transforms[:, :3, :3] = transforms[:, :3, :3] @ rotation
            joint_index += 1

        transforms = transforms @ self.tool_offset
        tool_positions = transforms[:, :3, 3]
        jacobians = np.zeros((sample_count, 6, joint_count), dtype=float)
        for column, (axis, origin) in enumerate(zip(axes, origins)):
            jacobians[:, :3, column] = np.cross(
                axis,
                tool_positions - origin,
            )
            jacobians[:, 3:, column] = axis
        return transforms, jacobians

    def linear_velocity_batch(self, q, dq) -> np.ndarray:
        """Compute tool-origin linear velocities for many joint states at once."""
        angles = np.asarray(q, dtype=float)
        velocities = np.asarray(dq, dtype=float)
        joint_count = len(self.joint_names)
        if angles.ndim != 2 or angles.shape[1] != joint_count:
            raise ValueError(f"q must have shape (samples, {joint_count})")
        if velocities.shape != angles.shape:
            raise ValueError("dq must have the same shape as q")
        if not np.all(np.isfinite(angles)) or not np.all(np.isfinite(velocities)):
            raise ValueError("q and dq must contain only finite values")
        sample_count = angles.shape[0]
        if sample_count == 0:
            return np.empty((0, 3), dtype=float)

        transforms = np.broadcast_to(np.eye(4), (sample_count, 4, 4)).copy()
        world_axes = []
        joint_origins = []
        q_index = 0
        for joint in self.chain:
            transforms = transforms @ joint.origin
            if joint.joint_type not in ("revolute", "continuous"):
                continue

            joint_rotation = transforms[:, :3, :3]
            world_axes.append(np.einsum("nij,j->ni", joint_rotation, joint.axis, optimize=True))
            joint_origins.append(transforms[:, :3, 3].copy())

            angle = angles[:, q_index]
            cosine = np.cos(angle)
            sine = np.sin(angle)
            one_minus_cosine = 1.0 - cosine
            x, y, z = joint.axis
            axis_rotations = np.empty((sample_count, 3, 3), dtype=float)
            axis_rotations[:, 0, 0] = one_minus_cosine * x * x + cosine
            axis_rotations[:, 0, 1] = one_minus_cosine * x * y - sine * z
            axis_rotations[:, 0, 2] = one_minus_cosine * x * z + sine * y
            axis_rotations[:, 1, 0] = one_minus_cosine * x * y + sine * z
            axis_rotations[:, 1, 1] = one_minus_cosine * y * y + cosine
            axis_rotations[:, 1, 2] = one_minus_cosine * y * z - sine * x
            axis_rotations[:, 2, 0] = one_minus_cosine * x * z - sine * y
            axis_rotations[:, 2, 1] = one_minus_cosine * y * z + sine * x
            axis_rotations[:, 2, 2] = one_minus_cosine * z * z + cosine
            transforms[:, :3, :3] = joint_rotation @ axis_rotations
            q_index += 1

        transforms = transforms @ self.tool_offset
        tool_positions = transforms[:, :3, 3]
        linear_velocities = np.zeros((sample_count, 3), dtype=float)
        for index, (axis, origin) in enumerate(zip(world_axes, joint_origins)):
            linear_velocities += np.cross(axis, tool_positions - origin) * velocities[:, index, None]
        return linear_velocities
