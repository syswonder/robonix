# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Iterable

import numpy as np

from ..errors import MotionError


@dataclass(frozen=True, init=False, repr=False)
class Pose:
    """Cartesian pose in metres/radians, stored internally as a unit quaternion.

    Preferred construction is ``Pose(x, y, z, roll, pitch, yaw)``. The legacy
    ``Pose(position, quaternion_xyzw)`` form remains supported.
    """

    x: float
    y: float
    z: float
    _quaternion_xyzw: tuple[float, float, float, float]

    def __init__(self, *args, **kwargs):
        if len(args) == 6 and not kwargs:
            x, y, z, roll, pitch, yaw = args
            position = (x, y, z)
            quaternion = rpy_to_quaternion(roll, pitch, yaw)
        elif len(args) == 2 and not kwargs:
            position, quaternion = args
        elif not args:
            if "position" in kwargs:
                position = kwargs.pop("position")
                if "quaternion_xyzw" in kwargs:
                    quaternion = kwargs.pop("quaternion_xyzw")
                elif "rpy" in kwargs:
                    quaternion = rpy_to_quaternion(*kwargs.pop("rpy"))
                else:
                    raise TypeError("Pose(position=...) also requires quaternion_xyzw=... or rpy=...")
                if kwargs:
                    raise TypeError(f"unexpected Pose arguments: {sorted(kwargs)}")
            elif "quaternion_xyzw" in kwargs:
                quaternion = kwargs.pop("quaternion_xyzw")
                try:
                    position = tuple(kwargs.pop(name) for name in ("x", "y", "z"))
                except KeyError as exc:
                    raise TypeError("quaternion_xyzw=... requires x=, y= and z=") from exc
                if kwargs:
                    raise TypeError(f"unexpected Pose arguments: {sorted(kwargs)}")
            else:
                try:
                    position = tuple(kwargs.pop(name) for name in ("x", "y", "z"))
                    rpy = tuple(kwargs.pop(name) for name in ("roll", "pitch", "yaw"))
                except KeyError as exc:
                    raise TypeError("Pose requires x, y, z, roll, pitch and yaw") from exc
                if kwargs:
                    raise TypeError(f"unexpected Pose arguments: {sorted(kwargs)}")
                quaternion = rpy_to_quaternion(*rpy)
        else:
            raise TypeError("use Pose(x, y, z, roll, pitch, yaw) or Pose(position, quaternion_xyzw)")

        position = np.asarray(position, dtype=float)
        quaternion = np.asarray(quaternion, dtype=float)
        if position.shape != (3,) or not np.all(np.isfinite(position)):
            raise MotionError("pose position must contain three finite values")
        if quaternion.shape != (4,) or not np.all(np.isfinite(quaternion)):
            raise MotionError("pose quaternion must contain four finite values")
        norm = float(np.linalg.norm(quaternion))
        if norm < 1e-12:
            raise MotionError("pose quaternion must be nonzero")
        quaternion /= norm
        object.__setattr__(self, "x", float(position[0]))
        object.__setattr__(self, "y", float(position[1]))
        object.__setattr__(self, "z", float(position[2]))
        object.__setattr__(self, "_quaternion_xyzw", tuple(float(value) for value in quaternion))

    @property
    def position(self) -> tuple[float, float, float]:
        return self.x, self.y, self.z

    @property
    def quaternion_xyzw(self) -> tuple[float, float, float, float]:
        return self._quaternion_xyzw

    @property
    def rpy(self) -> tuple[float, float, float]:
        return quaternion_to_rpy(self._quaternion_xyzw)

    @property
    def roll(self) -> float:
        return self.rpy[0]

    @property
    def pitch(self) -> float:
        return self.rpy[1]

    @property
    def yaw(self) -> float:
        return self.rpy[2]

    def as_dict(self) -> dict[str, float]:
        return {"x": self.x, "y": self.y, "z": self.z,
                "roll": self.roll, "pitch": self.pitch, "yaw": self.yaw}

    def copy(self) -> "Pose":
        return Pose.from_quaternion(self.position, self.quaternion_xyzw)

    def __repr__(self) -> str:
        return (f"Pose(x={self.x:.6f}, y={self.y:.6f}, z={self.z:.6f}, "
                f"roll={self.roll:.6f}, pitch={self.pitch:.6f}, yaw={self.yaw:.6f})")

    def as_matrix(self) -> np.ndarray:
        return pose_to_matrix(self)

    @classmethod
    def from_matrix(cls, transform) -> "Pose":
        matrix = validate_transform(transform)
        return cls.from_quaternion(matrix[:3, 3], matrix_to_quaternion(matrix[:3, :3]))

    @classmethod
    def from_rpy(cls, x, y, z, roll, pitch, yaw) -> "Pose":
        return cls(x, y, z, roll, pitch, yaw)

    @classmethod
    def from_quaternion(cls, position, quaternion_xyzw) -> "Pose":
        return cls(position, quaternion_xyzw)


def validate_transform(transform) -> np.ndarray:
    matrix = np.asarray(transform, dtype=float)
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        raise MotionError("pose must be a finite 4x4 homogeneous transform")
    if not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-7):
        raise MotionError("pose last row must be [0, 0, 0, 1]")
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=2e-3) or np.linalg.det(rotation) < 0.99:
        raise MotionError("pose rotation matrix must be orthonormal and right-handed")
    return matrix.copy()


def pose_to_matrix(pose) -> np.ndarray:
    if isinstance(pose, Pose):
        position = np.asarray(pose.position, dtype=float)
        quaternion = np.asarray(pose.quaternion_xyzw, dtype=float)
        if position.shape != (3,) or quaternion.shape != (4,) or not np.all(np.isfinite(position)) or not np.all(np.isfinite(quaternion)):
            raise MotionError("pose position/quaternion dimensions are invalid")
        norm = np.linalg.norm(quaternion)
        if norm < 1e-12:
            raise MotionError("pose quaternion must be nonzero")
        result = np.eye(4)
        result[:3, :3] = quaternion_to_matrix(quaternion / norm)
        result[:3, 3] = position
        return result
    if isinstance(pose, Mapping):
        fields = {"x", "y", "z", "roll", "pitch", "yaw"}
        if set(pose) != fields:
            raise MotionError("pose mapping must contain exactly x, y, z, roll, pitch and yaw")
        return Pose(**pose).as_matrix()
    values = np.asarray(pose, dtype=float)
    if values.shape == (6,):
        return Pose.from_rpy(*values).as_matrix()
    return validate_transform(pose)


def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert fixed-axis XYZ roll/pitch/yaw (Rz(yaw) Ry(pitch) Rx(roll)) to xyzw."""
    values = np.asarray([roll, pitch, yaw], dtype=float)
    if not np.all(np.isfinite(values)):
        raise MotionError("roll, pitch and yaw must be finite radians")
    roll, pitch, yaw = (float(value) for value in values)
    cr, sr = np.cos(roll * 0.5), np.sin(roll * 0.5)
    cp, sp = np.cos(pitch * 0.5), np.sin(pitch * 0.5)
    cy, sy = np.cos(yaw * 0.5), np.sin(yaw * 0.5)
    return np.asarray([
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ], dtype=float)


def quaternion_to_rpy(quaternion_xyzw: Iterable[float]) -> tuple[float, float, float]:
    x, y, z, w = np.asarray(quaternion_xyzw, dtype=float)
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sin_pitch = float(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    pitch = np.arcsin(sin_pitch)
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return float(roll), float(pitch), float(yaw)


def quaternion_to_matrix(quaternion_xyzw: Iterable[float]) -> np.ndarray:
    x, y, z, w = np.asarray(quaternion_xyzw, dtype=float)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ])


def matrix_to_quaternion(rotation: np.ndarray) -> np.ndarray:
    r = np.asarray(rotation, dtype=float)
    trace = float(np.trace(r))
    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        q = np.array([(r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s,
                      (r[1, 0] - r[0, 1]) / s, 0.25 * s])
    else:
        i = int(np.argmax(np.diag(r)))
        if i == 0:
            s = np.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) * 2.0
            q = np.array([0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s, (r[2, 1] - r[1, 2]) / s])
        elif i == 1:
            s = np.sqrt(max(0.0, 1.0 + r[1, 1] - r[0, 0] - r[2, 2])) * 2.0
            q = np.array([(r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s, (r[0, 2] - r[2, 0]) / s])
        else:
            s = np.sqrt(max(0.0, 1.0 + r[2, 2] - r[0, 0] - r[1, 1])) * 2.0
            q = np.array([(r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s, (r[1, 0] - r[0, 1]) / s])
    norm = np.linalg.norm(q)
    return q / norm if norm > 1e-12 else np.array([0.0, 0.0, 0.0, 1.0])


def rotation_vector(rotation: np.ndarray) -> np.ndarray:
    """Return the axis-angle logarithm for a 3x3 rotation matrix."""
    r = np.asarray(rotation, dtype=float)
    cosine = float(np.clip((np.trace(r) - 1.0) * 0.5, -1.0, 1.0))
    angle = float(np.arccos(cosine))
    vee = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    if angle < 1e-8:
        return 0.5 * vee
    if np.pi - angle < 1e-5:
        quaternion = matrix_to_quaternion(r)
        vector = quaternion[:3]
        norm = np.linalg.norm(vector)
        if norm < 1e-10:
            return np.zeros(3)
        return vector / norm * angle
    return vee * (angle / (2.0 * np.sin(angle)))


def slerp(q0, q1, u: float) -> np.ndarray:
    a = np.asarray(q0, dtype=float)
    b = np.asarray(q1, dtype=float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    dot = float(np.dot(a, b))
    if dot < 0.0:
        b = -b
        dot = -dot
    dot = float(np.clip(dot, -1.0, 1.0))
    if dot > 0.9995:
        value = a + float(u) * (b - a)
        return value / np.linalg.norm(value)
    theta = float(np.arccos(dot))
    return (np.sin((1.0 - u) * theta) * a + np.sin(u * theta) * b) / np.sin(theta)


def interpolate_pose(start: np.ndarray, goal: np.ndarray, u: float) -> np.ndarray:
    p0 = Pose.from_matrix(start)
    p1 = Pose.from_matrix(goal)
    result = np.eye(4)
    result[:3, 3] = (1.0 - u) * np.asarray(p0.position) + u * np.asarray(p1.position)
    result[:3, :3] = quaternion_to_matrix(slerp(p0.quaternion_xyzw, p1.quaternion_xyzw, u))
    return result
