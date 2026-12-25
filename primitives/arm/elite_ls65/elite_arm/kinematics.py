# SPDX-License-Identifier: Apache-2.0
"""Pose helpers: Elite TCP uses position + rotation vector (axis-angle)."""

from __future__ import annotations

import math


def vector(values, size, label):
    if not isinstance(values, (list, tuple)) or len(values) != size:
        raise ValueError(f"{label} must be a length-{size} list")
    out = []
    for i, v in enumerate(values):
        if not isinstance(v, (int, float)) or not math.isfinite(float(v)):
            raise ValueError(f"{label}[{i}] must be a finite number")
        out.append(float(v))
    return tuple(out)


def rotvec_to_quaternion(rx: float, ry: float, rz: float) -> tuple[float, float, float, float]:
    angle = math.sqrt(rx * rx + ry * ry + rz * rz)
    if angle < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    half = angle * 0.5
    s = math.sin(half) / angle
    return (rx * s, ry * s, rz * s, math.cos(half))


def quaternion_to_rotvec(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return (0.0, 0.0, 0.0)
    x, y, z, w = x / n, y / n, z / n, w / n
    if w < 0:
        x, y, z, w = -x, -y, -z, -w
    angle = 2.0 * math.acos(max(-1.0, min(1.0, w)))
    s = math.sin(angle * 0.5)
    if abs(s) < 1e-12:
        return (0.0, 0.0, 0.0)
    axis_scale = angle / (2.0 * s)
    return (x * axis_scale, y * axis_scale, z * axis_scale)


def pose_msg_to_tcp(position, orientation) -> tuple[float, ...]:
    rx, ry, rz = quaternion_to_rotvec(
        float(orientation.x),
        float(orientation.y),
        float(orientation.z),
        float(orientation.w),
    )
    return (
        float(position.x),
        float(position.y),
        float(position.z),
        rx,
        ry,
        rz,
    )


def tcp_to_pose_components(tcp: tuple[float, ...]):
  # returns ((x,y,z), (qx,qy,qz,qw))
    qx, qy, qz, qw = rotvec_to_quaternion(tcp[3], tcp[4], tcp[5])
    return (tcp[0], tcp[1], tcp[2]), (qx, qy, qz, qw)


def pick_pose_to_tcp(pose: dict) -> list[float]:
    pos = vector(pose["position_m"], 3, "position_m")
    quat = vector(pose["quaternion_xyzw"], 4, "quaternion_xyzw")
    norm = math.sqrt(sum(v * v for v in quat))
    if norm < 1e-9:
        raise ValueError("quaternion_xyzw must be non-zero")
    q = tuple(v / norm for v in quat)
    rx, ry, rz = quaternion_to_rotvec(q[0], q[1], q[2], q[3])
    return [pos[0], pos[1], pos[2], rx, ry, rz]
