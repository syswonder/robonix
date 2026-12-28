# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import math
import os
import re
import struct
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..errors import ConfigurationError
from .urdf_model import _origin_transform, _vec


@dataclass(frozen=True)
class LocalBox:
    center: np.ndarray
    rotation: np.ndarray
    half_extents: np.ndarray


@dataclass(frozen=True)
class CollisionBody:
    link: str
    name: str
    origin: np.ndarray
    boxes: tuple[LocalBox, ...]


@dataclass(frozen=True)
class CollisionHit:
    link_a: str
    body_a: str
    box_a_index: int
    link_b: str
    body_b: str
    box_b_index: int
    distance_m: float
    required_distance_m: float
    envelope_overlap: bool
    penetration_m: float


def _read_stl(path: Path, scale: np.ndarray) -> np.ndarray:
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack_from("<I", data, 80)[0]
        if len(data) == 84 + 50 * count:
            dtype = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
            triangles = np.frombuffer(data, dtype=dtype, count=count, offset=84)["vertices"].astype(float)
            return triangles * scale[None, None, :]
    try:
        vertices = [
            [float(value) for value in line.split()[1:4]]
            for line in data.decode("ascii").splitlines()
            if line.strip().lower().startswith("vertex ")
        ]
    except (UnicodeDecodeError, ValueError) as exc:
        raise ConfigurationError(f"unsupported or corrupt collision mesh: {path}") from exc
    if not vertices or len(vertices) % 3:
        raise ConfigurationError(f"invalid ASCII STL collision mesh: {path}")
    return np.asarray(vertices, dtype=float).reshape(-1, 3, 3) * scale[None, None, :]


def _mesh_boxes(triangles: np.ndarray, maximum_segment_length: float) -> tuple[LocalBox, ...]:
    """Build tight oriented boxes around 3-D cells of an URDF collision mesh."""
    vertices = triangles.reshape(-1, 3)
    center = vertices.mean(axis=0)
    _, _, vectors = np.linalg.svd(vertices - center, full_matrices=False)
    rotation = vectors.T
    projected = (vertices - center) @ rotation
    minimum = projected.min(axis=0)
    triangle_projection = ((triangles - center) @ rotation).mean(axis=1)
    bins = np.floor((triangle_projection - minimum) / maximum_segment_length).astype(int)
    _, group_ids = np.unique(bins, axis=0, return_inverse=True)
    boxes = []
    for group_id in range(int(group_ids.max()) + 1):
        points = triangles[group_ids == group_id].reshape(-1, 3)
        point_projection = (points - center) @ rotation
        low = point_projection.min(axis=0)
        high = point_projection.max(axis=0)
        boxes.append(LocalBox(
            center + rotation @ ((low + high) * 0.5),
            rotation,
            (high - low) * 0.5,
        ))
    if not boxes:
        raise ConfigurationError("URDF collision mesh contains no triangles")
    return tuple(boxes)


def _obb_separation_gaps(centers_a, rotations_a, halves_a, centers_b, rotations_b, halves_b):
    """Vectorized SAT gaps for corresponding OBB pairs."""
    axes_a = np.swapaxes(rotations_a, 1, 2)
    axes_b = np.swapaxes(rotations_b, 1, 2)
    cross_axes = np.cross(axes_a[:, :, None, :], axes_b[:, None, :, :]).reshape(-1, 9, 3)
    axes = np.concatenate((axes_a, axes_b, cross_axes), axis=1)
    magnitudes = np.linalg.norm(axes, axis=2)
    valid = magnitudes > 1e-10
    units = np.divide(
        axes,
        magnitudes[:, :, None],
        out=np.zeros_like(axes),
        where=valid[:, :, None],
    )

    local_axes_a = np.einsum("pij,pki->pkj", rotations_a, units, optimize=True)
    local_axes_b = np.einsum("pij,pki->pkj", rotations_b, units, optimize=True)
    radius_a = np.sum(halves_a[:, None, :] * np.abs(local_axes_a), axis=2)
    radius_b = np.sum(halves_b[:, None, :] * np.abs(local_axes_b), axis=2)
    offset = centers_b - centers_a
    projected_offset = np.abs(np.einsum("pi,pki->pk", offset, units, optimize=True))
    gaps = projected_offset - radius_a - radius_b
    gaps[~valid] = -np.inf
    return np.max(gaps, axis=1)


class SelfCollisionChecker:
    """Conservative self-collision checking using boxes derived from URDF colliders."""

    def __init__(self, kinematics, config):
        self.kinematics = kinematics
        self.enabled = config["enabled"]
        self.sample_step_rad = float(config["sample_step_rad"])
        self.box_segment_length_m = float(config["mesh_box_segment_length_m"])
        self.margin_m = float(config["margin_m"])
        if not self.enabled:
            self.bodies = ()
            self._local_box_arrays = {}
            self._link_depth = {}
            self._body_pairs = []
            return
        self.bodies = self._load_bodies()
        if not self.bodies:
            raise ConfigurationError("self-collision is enabled but the URDF has no collision geometry")

        # The mesh decomposition stays fixed in each collision body's local frame.
        # Cache the NumPy representation so every sampled trajectory state does not
        # rebuild more than three thousand arrays from LocalBox objects.
        self._local_box_arrays = {}
        for body in self.bodies:
            centers = np.stack([box.center for box in body.boxes])
            rotations = np.stack([box.rotation for box in body.boxes])
            half_extents = np.stack([box.half_extents for box in body.boxes])
            for array in (centers, rotations, half_extents):
                array.setflags(write=False)
            self._local_box_arrays[id(body)] = (centers, rotations, half_extents)

        link_order = [kinematics.base_link]
        link_order.extend(joint.child for joint in kinematics.chain)
        self._link_depth = {link: index for index, link in enumerate(link_order)}
        self._body_pairs = []
        for index, body_a in enumerate(self.bodies):
            for body_b in self.bodies[index + 1:]:
                if body_a.link == body_b.link:
                    continue
                depth_a = self._link_depth.get(body_a.link)
                depth_b = self._link_depth.get(body_b.link)
                if depth_a is None or depth_b is None:
                    raise ConfigurationError(f"collision body link is outside the configured chain: {body_a.link}, {body_b.link}")
                if abs(depth_a - depth_b) <= 1:
                    continue  # Adjacent links naturally touch at the joint.
                self._body_pairs.append((body_a, body_b))

    def _load_bodies(self):
        try:
            root = ET.parse(self.kinematics.path).getroot()
        except (ET.ParseError, OSError) as exc:
            raise ConfigurationError(f"cannot load URDF collision geometry: {exc}") from exc
        bodies = []
        for link_node in root.findall("link"):
            link_name = link_node.get("name", "")
            for collision_index, collision in enumerate(link_node.findall("collision")):
                name = collision.get("name") or f"{link_name}_collision_{collision_index + 1}"
                origin = collision.find("origin")
                xyz = _vec(origin.get("xyz") if origin is not None else None, [0.0, 0.0, 0.0])
                rpy = _vec(origin.get("rpy") if origin is not None else None, [0.0, 0.0, 0.0])
                geometry = collision.find("geometry")
                if geometry is None or len(geometry) != 1:
                    raise ConfigurationError(f"URDF collision {name} must contain exactly one geometry")
                shape = geometry[0]
                if shape.tag == "mesh":
                    filename = shape.get("filename")
                    if not filename:
                        raise ConfigurationError(f"URDF collision mesh {name} has no filename")
                    filename = re.sub(r"^package://[^/]+/", "", filename)
                    filename = filename.removeprefix("file://")
                    mesh_path = Path(filename)
                    if not mesh_path.is_absolute():
                        source_path = self.kinematics.path.parent / mesh_path
                        asset_dir = os.environ.get("ARM7AIX_ASSET_DIR")
                        if not source_path.exists() and asset_dir:
                            # Meshes are fetched from Robonix Hub into rbnx-build/assets;
                            # the lightweight URDF stays beside models/ and is not rewritten.
                            mesh_path = Path(asset_dir) / mesh_path
                        else:
                            mesh_path = source_path
                    scale = _vec(shape.get("scale"), [1.0, 1.0, 1.0])
                    if np.any(scale <= 0.0):
                        raise ConfigurationError(f"URDF collision mesh {name} scale must be positive")
                    triangles = _read_stl(mesh_path, scale)
                    boxes = _mesh_boxes(triangles, self.box_segment_length_m)
                elif shape.tag == "box":
                    size = _vec(shape.get("size"), [0.0, 0.0, 0.0])
                    if np.any(size <= 0.0):
                        raise ConfigurationError(f"URDF collision box {name} size must be positive")
                    boxes = (LocalBox(np.zeros(3), np.eye(3), size * 0.5),)
                elif shape.tag == "sphere":
                    radius = float(shape.get("radius", "nan"))
                    if not math.isfinite(radius) or radius <= 0.0:
                        raise ConfigurationError(f"URDF collision sphere {name} radius must be positive")
                    boxes = (LocalBox(np.zeros(3), np.eye(3), np.full(3, radius)),)
                elif shape.tag == "cylinder":
                    radius = float(shape.get("radius", "nan"))
                    length = float(shape.get("length", "nan"))
                    if not math.isfinite(radius) or radius <= 0.0 or not math.isfinite(length) or length <= 0.0:
                        raise ConfigurationError(f"URDF collision cylinder {name} radius and length must be positive")
                    boxes = (LocalBox(np.zeros(3), np.eye(3), np.asarray([radius, radius, length * 0.5])),)
                else:
                    raise ConfigurationError(f"unsupported URDF collision geometry <{shape.tag}> on {name}")
                bodies.append(CollisionBody(link_name, name, _origin_transform(xyz, rpy), boxes))
        return tuple(bodies)

    def check(self, q):
        if not self.enabled:
            return None
        link_transforms = self.kinematics.link_transforms(q)
        world_boxes = {}
        for body in self.bodies:
            transform = link_transforms[body.link] @ body.origin
            rotation, translation = transform[:3, :3], transform[:3, 3]
            local_centers, local_rotations, half_extents = self._local_box_arrays[id(body)]
            centers = local_centers @ rotation.T + translation
            rotations = np.einsum("ij,njk->nik", rotation, local_rotations, optimize=True)
            bounds = np.einsum("nij,nj->ni", np.abs(rotations), half_extents)
            body_min = np.min(centers - bounds, axis=0)
            body_max = np.max(centers + bounds, axis=0)
            world_boxes[id(body)] = (centers, rotations, half_extents, bounds, body_min, body_max)

        for body_a, body_b in self._body_pairs:
            centers_a, rotations_a, halves_a, bounds_a, body_min_a, body_max_a = world_boxes[id(body_a)]
            centers_b, rotations_b, halves_b, bounds_b, body_min_b, body_max_b = world_boxes[id(body_b)]
            if np.any(body_max_a + self.margin_m < body_min_b) or np.any(body_max_b + self.margin_m < body_min_a):
                continue
            a_min = centers_a - bounds_a - self.margin_m
            a_max = centers_a + bounds_a + self.margin_m
            b_min = centers_b - bounds_b
            b_max = centers_b + bounds_b
            overlaps = np.all(
                (a_max[:, None, :] >= b_min[None, :, :])
                & (b_max[None, :, :] >= a_min[:, None, :]),
                axis=2,
            )
            candidates = np.argwhere(overlaps)
            if candidates.size == 0:
                continue
            index_a = candidates[:, 0]
            index_b = candidates[:, 1]
            gaps = _obb_separation_gaps(
                centers_a[index_a], rotations_a[index_a], halves_a[index_a],
                centers_b[index_b], rotations_b[index_b], halves_b[index_b],
            )
            hits = np.flatnonzero(gaps <= self.margin_m)
            if hits.size:
                hit_index = int(hits[0])
                box_a_index = int(index_a[hit_index])
                box_b_index = int(index_b[hit_index])
                gap = float(gaps[hit_index])
                overlap = gap <= 0.0
                return CollisionHit(
                    body_a.link,
                    body_a.name,
                    box_a_index,
                    body_b.link,
                    body_b.name,
                    box_b_index,
                    max(0.0, gap),
                    self.margin_m,
                    overlap,
                    max(0.0, -gap),
                )
        return None
