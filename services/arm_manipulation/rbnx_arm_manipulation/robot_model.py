"""Model-driven IK, sampled collision checks and joint-space RRT.

MuJoCo is used here as a kinematic/collision library, not a device driver.
The deployment supplies a local URDF or MJCF and the controlled joint order.
"""

import math
import time

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from .scene import path, pose


def load_model(workcell):
    """Pin the deployment model. Per-plan payloads only modify a copy."""
    config = workcell.config.get("robot_model")
    if not isinstance(config, dict) or config.get("collision_model_complete") is not True:
        raise ValueError("INVALID_MODEL: workcell.robot_model needs a complete collision model")
    kind = config.get("format")
    if kind not in ("urdf", "mjcf") or not config.get("path"):
        raise ValueError("INVALID_MODEL: robot_model requires format (urdf or mjcf) and path")
    if any(key in config for key in ("xml", "held_object", "attached_box_m", "spec")):
        raise ValueError("INVALID_MODEL: use a static model file; payloads belong to motion requests")
    filename = path(config["path"]).resolve()
    if not filename.is_file():
        raise ValueError(f"INVALID_MODEL: missing file {filename}")
    names = config.get("joint_names", workcell.ready_joint_names)
    if (not isinstance(names, list) or not names or not all(isinstance(n, str) and n for n in names)
            or len(set(names)) != len(names) or len(names) != len(workcell.ready_joints)
            or (workcell.ready_joint_names and set(names) != set(workcell.ready_joint_names))):
        raise ValueError("JOINT_SET_MISMATCH: robot_model needs unique controlled joint names")
    for key, expected in (("base_frame_id", workcell.frame),
                          ("controlled_frame_id", workcell.config.get("controlled_frame_id", "flange"))):
        if config.get(key, expected) != expected:
            raise ValueError(f"FRAME_MISMATCH: robot_model.{key} differs from workcell")
    spec = mujoco.MjSpec.from_file(str(filename))
    if kind == "urdf":
        if not config.get("tip_link") or spec.body(config["tip_link"]) is None:
            raise ValueError("INVALID_MODEL: missing URDF tip_link")
    elif not config.get("tool_site") or spec.site(config["tool_site"]) is None:
        raise ValueError("INVALID_MODEL: missing MJCF tool_site")
    return dict(config, spec=spec, joint_names=names)


class ModelPlanner:
    def __init__(self, description, workcell):
        self.description = description
        self.workcell = workcell
        spec = description["spec"].copy()
        if description.get("format") == "urdf":
            tip = spec.body(description["tip_link"])
            tip.add_site(
                name="planning_tcp", pos=description.get("tool_offset_m", [0, 0, 0])
            )
            self.site_name = "planning_tcp"
        else:
            self.site_name = description["tool_site"]
        if description.get("attached_box_m"):
            box = np.asarray(description["attached_box_m"], float)
            if box.shape != (3,) or not np.all(np.isfinite(box) & (box > 0) & (box <= 2)):
                raise ValueError("INVALID_PLAN: invalid attached object dimensions")
            site = spec.site(self.site_name)
            if not site or not description.get("payload_body"):
                raise ValueError("MISSING_CAPABILITY: payload_body is required for attached geometry")
            body = spec.body(description["payload_body"])
            if body is None or site.parent != body:
                raise ValueError("FRAME_MISMATCH: payload must be fixed to the TCP body")
            body.add_geom(name="attached_payload", type=mujoco.mjtGeom.mjGEOM_BOX,
                          size=box / 2, pos=description.get("payload_center_body_m", site.pos),
                          quat=site.quat, mass=0.)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.names = description["joint_names"]
        joints = [self.model.joint(name).id for name in self.names]
        self.qadr = self.model.jnt_qposadr[joints]
        self.dofs = self.model.jnt_dofadr[joints]
        self.limits = self.model.jnt_range[joints].copy()
        self.site = self.model.site(self.site_name).id
        self.offset = np.asarray(description.get("tool_offset_site_m", [0, 0, 0]))
        self.rotation = Rotation.from_quat(
            description.get("tool_from_site_xyzw", [0, 0, 0, 1])
        )
        self.robot_bodies = {self.model.jnt_bodyid[j] for j in joints}
        for body in range(1, self.model.nbody):
            if self.model.body_parentid[body] in self.robot_bodies:
                self.robot_bodies.add(body)
        self.allowed = {
            tuple(sorted((self.model.geom(a).id, self.model.geom(b).id)))
            for a, b in description.get("allowed_contacts", [])
        }
        self.fingers = {
            self.model.body(name).id for name in description.get("finger_bodies", [])
        }
        self.objects = {
            self.model.body(name).id for name in description.get("objects", [])
        }
        self.seed = np.asarray(description.get("qpos", self.model.qpos0), float)
        if self.seed.shape != (self.model.nq,) or not np.isfinite(self.seed).all():
            raise ValueError("INVALID_MODEL: invalid state vector")
        self.data.qpos[:] = self.seed
        self.step = float(workcell.config.get("joint_sampling_step", 0.035))
        self.velocities = np.asarray(
            description.get("velocity_limits", [1.0] * len(joints)), float
        )
        self.accelerations = np.asarray(
            description.get("acceleration_limits", [2.0] * len(joints)), float
        )
        if (
            self.velocities.shape != (len(joints),)
            or self.accelerations.shape != (len(joints),)
            or not 0.001 <= self.step <= 0.1
            or np.any(self.velocities <= 0)
            or np.any(self.accelerations <= 0)
            or not np.isfinite(self.velocities).all()
            or not np.isfinite(self.accelerations).all()
        ):
            raise ValueError("INVALID_MODEL: invalid sampling or motion limits")

    def fk(self, joints):
        self.data.qpos[:] = self.seed
        self.data.qpos[self.qadr] = joints
        mujoco.mj_forward(self.model, self.data)
        rotation = Rotation.from_matrix(self.data.site_xmat[self.site].reshape(3, 3))
        return pose(
            self.workcell.frame,
            (self.data.site_xpos[self.site] + rotation.apply(self.offset)).tolist(),
            (rotation * self.rotation).as_quat().tolist(),
        )

    def collision(self, joints):
        if np.any(joints < self.limits[:, 0]) or np.any(joints > self.limits[:, 1]):
            return "joint_limit"
        self.fk(joints)
        for contact in self.data.contact:
            if contact.dist >= -0.0005:
                continue
            a, b = int(contact.geom1), int(contact.geom2)
            bodies = {int(self.model.geom_bodyid[a]), int(self.model.geom_bodyid[b])}
            if not bodies & self.robot_bodies or tuple(sorted((a, b))) in self.allowed:
                continue
            if bodies & self.fingers and bodies & self.objects:
                continue
            return f"{self.model.geom(a).name}/{self.model.geom(b).name}"
        return ""

    def ik(self, value, seed):
        target = np.asarray(value["position_m"])
        rotation = Rotation.from_quat(value["quaternion_xyzw"]) * self.rotation.inv()
        target_site = target - rotation.apply(self.offset)
        jacp, jacr = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        for start in [seed, *self.description.get("ik_seeds_rad", [])]:
            joints = np.clip(start, self.limits[:, 0], self.limits[:, 1])
            for _ in range(250):
                actual = self.fk(joints)
                xyz = target_site - self.data.site_xpos[self.site]
                measured = Rotation.from_matrix(
                    self.data.site_xmat[self.site].reshape(3, 3)
                )
                rot = (rotation * measured.inv()).as_rotvec()
                if np.linalg.norm(xyz) < 0.0006 and np.linalg.norm(rot) < 0.012:
                    if not self.collision(joints):
                        return joints.copy()
                    break
                mujoco.mj_jacSite(self.model, self.data, jacp, jacr, self.site)
                jac = np.vstack((jacp[:, self.dofs], 0.10 * jacr[:, self.dofs]))
                update = np.linalg.solve(
                    jac.T @ jac + 0.00004 * np.eye(len(joints)),
                    jac.T @ np.r_[xyz, 0.10 * rot],
                )
                joints = np.clip(
                    joints + np.clip(update, -0.12, 0.12),
                    self.limits[:, 0],
                    self.limits[:, 1],
                )
        raise ValueError("PATH_UNREACHABLE: model IK has no collision-free solution")

    def edge(self, start, end):
        count = max(1, math.ceil(float(np.max(np.abs(end - start))) / self.step))
        return not any(
            self.collision(start + (end - start) * f)
            for f in np.linspace(0, 1, count + 1)
        )

    def joint_path(self, start, end):
        if self.collision(start) or self.collision(end):
            raise ValueError("COLLISION_RISK: start or target is in collision")
        if self.edge(start, end):
            return [end]
        if not self.workcell.config.get("rrt_enabled", True):
            raise ValueError("COLLISION_RISK: joint path intersects scene")
        rng = np.random.default_rng(23)
        nodes, parents = [start.copy()], [-1]
        deadline = time.monotonic() + self.workcell.config.get("planning_timeout_s", 3)
        for _ in range(1600):
            if time.monotonic() >= deadline:
                break
            sample = (
                end
                if rng.random() < 0.25
                else rng.uniform(self.limits[:, 0], self.limits[:, 1])
            )
            index = int(np.argmin([np.linalg.norm(node - sample) for node in nodes]))
            delta = sample - nodes[index]
            new = nodes[index] + delta * min(1, 0.18 / max(np.linalg.norm(delta), 1e-9))
            if not self.edge(nodes[index], new):
                continue
            nodes.append(new)
            parents.append(index)
            if self.edge(new, end):
                route = [end]
                cursor = len(nodes) - 1
                while cursor:
                    route.append(nodes[cursor])
                    cursor = parents[cursor]
                return list(reversed(route))
        raise ValueError(
            "COLLISION_RISK: no collision-free route found within planning budget"
        )

    def plan(self, start, segments):
        joints = np.asarray(start, float)
        route = [joints.copy()]
        for item in segments:
            self.workcell.validate_pose(item["pose"])
            if item["path"] == "free":
                target = self.ik(item["pose"], joints)
                route.extend(self.joint_path(joints, target))
                joints = target
            elif item["path"] == "linear":
                current = self.fk(joints)
                delta = np.asarray(item["pose"]["position_m"]) - current["position_m"]
                interpolate = Slerp(
                    [0, 1],
                    Rotation.from_quat(
                        [current["quaternion_xyzw"], item["pose"]["quaternion_xyzw"]]
                    ),
                )
                angle = (
                    Rotation.from_quat(current["quaternion_xyzw"]).inv()
                    * Rotation.from_quat(item["pose"]["quaternion_xyzw"])
                ).magnitude()
                count = max(
                    1, math.ceil(np.linalg.norm(delta) / 0.008), math.ceil(angle / 0.05)
                )
                for f in np.linspace(0, 1, count + 1)[1:]:
                    value = pose(
                        self.workcell.frame,
                        (np.asarray(current["position_m"]) + f * delta).tolist(),
                        interpolate(f).as_quat().tolist(),
                    )
                    target = self.ik(value, joints)
                    if not self.edge(joints, target):
                        raise ValueError(
                            "COLLISION_RISK: Cartesian segment intersects scene"
                        )
                    route.append(target)
                    joints = target
            else:
                raise ValueError("INVALID_PLAN: unsupported segment path")
        return route

    def trajectory(self, route, speed):
        # Stop-to-stop quintics: peak |v| = 1.875*d/T, |a| <= 5.774*d/T².
        points = []
        elapsed = 0.0
        previous = route[0]
        for index, target in enumerate(route):
            if index:
                delta = np.abs(target - previous)
                elapsed += max(
                    0.04,
                    float(np.max(1.875 * delta / (self.velocities * speed))),
                    float(
                        np.max(np.sqrt(5.774 * delta / (self.accelerations * speed)))
                    ),
                )
            points.append(
                {
                    "positions": np.asarray(target).tolist(),
                    "velocities": [0.0] * len(target),
                    "accelerations": [0.0] * len(target),
                    "time_from_start": {
                        "sec": int(elapsed),
                        "nanosec": int((elapsed % 1) * 1e9),
                    },
                }
            )
            previous = target
        return {"joint_names": self.names, "points": points}
