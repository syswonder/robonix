"""Deployment assets, with a reader for the existing tabletop calibration."""

import hashlib
import json
import math
import os
from copy import copy, deepcopy
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import finite_vector
from .wire import load_yaml
from .rgbd import camera_matrix, rigid_transform


def path(name):
    value = Path(name)
    if value.is_absolute():
        return value
    explicit = os.environ.get("ROBONIX_PICK_CONFIG_ROOT")
    if explicit:
        return Path(explicit) / value
    # Soma starts on-demand skills from the package directory. Its deployment
    # log directory still identifies the owning manifest; never use package CWD
    # as an implicit source of another robot's calibration.
    for variable in ("SCRIBE_LOG_DIR", "RBNX_INVOCATION_CWD"):
        location = os.environ.get(variable)
        if location:
            location = Path(location).resolve()
            for candidate in (location, *location.parents):
                if (candidate / "robonix_manifest.yaml").is_file():
                    return candidate / value
    raise ValueError(
        "INVALID_CONFIG: set ROBONIX_PICK_CONFIG_ROOT to the deployment directory"
    )


def pose(frame, position, quaternion):
    return {
        "frame_id": frame,
        "position_m": list(position),
        "quaternion_xyzw": list(quaternion),
    }


def read_pose(value, frame):
    if value["frame_id"] != frame:
        raise ValueError(f"Expected pose in frame {frame}")
    xyz = finite_vector(value["position_m"], 3, "position_m")
    quat = finite_vector(value["quaternion_xyzw"], 4, "quaternion_xyzw")
    if abs(np.linalg.norm(quat) - 1) > 0.001:
        raise ValueError("quaternion_xyzw must have unit norm")
    return pose(frame, xyz.tolist(), quat.tolist())


def pose_at(value, *, xy=None, z=None):
    x, y, previous_z = value["position_m"]
    return pose(
        value["frame_id"],
        [*(xy if xy is not None else (x, y)), previous_z if z is None else z],
        value["quaternion_xyzw"],
    )


def near(left, right, distance, angle):
    offset = np.linalg.norm(np.asarray(left["position_m"]) - right["position_m"])
    relative = Rotation.from_quat(left["quaternion_xyzw"]).inv() * Rotation.from_quat(
        right["quaternion_xyzw"]
    )
    return offset <= distance and math.degrees(relative.magnitude()) <= angle


def downward(value, tolerance):
    z_axis = Rotation.from_quat(value["quaternion_xyzw"]).apply([0, 0, 1])
    return -z_axis[2] >= math.cos(math.radians(tolerance))


def bounded(number, lower, upper, field):
    if (
        isinstance(number, bool)
        or not isinstance(number, (float, int))
        or not lower <= number <= upper
    ):
        raise ValueError(f"{field} must be in [{lower}, {upper}]")
    return number


class Workcell:
    def __init__(self, config):
        self.config = load_yaml(path(config["workcell_path"]))
        digest = hashlib.sha256(path(config["workcell_path"]).read_bytes())
        for name in ("ready_pose_path", "place_locations_path"):
            digest.update(path(self.config[name]).read_bytes())
        # Pin the calibration set for the lifetime of this deployment.
        files = [self.config["calibration_path"]] if "calibration_path" in self.config else []
        files.extend(self.config.get("calibrations", {}).values())
        self.calibration_files = {name: path(name).read_bytes() for name in sorted(set(files))}
        for data in self.calibration_files.values():
            digest.update(hashlib.sha256(data).digest())
        self.revision = digest.hexdigest()
        self.frame = self.config["frame_id"]
        self._load_calibration(self.config["calibration_path"])
        ready = json.loads(path(self.config["ready_pose_path"]).read_text())
        if not isinstance(ready, dict):
            raise ValueError("INVALID_CONFIG: ready_pose_path must contain a joint target")
        self.ready_joint_names = ready.get("joint_names")
        self.ready_joints = self._taught_joints("ready", ready)
        self.destinations = json.loads(
            path(self.config["place_locations_path"]).read_text()
        )
        workspace = self.config["workspace_m"]
        self.lower = finite_vector(workspace["min"], 3, "workspace min")
        self.upper = finite_vector(workspace["max"], 3, "workspace max")
        if np.any(self.lower >= self.upper):
            raise ValueError("Invalid workspace bounds")
        named = self.config["named_poses"]
        if not isinstance(named, dict):
            raise ValueError("INVALID_CONFIG: named_poses must be a mapping")
        for name, entry in named.items():
            if entry != "ready":
                self._taught_joints(name, entry, len(self.ready_joints))
        self.max_speed = bounded(
            self.config["maximum_speed_scale"], 0.01, 1, "maximum_speed_scale"
        )
        self.timeout = bounded(
            self.config["motion_timeout_s"], 1, 300, "motion_timeout_s"
        )
        self.distance = bounded(
            self.config["position_tolerance_m"], 0.0001, 0.008, "position tolerance"
        )
        self.angle = bounded(
            self.config["orientation_tolerance_deg"], 0.1, 8, "orientation tolerance"
        )

    def _load_calibration(self, filename):
        calibration_bytes = self.calibration_files[filename]
        self.calibration = json.loads(calibration_bytes)
        self.calibration_id = hashlib.sha256(calibration_bytes).hexdigest()
        cal = self.calibration
        frame_matches = (
            cal["frame_id"] == self.frame
            if "frame_id" in cal
            else cal.get("frames") == {"user": 0, "tool": 0} and self.frame == "base"
        )
        if cal.get("accepted") is not True or not frame_matches:
            raise ValueError("Expected an accepted calibration in the configured frame")
        self.depth_calibrated = cal.get("format") == "rgbd-extrinsics-v1"
        if self.depth_calibrated:
            if cal.get("camera_mount") not in ("fixed", "wrist") or cal["units"] != {
                "robot": "m",
                "pixel": "px",
            }:
                raise ValueError(
                    "RGB-D requires fixed or wrist camera extrinsics in meters"
                )
            camera_matrix(cal["intrinsics"])
            rigid_transform(
                cal["T_base_camera"]
                if cal["camera_mount"] == "fixed"
                else cal["T_tool_camera"]
            )
            self.grasp_z = None
            self.maximum_error = bounded(
                cal["maximum_error_m"], 0, 0.05, "maximum_error_m"
            )
            self.reference_yaw = bounded(
                self.config.get("reference_yaw_deg", 0), -360, 360, "reference yaw"
            )
        else:
            if cal["units"]["robot"] != "mm" or cal["units"]["pixel"] != "px":
                raise ValueError("This calibration reader expects mm and px")
            self.grasp_z = bounded(cal["z_mm"], -2000, 2000, "z_mm") / 1000
            self.maximum_error = (
                bounded(cal["max_error_mm"], 0, 1000, "max_error_mm") / 1000
            )
            self.reference_yaw = float(
                finite_vector(
                    cal["orientation_rxryrz_deg"], 3, "calibration orientation"
                )[2]
            )

    def calibrated(self, profile):
        result = copy(self)
        key = profile.get("calibration", "default")
        filename = self.config.get("calibrations", {}).get(key)
        if filename:
            result._load_calibration(filename)
        elif key != "default":
            raise ValueError(f"INVALID_CONFIG: unknown calibration {key}")
        return result

    def validate_pose(self, value):
        value = read_pose(value, self.frame)
        xyz = np.asarray(value["position_m"])
        if np.any(xyz < self.lower) or np.any(xyz > self.upper):
            raise ValueError(f"Pose outside the configured workspace: {xyz.tolist()} m")
        return value

    @staticmethod
    def _taught_joints(name, entry, count=None):
        if not isinstance(entry, dict):
            raise ValueError(f"INVALID_CONFIG: {name} requires a joint target")
        if "motion_mode" in entry:
            raise ValueError(f"INVALID_CONFIG: remove {name}.motion_mode; joint targets are mandatory")
        joints = entry.get("joints_rad")
        if not isinstance(joints, list) or not joints:
            raise ValueError(f"INVALID_CONFIG: {name} requires nonempty joints_rad")
        values = finite_vector(joints, count or len(joints), f"INVALID_CONFIG: {name}.joints_rad")
        names = entry.get("joint_names")
        if names is not None and (
            not isinstance(names, list) or len(names) != len(joints)
            or not all(isinstance(n, str) and n.strip() for n in names)
            or len(set(names)) != len(names)
        ):
            raise ValueError(f"INVALID_CONFIG: {name} requires one unique name per joint")
        return values.tolist()

    def named_joints(self, name):
        if name not in self.config["named_poses"]:
            raise ValueError(f"Unknown named position: {name}")
        entry = self.config["named_poses"][name]
        return self.ready_joints if entry == "ready" else entry["joints_rad"]
