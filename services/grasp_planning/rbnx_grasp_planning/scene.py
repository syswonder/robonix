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
        self.destinations = json.loads(
            path(self.config["place_locations_path"]).read_text()
        )
        workspace = self.config["workspace_m"]
        self.lower = finite_vector(workspace["min"], 3, "workspace min")
        self.upper = finite_vector(workspace["max"], 3, "workspace max")
        if np.any(self.lower >= self.upper):
            raise ValueError("Invalid workspace bounds")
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

    def release_pose(self, name, current):
        if name not in self.destinations:
            raise ValueError(
                f"Unknown drop-off {name!r}. Configured names: {', '.join(self.destinations)}"
            )
        target = self.destinations[name]
        if "pose" in target:
            return self.validate_pose(target["pose"])
        if self.grasp_z is None:
            raise ValueError(
                "INVALID_CONFIG: depth grasp destinations need an explicit base-frame pose"
            )
        xy = finite_vector(target["xy_mm"], 2, "location xy") / 1000
        offset = (
            bounded(target["release_height_mm"], 0, 450, "release_height_mm") / 1000
        )
        return self.validate_pose(
            pose_at(current, xy=xy.tolist(), z=self.grasp_z + offset)
        )


class Profiles:
    def __init__(self, config, workcell):
        self.profiles = load_yaml(path(config["profiles_path"]))["profiles"]
        self.default = config["default_profile_id"]
        self.workcell = workcell
        self.get("")

    def get(self, profile_id):
        key = profile_id or self.default
        if key not in self.profiles:
            raise ValueError(f"Unknown grasp profile: {key}")
        profile = normalize_profile(self.profiles[key])
        workcell = self.workcell.calibrated(profile)
        if profile["jaw_alignment_confirmed"] is not True:
            raise ValueError(
                "Grasp requires a supported strategy and verified tool closing axis"
            )
        depth = profile["localization"] == "rgbd"
        if depth != workcell.depth_calibrated:
            raise ValueError(
                "CALIBRATION_MISMATCH: profile and calibration geometry differ"
            )
        for name, lower, upper in (
            ("approach_height_m", 0.02, 0.45),
            ("speed_scale", 0.01, self.workcell.max_speed),
            ("vertical_speed_scale", 0.01, self.workcell.max_speed),
            ("vertical_tolerance_deg", 0.1, 8),
            ("maximum_calibration_error_m", 0.0001, 0.05),
            ("observation_validity_s", 1, 180),
            ("gripper_timeout_s", 0.3, 30),
            ("jaw_axis_offset_deg", -360, 360),
        ):
            bounded(profile[name], lower, upper, name)
        if depth:
            for name, lower, upper in (
                ("retreat_distance_m", 0.02, 0.45),
                ("grasp_inset_m", 0, 0.05),
                ("maximum_surface_tilt_deg", 0, 70),
                ("maximum_object_span_m", 0.003, 0.5),
                ("minimum_depth_points", 12, 2000),
                ("plane_tolerance_m", 0.0001, 0.01),
                ("minimum_valid_depth_fraction", 0.5, 1),
                ("minimum_plane_inlier_fraction", 0.5, 1),
                ("placement_approach_m", 0.02, 0.45),
                ("clearance_height_m", self.workcell.lower[2], self.workcell.upper[2]),
            ):
                bounded(profile[name], lower, upper, name)
            near_z, far_z = finite_vector(profile["depth_range_m"], 2, "depth range")
            if not 0 < near_z < far_z <= 20:
                raise ValueError("Invalid depth range in meters")
        if workcell.maximum_error > profile["maximum_calibration_error_m"]:
            raise ValueError("Calibration error exceeds the grasp profile limit")
        return key, profile

    def hover_z(self, profile):
        if profile["localization"] == "rgbd":
            return profile["clearance_height_m"]
        return self.workcell.calibrated(profile).grasp_z + profile["approach_height_m"]


def normalize_profile(raw):
    """Migrate v1 defaults, then validate orthogonal v2 policy dimensions."""
    from .contracts import unit_vector

    p = deepcopy(raw)
    for field, old in (("tool_axis_offset_deg", "jaw_axis_offset_deg"),
                       ("tool_alignment_confirmed", "jaw_alignment_confirmed"),
                       ("tool_timeout_s", "gripper_timeout_s")):
        if field in p and old in p and (type(p[field]) is not type(p[old]) or p[field] != p[old]):
            raise ValueError(f"INVALID_CONFIG: conflicting {field} and {old}")
        if field in p:
            p[old] = p[field]
    strategy = p.get("strategy", "planar_top")
    if strategy not in (
        "planar_top",
        "depth_geometry",
        "side_approach",
        "hand_envelop",
    ):
        raise ValueError("INVALID_CONFIG: unknown planning strategy")
    p.setdefault("strategy", strategy)
    p.setdefault("localization", "rgbd" if strategy == "depth_geometry" else "planar")
    p.setdefault("geometry", "surface" if p["localization"] == "rgbd" else "rectangle")
    if p["localization"] not in ("planar", "rgbd") or p["geometry"] not in (
        "rectangle",
        "fixed_pose",
        "surface",
        "support_plane",
        "envelop",
    ):
        raise ValueError("INVALID_CONFIG: unsupported localization or geometry")
    if p["geometry"] in ("surface", "support_plane") and p["localization"] != "rgbd":
        raise ValueError("INVALID_CONFIG: surface fitting requires RGB-D")
    p.setdefault(
        "approach",
        {
            "mode": "surface_normal"
            if p["geometry"] in ("surface", "support_plane")
            else "vertical"
        },
    )
    if p["approach"]["mode"] not in ("vertical", "surface_normal", "direction"):
        raise ValueError("INVALID_CONFIG: invalid approach mode")
    if p["approach"]["mode"] == "direction":
        unit_vector(p["approach"]["direction_base"])
    if "orientation_xyzw" in p["approach"]:
        quaternion = finite_vector(
            p["approach"]["orientation_xyzw"], 4, "approach orientation"
        )
        if abs(np.linalg.norm(quaternion) - 1) > 0.001:
            raise ValueError("INVALID_CONFIG: approach quaternion must have unit norm")
    p.setdefault("require_downward_tool", strategy == "planar_top")
    if type(p["require_downward_tool"]) is not bool:
        raise ValueError("INVALID_CONFIG: require_downward_tool must be boolean")
    if p["geometry"] == "fixed_pose" and "orientation_xyzw" not in p["approach"]:
        raise ValueError(
            "INVALID_CONFIG: fixed_pose requires an explicit tool orientation"
        )
    if p["approach"]["mode"] == "surface_normal" and p["geometry"] not in (
        "surface",
        "support_plane",
    ):
        raise ValueError("INVALID_CONFIG: normal approach requires measured surface")
    for field in ("approach_offsets_m", "retreat_offsets_m"):
        p.setdefault(field, [])
        if len(p[field]) > 16:
            raise ValueError("INVALID_CONFIG: too many path waypoints")
        for offset in p[field]:
            finite_vector(offset, 3, "path offset")
    finite_vector(p.get("tcp_offset_in_grasp_m", [0, 0, 0]), 3, "TCP offset")
    p.setdefault("orientation_candidates_deg", [0])
    if not 1 <= len(p["orientation_candidates_deg"]) <= 16:
        raise ValueError("INVALID_CONFIG: expected one to 16 orientation candidates")
    for angle in p["orientation_candidates_deg"]:
        bounded(angle, -360, 360, "candidate angle")
    p.setdefault("end_effector", {"kind": "gripper"})
    tool = p["end_effector"]
    if tool["kind"] == "hand":
        if not tool.get("postures"):
            raise ValueError("INVALID_CONFIG: hand postures required")
        for values in tool["postures"].values():
            if not values:
                raise ValueError("INVALID_CONFIG: empty hand posture")
            for value in values.values():
                bounded(value, 0, 1, "normalized hand target")
        for stage in ("preshape", "close", "release"):
            if tool[stage] not in tool["postures"]:
                raise ValueError("INVALID_CONFIG: unknown hand posture")
        tool.setdefault("close_sequence", [tool["close"]])
        if (not isinstance(tool["close_sequence"], list) or not tool["close_sequence"]
                or tool["close_sequence"][-1] != tool["close"]):
            raise ValueError("INVALID_CONFIG: staged closure must end with close posture")
        if not 1 <= len(tool["close_sequence"]) <= 8 or any(
            name not in tool["postures"] for name in tool["close_sequence"]
        ):
            raise ValueError("INVALID_CONFIG: invalid staged hand closure")
        for field in ("joint_speed_limits", "joint_torque_limits"):
            for value in tool.get(field, {}).values():
                bounded(value, 0, 1, field)
        tool.setdefault("tolerance", 0.06)
        bounded(tool["tolerance"], 0.001, 0.2, "hand tolerance")
        rule = tool["holding"]
        if rule["mode"] == "contact":
            if type(rule["minimum_contacts"]) is not int:
                raise ValueError("INVALID_CONFIG: minimum_contacts must be an integer")
            bounded(rule["minimum_contacts"], 2, 20, "minimum contacts")
            bounded(rule["minimum_force_n"], 0.001, 100, "minimum force")
        elif rule["mode"] == "joint_bands":
            if not rule.get("joint_bands"):
                raise ValueError("INVALID_CONFIG: hand obstruction bands required")
            for name, band in rule["joint_bands"].items():
                if (
                    name not in tool["postures"][tool["close"]]
                    or not isinstance(band, list) or len(band) != 2
                    or not 0 <= band[0] < band[1] <= 1
                ):
                    raise ValueError("INVALID_CONFIG: invalid hand obstruction band")
                if any(
                    band[0] <= tool["postures"][tool[stage]].get(name, -1) <= band[1]
                    for stage in ("preshape", "close", "release")
                ):
                    raise ValueError(
                        "INVALID_CONFIG: obstruction band must exclude empty open/closed endpoints"
                    )
        else:
            raise ValueError("INVALID_CONFIG: unsupported hand holding evidence")
    elif tool["kind"] != "gripper":
        raise ValueError("INVALID_CONFIG: unsupported end effector kind")
    for field in ("relative_speed", "relative_effort"):
        bounded(tool.get(field, 0), 0, 1, field)
    if type(tool.get("use_expected_width", False)) is not bool:
        raise ValueError("INVALID_CONFIG: use_expected_width must be boolean")
    if "expected_object_width_m" in p:
        bounded(p["expected_object_width_m"], 0.001, 1, "expected object width")
    p.setdefault("recovery", {"max_attempts": 1, "retry_on": []})
    bounded(p["recovery"]["max_attempts"], 1, 5, "max attempts")
    if not isinstance(p["recovery"]["max_attempts"], int):
        raise ValueError("INVALID_CONFIG: max_attempts must be integral")
    allowed = {
        "TARGET_NOT_FOUND",
        "NO_GRASP_CANDIDATE",
        "STALE_OBSERVATION",
        "HOLD_NOT_CONFIRMED",
        "VISUAL_VERIFICATION_FAILED",
    }
    if not set(p["recovery"]["retry_on"]) <= allowed:
        raise ValueError(
            "INVALID_CONFIG: recovery may not retry device or unknown-outcome errors"
        )
    p.setdefault("verification", {"mode": "feedback"})
    if p["verification"]["mode"] not in ("feedback", "feedback_and_vision"):
        raise ValueError("INVALID_CONFIG: invalid verification mode")
    p.setdefault("minimum_motion_check", "endpoint_only")
    if p["minimum_motion_check"] not in ("endpoint_only", "sampled_collision"):
        raise ValueError("INVALID_CONFIG: invalid motion check level")
    p.setdefault(
        "flow",
        ["PRESHAPE", "PREGRASP", "APPROACH", "CLOSE", "VERIFY", "RETREAT", "VERIFY"],
    )
    flow = p["flow"]
    mandatory = ["PREGRASP", "APPROACH", "CLOSE", "RETREAT"]
    if (
        any(step not in {*mandatory, "PRESHAPE", "VERIFY"} for step in flow)
        or [step for step in flow if step not in ("VERIFY", "PRESHAPE")] != mandatory
        or flow.count("PRESHAPE") != 1
        or flow.index("PRESHAPE") > flow.index("APPROACH")
        or flow[-1] != "VERIFY"
        or flow.index("VERIFY") < flow.index("CLOSE")
    ):
        raise ValueError(
            "INVALID_CONFIG: invalid ordered flow or missing final verification"
        )
    return p
