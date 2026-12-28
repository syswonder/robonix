import time
from uuid import uuid4
import numpy as np
from scipy.spatial.transform import Rotation
from .geometry import (
    side_grasp_geometry,
    target_geometry,
    detection_features,
    map_pixel,
)
from .rgbd import top_surface_geometry, support_plane_geometry
from .contracts import SCHEMA_VERSION, unit_vector
from .scene import Profiles, Workcell, bounded, pose, pose_at


class GraspPlanning:
    def __init__(self, config, client):
        self.workcell = Workcell(config)
        self.profiles = Profiles(config, self.workcell)

    def plan_place(self, request):
        _, profile = self.profiles.get(request["profile_id"])
        workcell = self.workcell.calibrated(profile)
        observation = request["observation"]
        if (
            observation["calibration_id"] != workcell.calibration_id
            or time.time()
            > observation["capture_stamp"]
            - observation.get("capture_time_uncertainty_s", 0)
            + profile["observation_validity_s"]
        ):
            raise ValueError("STALE_OBSERVATION: invalid placement observation")
        offset = bounded(
            profile["placement"]["release_offset_m"], 0, 0.45, "release offset"
        )
        if profile["localization"] == "rgbd":
            center = np.asarray(request["detection"]["position_base_m"], float)
            center[2] += offset
        else:
            detection = request["detection"]
            args = (profile["jaw_axis_offset_deg"], workcell.reference_yaw)
            geometry = (
                {
                    "xy_mm": map_pixel(
                        workcell.calibration, detection_features(detection).mean(axis=0)
                    ).tolist()
                }
                if detection["grasp_geometry"] == "bbox"
                else side_grasp_geometry(
                    workcell.calibration, detection["side_points_px"], *args
                )
                if detection["grasp_geometry"] == "side_pair"
                else target_geometry(
                    workcell.calibration,
                    detection["top_corners_px"],
                    *observation["image_size"],
                    *args,
                )
            )
            center = [
                *(np.asarray(geometry["xy_mm"]) / 1000),
                workcell.grasp_z + offset,
            ]
        release = workcell.validate_pose(
            pose(workcell.frame, center, request["orientation_xyzw"])
        )
        return {
            "schema_version": SCHEMA_VERSION,
            "release_pose": release,
            "observation_id": observation["observation_id"],
        }

    def plan(self, request):
        _, profile = self.profiles.get(request["profile_id"])
        tool = request.get(
            "end_effector", {"kind": profile["end_effector"]["kind"], "metadata": {}}
        )
        if tool["kind"] != profile["end_effector"]["kind"]:
            raise ValueError(
                "MISSING_CAPABILITY: planner profile differs from installed tool"
            )
        result = self._plan_geometry(request)
        info = tool["metadata"]
        if tool["kind"] == "gripper" and info.get("opening_width_range_valid"):
            result["candidates"] = [
                candidate
                for candidate in result["candidates"]
                if candidate["end_effector_action"].get("estimated_width_m") is None
                or candidate["end_effector_action"]["estimated_width_m"]
                <= info["max_opening_width_m"]
            ]
        if not result["candidates"]:
            raise ValueError(
                "NO_GRASP_CANDIDATE: target exceeds the configured end effector"
            )
        return result

    def _plan_geometry(self, request):
        key, profile = self.profiles.get(request["profile_id"])
        workcell = self.workcell.calibrated(profile)
        obs, detection = request["observation"], request["detection"]
        cal = workcell.calibration
        if (
            obs["camera_key"] != cal["camera_key"]
            or obs["image_size"] != cal["image_size"]
            or obs["calibration_id"] != workcell.calibration_id
        ):
            raise ValueError(
                "CALIBRATION_MISMATCH: observation and planar calibration differ"
            )
        valid_until = (
            obs["capture_stamp"]
            - obs.get("capture_time_uncertainty_s", 0)
            + profile["observation_validity_s"]
        )
        if time.time() > valid_until:
            raise ValueError("STALE_OBSERVATION: plan input has expired")
        if profile["geometry"] in ("surface", "support_plane"):
            return self._depth_candidate(
                detection, obs, key, profile, valid_until, workcell
            )
        if profile["localization"] != "planar" and profile["geometry"] != "fixed_pose":
            raise ValueError(
                "INVALID_CONFIG: rectangle/envelop geometry currently requires a planar calibration"
            )
        args = (profile["jaw_axis_offset_deg"], workcell.reference_yaw)
        measured_xyz = None
        if profile["geometry"] == "fixed_pose":
            if profile["localization"] == "rgbd":
                approach = profile["approach"]
                direction = np.asarray(approach.get("direction_base", [0, 0, -1]))
                measured_xyz = np.asarray(
                    detection["position_base_m"]
                ) + direction * profile.get("grasp_inset_m", 0)
                xy = measured_xyz[:2] * 1000
            else:
                xy = map_pixel(cal, detection_features(detection).mean(axis=0))
            width = profile.get("expected_object_width_m")
            geometry = {
                "xy_mm": xy.tolist(),
                "yaw_deg": workcell.reference_yaw,
                "closing_width_mm": None if width is None else width * 1000,
            }
        elif detection["grasp_geometry"] == "bbox":
            raise ValueError(
                "NO_GRASP_CANDIDATE: an axis-aligned box requires fixed_pose or RGB-D support-plane geometry"
            )
        elif detection["grasp_geometry"] == "side_pair":
            geometry = side_grasp_geometry(
                cal, np.asarray(detection["side_points_px"]), *args
            )
        else:
            geometry = target_geometry(
                cal, detection["top_corners_px"], *obs["image_size"], *args
            )
        quaternion = (
            Rotation.from_euler("xyz", [180, 0, geometry["yaw_deg"]], degrees=True)
            .as_quat()
            .tolist()
        )
        xyz = (
            measured_xyz.tolist()
            if measured_xyz is not None
            else [*(value / 1000 for value in geometry["xy_mm"]), workcell.grasp_z]
        )
        grasp = workcell.validate_pose(pose(workcell.frame, xyz, quaternion))
        above = workcell.validate_pose(pose_at(grasp, z=self.profiles.hover_z(profile)))
        candidate = {
            "candidate_id": uuid4().hex,
            "profile_id": key,
            "strategy": "planar_top",
            "score": detection["confidence"],
            "grasp_pose": grasp,
            "pregrasp_pose": above,
            "retreat_pose": above,
            "approach_direction": [0, 0, -1],
            "path_constraints": {"approach": "linear", "retreat": "linear"},
            "end_effector_action": {
                "kind": "gripper",
                "preparation": "open",
                "closing": "adaptive",
                "estimated_width_m": None
                if geometry["closing_width_mm"] is None
                else geometry["closing_width_mm"] / 1000,
            },
            "valid_until": valid_until,
            "geometry": geometry,
            "observation_id": obs["observation_id"],
            "calibration_id": workcell.calibration_id,
        }
        return self._decorate([candidate], profile, workcell)

    def _depth_candidate(
        self, detection, observation, profile_id, profile, valid_until, workcell=None
    ):
        workcell = workcell or self.workcell.calibrated(profile)
        if observation.get("depth_valid") is not True:
            raise ValueError("INVALID_DEPTH: no measured depth in this observation")
        calibration = {
            **workcell.calibration,
            "T_base_camera": observation.get(
                "T_base_camera", workcell.calibration.get("T_base_camera")
            ),
        }
        method = (
            support_plane_geometry
            if profile["geometry"] == "support_plane"
            else top_surface_geometry
        )
        geometry = method(detection, observation, calibration, profile)
        normal = np.asarray(geometry["surface_normal"])
        lengths = geometry["dimensions_m"]
        # Symmetric grippers can choose either axis for a near-square face.
        indices = (
            [0, 1] if max(lengths) / min(lengths) <= 1.12 else [int(np.argmin(lengths))]
        )
        if profile["end_effector"]["kind"] == "hand":
            indices = [int(np.argmin(lengths))]
        choices = []
        for index in indices:
            closing = np.asarray(geometry["axes"][index])
            closing /= np.linalg.norm(closing)
            x = Rotation.from_rotvec(
                normal * np.radians(-profile["jaw_axis_offset_deg"])
            ).apply(closing)
            for sign in (
                (1, -1) if profile["end_effector"]["kind"] == "gripper" else (1,)
            ):
                x_axis = sign * x
                z_axis = -normal
                y_axis = np.cross(z_axis, x_axis)
                rotation = Rotation.from_matrix(
                    np.column_stack((x_axis, y_axis, z_axis))
                )
                reference = Rotation.from_euler(
                    "xyz", [180, 0, workcell.reference_yaw], degrees=True
                )
                choices.append(
                    ((reference.inv() * rotation).magnitude(), rotation, index)
                )
        choices.sort(key=lambda value: value[0])
        candidates = []
        for _, rotation, index in choices:
            candidates.append(
                self._surface_candidate(
                    geometry,
                    observation,
                    detection,
                    profile_id,
                    profile,
                    valid_until,
                    workcell,
                    rotation,
                    index,
                )
            )
        return self._decorate(candidates, profile, workcell)

    def _surface_candidate(
        self,
        geometry,
        observation,
        detection,
        profile_id,
        profile,
        valid_until,
        workcell,
        rotation,
        index,
    ):
        normal = np.asarray(geometry["surface_normal"])
        lengths = geometry["dimensions_m"]
        center = (
            np.asarray(geometry["surface_center_m"]) - normal * profile["grasp_inset_m"]
        )
        grasp = pose(workcell.frame, center.tolist(), rotation.as_quat().tolist())
        pregrasp = pose(
            grasp["frame_id"],
            (center + normal * profile["approach_height_m"]).tolist(),
            grasp["quaternion_xyzw"],
        )
        retreat = pose(
            grasp["frame_id"],
            (center + normal * profile["retreat_distance_m"]).tolist(),
            grasp["quaternion_xyzw"],
        )
        for value in (grasp, pregrasp, retreat):
            workcell.validate_pose(value)
        candidate = {
            "candidate_id": uuid4().hex,
            "profile_id": profile_id,
            "strategy": "depth_geometry",
            "score": detection["confidence"],
            "grasp_pose": grasp,
            "pregrasp_pose": pregrasp,
            "retreat_pose": retreat,
            "approach_direction": (-normal).tolist(),
            "path_constraints": {"approach": "linear", "retreat": "linear"},
            "end_effector_action": {
                "kind": "gripper",
                "preparation": "open",
                "closing": "adaptive",
                "estimated_width_m": lengths[index],
            },
            "valid_until": valid_until,
            "geometry": geometry,
            "observation_id": observation["observation_id"],
            "calibration_id": workcell.calibration_id,
        }
        return candidate

    def _decorate(self, source, profile, workcell):
        from copy import deepcopy

        result = []
        for original in source:
            for yaw in profile["orientation_candidates_deg"]:
                candidate = deepcopy(original)
                grasp = candidate["grasp_pose"]
                rotation = Rotation.from_quat(grasp["quaternion_xyzw"])
                approach = profile["approach"]
                direction = (
                    unit_vector(approach["direction_base"])
                    if approach["mode"] == "direction"
                    else np.array([0, 0, -1])
                    if approach["mode"] == "vertical"
                    else np.asarray(candidate["approach_direction"])
                )
                if "orientation_xyzw" in approach:
                    rotation = Rotation.from_quat(approach["orientation_xyzw"])
                elif approach["mode"] == "direction":
                    x = rotation.apply([1, 0, 0])
                    x -= direction * (x @ direction)
                    if np.linalg.norm(x) < 0.01:
                        basis = np.eye(3)[int(np.argmin(np.abs(direction)))]
                        x = basis - direction * (basis @ direction)
                    x /= np.linalg.norm(x)
                    rotation = Rotation.from_matrix(
                        np.column_stack((x, np.cross(direction, x), direction))
                    )
                rotation = Rotation.from_rotvec(direction * np.radians(yaw)) * rotation
                grasp["quaternion_xyzw"] = rotation.as_quat().tolist()
                center = np.asarray(grasp["position_m"])
                offset = np.asarray(
                    profile.get("tcp_offset_in_grasp_m", [0, 0, 0]), float
                )
                center += rotation.apply(offset)
                grasp["position_m"] = center.tolist()
                pre = pose(
                    workcell.frame,
                    (center - direction * profile["approach_height_m"]).tolist(),
                    grasp["quaternion_xyzw"],
                )
                offsets = profile["retreat_offsets_m"] or [
                    (
                        -direction
                        * profile.get(
                            "retreat_distance_m", profile["approach_height_m"]
                        )
                    ).tolist()
                ]
                retreat = [
                    {
                        "pose": pose(
                            workcell.frame,
                            (center + np.asarray(delta)).tolist(),
                            grasp["quaternion_xyzw"],
                        ),
                        "path": "linear",
                    }
                    for delta in offsets
                ]
                ingress = [
                    {
                        "pose": pose(
                            workcell.frame,
                            (center + np.asarray(delta)).tolist(),
                            grasp["quaternion_xyzw"],
                        ),
                        "path": "linear",
                    }
                    for delta in profile["approach_offsets_m"]
                ]
                ingress.append({"pose": grasp, "path": "linear"})
                candidate.update(
                    schema_version=SCHEMA_VERSION,
                    candidate_id=uuid4().hex,
                    strategy=profile["strategy"],
                    pregrasp_pose=pre,
                    retreat_pose=retreat[-1]["pose"],
                    approach_direction=direction.tolist(),
                    segments={"approach": ingress, "retreat": retreat},
                )
                action = candidate["end_effector_action"]
                if "expected_object_width_m" in profile:
                    action["estimated_width_m"] = profile["expected_object_width_m"]
                else:
                    angle = np.radians(profile["jaw_axis_offset_deg"])
                    closing = rotation.apply([np.cos(angle), -np.sin(angle), 0])
                    geometry = candidate["geometry"]
                    if "corners_xy_mm" in geometry:
                        if abs(closing[2]) > 0.05:
                            action["estimated_width_m"] = None
                        else:
                            projection = (
                                np.asarray(geometry["corners_xy_mm"])
                                @ closing[:2]
                                / 1000
                            )
                            action["estimated_width_m"] = float(np.ptp(projection))
                    elif "axes" in geometry:
                        normal = np.asarray(geometry["surface_normal"])
                        action["estimated_width_m"] = (
                            None
                            if abs(closing @ normal) > 0.05
                            else float(
                                sum(
                                    abs(np.asarray(axis) @ closing)
                                    for axis in geometry["axes"]
                                )
                            )
                        )
                    elif "closing_axis_xy" in geometry:
                        original_axis = np.r_[geometry["closing_axis_xy"], 0]
                        if abs(closing @ original_axis) < 0.999:
                            action["estimated_width_m"] = None
                action["kind"] = profile["end_effector"]["kind"]
                if action["kind"] == "hand":
                    action.update(
                        {
                            key: profile["end_effector"][key]
                            for key in ("preshape", "close", "release")
                        }
                    )
                for value in [
                    pre,
                    grasp,
                    *(item["pose"] for item in [*ingress, *retreat]),
                ]:
                    workcell.validate_pose(value)
                result.append(candidate)
        return {"schema_version": SCHEMA_VERSION, "candidates": result}
