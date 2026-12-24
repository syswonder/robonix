"""Observation decoding and bounded manipulation recipes."""
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .scene import downward, near, pose_at
from .contracts import unit_vector


def observation(request, frame):
    obs = request["observation"]
    det = request["detection"]
    if not obs["observation_id"] or not det["detection_id"]:
        raise ValueError("INVALID_OBSERVATION: missing sample or target identity")
    stamp, uncertainty = obs["capture_stamp"], obs["capture_time_uncertainty_s"]
    if not (0 <= uncertainty <= 1 and 0 < stamp <= time.time() + uncertainty):
        raise ValueError("STALE_OBSERVATION: invalid acquisition time")
    if det["position_valid"] and det["position_frame_id"] != frame:
        raise ValueError("FRAME_MISMATCH: target is not in the planning frame")
    if not det["position_valid"]:
        det.pop("position_base_m", None)
    if det["grasp_geometry"] not in ("flat_top", "side_pair", "bbox"):
        raise ValueError("INVALID_OBSERVATION: unknown geometry")
    for name, n in (("top_corners_px", 4), ("side_points_px", 2)):
        if det.get(name):
            det[name] = np.reshape(det[name], (n, 2)).tolist()
        else:
            det.pop(name, None)
    if obs["depth_valid"]:
        if abs(obs["depth_stamp"] - stamp) > 0.03:
            raise ValueError("STALE_OBSERVATION: depth and RGB are not synchronized")
        obs["rgbd"] = dict(intrinsics=np.reshape(obs["camera_matrix"], (3, 3)).tolist(),
                           processing="rectified_color_optical_z",
                           depth=dict(encoding=obs["depth_encoding"], data=obs["depth_base64"],
                                      aligned_to="color", unit="m"))
        obs["T_base_camera"] = np.reshape(obs["base_from_camera"], (4, 4)).tolist()


def grasp_phases(candidate, profile, lift_height):
    phases = []
    for stage in profile["flow"]:
        if stage == "PREGRASP":
            phases.append(dict(stage=stage, pose=candidate["pregrasp_pose"], path="free",
                               speed_scale=profile["speed_scale"]))
        elif stage in ("APPROACH", "RETREAT"):
            for step in candidate["segments"][stage.lower()]:
                phases.append(dict(**step, stage=stage, speed_scale=profile["vertical_speed_scale"],
                                   attached=stage == "RETREAT"))
            # Leave the object along the requested path first, then lift vertically if needed.
            if stage == "RETREAT":
                last = phases[-1]["pose"]
                if last["position_m"][2] < lift_height - 1e-9:
                    phases.append(dict(stage=stage, pose=pose_at(last, z=lift_height), path="linear",
                                       speed_scale=profile["vertical_speed_scale"], attached=True))
        else:
            phases.append({"stage": stage})
    return phases


def placement(component, request, profile, workcell):
    current = workcell.validate_pose(request["current_pose"])
    if request["observation"]["observation_id"]:
        observation(request, workcell.frame)
        request["orientation_xyzw"] = current["quaternion_xyzw"]
        release = component.plan_place(request)["release_pose"]
    elif request["release_pose"]["frame_id"]:
        release = workcell.validate_pose(request["release_pose"])
    else:
        release = workcell.release_pose(request["destination"], current)
    directional = profile["localization"] == "rgbd" or profile["approach"]["mode"] == "direction"
    if not directional:
        if release["position_m"][2] < workcell.grasp_z:
            raise ValueError("PATH_UNREACHABLE: release below grasp height")
        if profile["require_downward_tool"] and not all(
            downward(p, profile["vertical_tolerance_deg"]) for p in (current, release)
        ):
            raise ValueError("PATH_UNREACHABLE: vertical placement required")
    above = release
    if directional:
        axis = profile.get("placement", {}).get("approach_direction_base",
            Rotation.from_quat(release["quaternion_xyzw"]).apply([0, 0, 1]))
        distance = profile.get("placement_approach_m", profile["approach_height_m"])
        above = dict(release, position_m=(np.array(release["position_m"]) - unit_vector(axis)*distance).tolist())
    height = max(current["position_m"][2], above["position_m"][2], component.profiles.hover_z(profile))
    transit = pose_at(above, z=height)
    route = [("LIFT", pose_at(current, z=height)), ("TRANSFER", transit)]
    if directional:
        route.append(("PREPLACE", above))
    route.append(("DESCEND_TO_RELEASE", release))
    phases = []
    for stage, target in route:
        workcell.validate_pose(target)
        if not near(current, target, workcell.distance, workcell.angle):
            free = stage == "TRANSFER"
            phases.append(dict(stage=stage, pose=target, path="free" if free else "linear",
                               speed_scale=profile["speed_scale" if free else "vertical_speed_scale"],
                               attached=True))
            current = target
    phases.append({"stage": "RELEASE"})
    retreat = above if directional else transit
    if profile["release_retreat"] and not near(current, retreat, workcell.distance, workcell.angle):
        phases.append(dict(stage="RETREAT", pose=retreat, path="linear",
                           speed_scale=profile["vertical_speed_scale"], attached=False))
    return dict(release_pose=release, phases=phases, workcell_revision=workcell.revision)


def invoke(component, tool, request):
    _, profile = component.profiles.get(request["profile_id"])
    cell = component.workcell.calibrated(profile)
    if tool == "plan_place":
        return placement(component, request, profile, cell)
    observation(request, cell.frame)
    descriptor = request["tool"]
    if not all(descriptor[k] for k in ("tool_id", "revision", "tcp_frame_id")):
        raise ValueError("INVALID_TOOL: tool identity, revision and TCP are required")
    if descriptor["tcp_frame_id"] != cell.config.get("controlled_frame_id", "flange"):
        raise ValueError("FRAME_MISMATCH: candidate TCP does not match the controlled frame")
    request["end_effector"] = {"kind": descriptor["kind"], "metadata": descriptor}
    result = component.plan(request)
    for candidate in result["candidates"]:
        action = candidate["end_effector_action"]
        action["width_valid"] = action.get("estimated_width_m") is not None
        if not action["width_valid"]:
            action.pop("estimated_width_m", None)
        phases = grasp_phases(candidate, profile, component.profiles.hover_z(profile))
        candidate.update(phases=phases,
                         tool_id=descriptor["tool_id"], tool_revision=descriptor["revision"],
                         tcp_frame_id=descriptor["tcp_frame_id"], workcell_revision=cell.revision,
                         object_id=request["detection"]["detection_id"],
                         attached_box_m=profile.get("attached_box_m", []))
    return result
