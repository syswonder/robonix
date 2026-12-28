"""Versioned, hardware-independent payload validation (SI, base frame, xyzw)."""

import math

import numpy as np

SCHEMA_VERSION = "manipulation.v2"


def unit_vector(value, name="direction"):
    vector = np.asarray(value, float)
    if (
        vector.shape != (3,)
        or not np.isfinite(vector).all()
        or abs(np.linalg.norm(vector) - 1) > 0.001
    ):
        raise ValueError(f"INVALID_CONFIG: {name} must be a finite unit vector")
    return vector


def segments(candidate, phase):
    values = candidate.get("segments", {}).get(phase)
    if values is None:
        key = {"approach": "grasp_pose", "retreat": "retreat_pose"}[phase]
        values = [
            {"pose": candidate[key], "path": candidate["path_constraints"][phase]}
        ]
    if not isinstance(values, list) or not 1 <= len(values) <= 32:
        raise ValueError("INVALID_PLAN: expected one to 32 path segments")
    for item in values:
        if item.get("path") not in ("free", "linear"):
            raise ValueError("INVALID_PLAN: unsupported path constraint")
    return values


def validate_candidate(candidate, workcell, observation):
    if candidate.get("schema_version", SCHEMA_VERSION) != SCHEMA_VERSION:
        raise ValueError("INVALID_PLAN: unsupported schema version")
    if candidate["calibration_id"] != observation["calibration_id"]:
        raise ValueError("CALIBRATION_MISMATCH: plan and observation differ")
    if candidate["observation_id"] != observation["observation_id"]:
        raise ValueError("STALE_OBSERVATION: plan references another observation")
    if not math.isfinite(candidate["valid_until"]):
        raise ValueError("INVALID_PLAN: invalid expiry")
    unit_vector(candidate["approach_direction"])
    for key in ("pregrasp_pose", "grasp_pose", "retreat_pose"):
        workcell.validate_pose(candidate[key])
    for phase in ("approach", "retreat"):
        for item in segments(candidate, phase):
            workcell.validate_pose(item["pose"])
    action = candidate["end_effector_action"]
    if action.get("kind") not in ("gripper", "hand"):
        raise ValueError("INVALID_PLAN: unsupported end effector")
    return candidate
