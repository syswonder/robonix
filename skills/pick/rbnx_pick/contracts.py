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


def motion_steps(phases, placing=False):
    """Reject arbitrary instructions, skipped safety barriers and load-state mismatches."""
    stages = [step["stage"] for step in phases]
    if not 1 <= len(stages) <= 70:
        raise ValueError("INVALID_PLAN: invalid number of phases")
    if placing:
        order = ["LIFT", "TRANSFER", "PREPLACE", "DESCEND_TO_RELEASE", "RELEASE", "RETREAT"]
        if stages != [s for s in order if s in stages] or "RELEASE" not in stages:
            raise ValueError("INVALID_PLAN: invalid placement sequence")
    else:
        main = [s for s in stages if s not in ("PRESHAPE", "VERIFY")]
        if (stages.count("PRESHAPE") != 1 or not main or main[0] != "PREGRASP"
                or stages[-1] != "VERIFY" or main.count("CLOSE") != 1
                or "APPROACH" not in stages or "RETREAT" not in stages
                or stages.index("PRESHAPE") > stages.index("APPROACH")
                or stages.index("VERIFY") < stages.index("CLOSE")
                or main != ["PREGRASP"] + ["APPROACH"] * main.count("APPROACH")
                           + ["CLOSE"] + ["RETREAT"] * main.count("RETREAT")):
            raise ValueError("INVALID_PLAN: invalid grasp sequence")
    attached = placing
    for step in phases:
        stage = step["stage"]
        if stage in ("CLOSE", "RELEASE"):
            attached = stage == "CLOSE"
        elif stage not in ("PRESHAPE", "VERIFY"):
            path = "free" if stage in ("TRANSFER", "PREGRASP") else "linear"
            if step["path"] != path or step["attached"] != attached or not 0 < step["speed_scale"] <= 1:
                raise ValueError("INVALID_PLAN: path, load or speed inconsistent")
            yield step


def validate_candidate(candidate, workcell, observation):
    if candidate["schema_version"] != SCHEMA_VERSION:
        raise ValueError("INVALID_PLAN: unsupported schema version")
    if candidate["calibration_id"] != observation["calibration_id"]:
        raise ValueError("CALIBRATION_MISMATCH: plan and observation differ")
    if candidate["observation_id"] != observation["observation_id"]:
        raise ValueError("STALE_OBSERVATION: plan references another observation")
    if not math.isfinite(candidate["valid_until"]):
        raise ValueError("INVALID_PLAN: invalid expiry")
    unit_vector(candidate["approach_direction"])
    for step in motion_steps(candidate["phases"]):
        workcell.validate_pose(step["pose"])
    return candidate
