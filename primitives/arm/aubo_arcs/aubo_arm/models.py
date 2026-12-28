# SPDX-License-Identifier: MulanPSL-2.0
"""Per-model defaults and simulator kinematics for supported AUBO ARCS arms."""

from __future__ import annotations

from dataclasses import dataclass
import math

# AUBO C3 modified-DH parameters matching the ARCS RobotConfig layout.
C3_KINEMATICS = {
    "a": (0.0, 0.0, 0.266, 0.2565, 0.0, 0.0),
    "alpha": (0.0, -math.pi / 2, math.pi, math.pi, -math.pi / 2, math.pi / 2),
    "d": (0.157, 0.119, 0.0, 0.0, 0.1025, 0.094),
    "theta": (math.pi, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0),
}

# AUBO i5H calibration read from an i5H controller, with d1 fitted to a
# measured i5H_B0 joints/TCP pair (residual under 0.5 mm).
I5H_KINEMATICS = {
    "a": (0.0, -0.00019999999494757503, 0.40896849998226387,
          0.37558639999385923, -0.00018259999342262745, -0.0005275000003166497),
    "alpha": (0.0, -1.570092956770912, 3.14322279359261, 3.1432716635805598,
              -1.5705868867979174, 1.572347926851597),
    "d": (0.09863, 0.12162379999679979, -0.00012379999679978937,
          0.00012379999679978937, 0.10258079999679466, 0.094),
    "theta": (math.pi, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0),
}

# AUBO i10H parameters from an ARCS 5.0 controller, with d1 fitted to a
# measured i10H_B0 joints/TCP pair (residual 1.3 mm).
I10H_KINEMATICS = {
    "a": (0.0, 0.0, 0.647, 0.6005, 0.0, 0.0),
    "alpha": (0.0, -math.pi / 2, math.pi, math.pi, -math.pi / 2, math.pi / 2),
    "d": (0.184, 0.2013, 0.0, 0.0, 0.1025, 0.116),
    "theta": (math.pi, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0),
}

# AUBO iS7 parameters read from an ARCS 0.32.3 controller, verified against a
# measured iS7 (subtype B1) joints/TCP pair (residual under 0.2 mm).
IS7_KINEMATICS = {
    "a": (0.0, 0.0, 0.408, 0.376, 0.0, 0.0),
    "alpha": (0.0, -math.pi / 2, math.pi, math.pi, -math.pi / 2, math.pi / 2),
    "d": (0.122, 0.1215, 0.0, 0.0, 0.1025, 0.116),
    "theta": (math.pi, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0),
}

FULL_TURN_LIMITS_RAD = (math.radians(360.0),) * 6
# Per-joint limits from the AUBO C3 specification (base/wrist3 +/-360 deg,
# shoulder/wrist1/wrist2 +/-175 deg, elbow +/-156 deg).
C3_JOINT_LIMITS_RAD = tuple(
    math.radians(deg) for deg in (360.0, 175.0, 156.0, 175.0, 175.0, 360.0)
)
ZERO_TCP_OFFSET = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class ModelProfile:
    """Model-specific defaults and simulator constants for an AUBO ARCS family."""

    family: str
    kinematics: dict
    joint_limits_rad: tuple
    sim_payload_kg: float
    sim_tcp_offset: tuple
    sim_runtime_status: str
    max_tcp_step_m: float
    required_runtime: str


MODEL_PROFILES = {
    "aubo_c3": ModelProfile(
        family="aubo_C3",
        kinematics=C3_KINEMATICS,
        joint_limits_rad=C3_JOINT_LIMITS_RAD,
        sim_payload_kg=0.8,
        sim_tcp_offset=ZERO_TCP_OFFSET,
        sim_runtime_status="Stopped",
        max_tcp_step_m=0.4,
        required_runtime="",
    ),
    "aubo_i5h": ModelProfile(
        family="aubo_i5H",
        kinematics=I5H_KINEMATICS,
        joint_limits_rad=FULL_TURN_LIMITS_RAD,
        sim_payload_kg=1.0,
        sim_tcp_offset=(0.0, 0.0, 0.16, 0.0, 0.0, 0.0),
        sim_runtime_status="Running",
        max_tcp_step_m=0.6,
        required_runtime="Running",
    ),
    "aubo_i10h": ModelProfile(
        family="aubo_i10H",
        kinematics=I10H_KINEMATICS,
        joint_limits_rad=FULL_TURN_LIMITS_RAD,
        sim_payload_kg=1.5,
        sim_tcp_offset=ZERO_TCP_OFFSET,
        sim_runtime_status="Stopped",
        max_tcp_step_m=0.6,
        required_runtime="",
    ),
    "aubo_is7": ModelProfile(
        family="aubo_iS7",
        kinematics=IS7_KINEMATICS,
        joint_limits_rad=FULL_TURN_LIMITS_RAD,
        sim_payload_kg=1.0,
        sim_tcp_offset=ZERO_TCP_OFFSET,
        sim_runtime_status="Stopped",
        max_tcp_step_m=0.6,
        required_runtime="",
    ),
}

SUPPORTED_MODELS = ", ".join(p.family for p in MODEL_PROFILES.values())


def profile_for(expected_model):
    """Return the ModelProfile matching ``expected_model`` (case-insensitive)."""
    if not isinstance(expected_model, str) or not expected_model:
        raise ValueError("expected_model must be a non-empty string")
    lower = expected_model.lower()
    for prefix, profile in MODEL_PROFILES.items():
        if lower == prefix or lower.startswith(f"{prefix}_"):
            return profile
    raise ValueError(
        f"expected_model must be a supported AUBO variant ({SUPPORTED_MODELS}), "
        f"got {expected_model!r}"
    )
