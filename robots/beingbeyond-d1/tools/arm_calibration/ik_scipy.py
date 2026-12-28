#!/usr/bin/env python3
"""
scipy.optimize-driven IK solver — modeled on the roboarm implementation.

Design consistent with roboarm arm_base._ik_cost_function:
  - Orientation error split into tilt (EE Z-axis direction) and yaw (rotation about Z)
  - Position / tilt / yaw normalized and weighted separately
  - SLSQP optimizer + URDF joint limits
  - Current position as initial guess (avoids drift)

Advantages:
  - Tilt/yaw split → yaw weight can be relaxed (Z rotation is unimportant for tabletop grasping)
  - Z-axis weight → prioritizes EE height
  - Multi-start restarts → avoids local minima

Usage:
    from ik_scipy import scipy_ik, scipy_ik_multi_restart
    q_head, q_arm, err, it = scipy_ik(kin, T_target, q_head, q_arm_init)
"""

from typing import Optional, Tuple

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation as R


# ── Arm joint indices in the full 19-DOF q ──────────────────────────
ARM_IDX = slice(2, 8)   # [joint_1 .. joint_6]


def _rotation_error_tilt_yaw(R_current: np.ndarray, R_target: np.ndarray):
    """
    Decompose rotation error into tilt (angle between Z axes) and yaw (rotation about Z).

    Returns:
        tilt_rad: angle between current Z axis and target Z axis (0 ~ π)
        yaw_rad:  angle between current X axis projected onto target XY plane and target X axis, about target Z (-π ~ π)
    """
    # Z axis (EE pointing direction)
    z_cur = R_current[:, 2]
    z_tgt = R_target[:, 2]

    # Tilt: angle between Z axes
    cos_tilt = np.clip(np.dot(z_cur, z_tgt), -1.0, 1.0)
    tilt_rad = float(np.arccos(cos_tilt))

    # Yaw: about target Z, angle between current X projected onto target XY plane and target X
    # If tilt is small (Z axes basically aligned), atan2 directly
    x_cur = R_current[:, 0]
    # Project current X onto target XY plane
    x_proj = x_cur - np.dot(x_cur, z_tgt) * z_tgt
    norm_proj = np.linalg.norm(x_proj)
    if norm_proj < 1e-10:
        yaw_rad = 0.0
    else:
        x_proj /= norm_proj
        x_tgt = R_target[:, 0]
        y_tgt = R_target[:, 1]
        # Coordinates of x_proj in target XY plane
        proj_x = np.dot(x_proj, x_tgt)
        proj_y = np.dot(x_proj, y_tgt)
        yaw_rad = float(np.arctan2(proj_y, proj_x))

    return tilt_rad, yaw_rad


def _ik_cost(
    q_arm: np.ndarray,
    kin,                        # D1Kinematics
    q_head: np.ndarray,
    T_target: np.ndarray,
    pos_tol: float,
    tilt_tol: float,
    yaw_tol: float,
    z_weight: float,
) -> float:
    """IK cost function — same structure as roboarm."""
    # Forward kinematics
    T_cur = kin.ee_in_base(q_head, q_arm)

    # Position error
    p_cur = T_cur[:3, 3]
    p_tgt = T_target[:3, 3]
    dx = p_cur[0] - p_tgt[0]
    dy = p_cur[1] - p_tgt[1]
    dz = p_cur[2] - p_tgt[2]
    pos_error = np.sqrt(dx*dx + dy*dy + dz*dz)

    # Z weighted separately: weighted sum of squares = dx² + dy² + z_weight * dz²
    pos_term = (dx*dx + dy*dy + z_weight * dz*dz) / (pos_tol * pos_tol)

    # Orientation error (tilt / yaw split)
    R_cur = T_cur[:3, :3]
    R_tgt = T_target[:3, :3]
    tilt_rad, yaw_rad = _rotation_error_tilt_yaw(R_cur, R_tgt)

    tilt_term = (tilt_rad / tilt_tol) ** 2
    yaw_term = (yaw_rad / yaw_tol) ** 2

    return float(pos_term + tilt_term + yaw_term)


def scipy_ik(
    kin,                        # D1Kinematics
    T_target: np.ndarray,       # (4,4) target SE(3) in base frame
    q_head: np.ndarray,         # (2,) head joints (fixed)
    q_arm_init: np.ndarray,     # (6,) arm initial guess
    *,
    pos_tol: float = 0.01,      # position tolerance (m) — roboarm default 1cm
    tilt_tol_deg: float = 5.0,  # tilt tolerance (deg) — roboarm default 5°
    yaw_tol_deg: float = 10.0,  # yaw tolerance (deg) — roboarm default 10°
    z_weight: float = 3.0,      # extra Z-axis weight (>1 = prioritize height)
    max_iters: int = 200,       # SLSQP maxiter
    verbose: bool = False,
) -> Tuple[np.ndarray, np.ndarray, float, int]:
    """
    SLSQP numerical IK (arm-only, head fixed), modeled on roboarm.

    Returns (q_head, q_arm, final_cost, iterations).
    """
    lower = kin._kin.lower_limits[ARM_IDX]
    upper = kin._kin.upper_limits[ARM_IDX]
    tilt_tol = np.deg2rad(tilt_tol_deg)
    yaw_tol = np.deg2rad(yaw_tol_deg)

    bounds = [(float(lo), float(hi)) for lo, hi in zip(lower, upper)]

    result = minimize(
        _ik_cost,
        x0=q_arm_init.astype(float),
        args=(kin, q_head, T_target, pos_tol, tilt_tol, yaw_tol, z_weight),
        method="SLSQP",
        bounds=bounds,
        options={"maxiter": max_iters, "ftol": 1e-12, "disp": verbose},
    )

    q_arm = result.x
    # Clamp to joint limits (SLSQP bounds should handle this, but be safe)
    q_arm = np.clip(q_arm, lower, upper)
    cost = float(result.fun)
    iters = int(result.nit) if hasattr(result, "nit") else result.nfev

    # Final FK to compute actual pose error
    T_final = kin.ee_in_base(q_head, q_arm)
    pos_err = float(np.linalg.norm(T_final[:3, 3] - T_target[:3, 3]))
    _, R_cur = T_final[:3, :3], T_target[:3, :3]

    return q_head.copy(), q_arm.copy(), pos_err, iters


def scipy_ik_multi_restart(
    kin,
    T_target: np.ndarray,
    q_head: np.ndarray,
    q_arm_current: np.ndarray,
    *,
    n_restarts: int = 5,
    noise_scale: float = 0.3,   # rad — roboarm-style, slightly larger noise
    **kwargs,
) -> Tuple[np.ndarray, np.ndarray, float, int]:
    """
    Multi-start SLSQP IK.

    Returns the best (lowest cost) solution.
    """
    best_result = None
    best_err = np.inf
    lower = kin._kin.lower_limits[ARM_IDX]
    upper = kin._kin.upper_limits[ARM_IDX]

    candidates = [q_arm_current.copy()]
    rng = np.random.RandomState(42)
    for _ in range(n_restarts - 1):
        noise = rng.randn(6) * noise_scale
        candidates.append(np.clip(q_arm_current + noise, lower, upper))

    for i, q0 in enumerate(candidates):
        try:
            q_h, q_a, err, it = scipy_ik(kin, T_target, q_head, q0, **kwargs)
            if err < best_err:
                best_err = err
                best_result = (q_h, q_a, err, it)
        except Exception:
            continue

    if best_result is None:
        raise RuntimeError("scipy_ik_multi_restart: all restarts failed")

    return best_result
