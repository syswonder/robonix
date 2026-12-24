# Description: pure math between image plane and arm plane (homography for 2D hand-eye calibration).
# (Ported from agilex common/homography.py; this deployment only has JAKA, RANSAC threshold uses the historical
#   default 5.0 pixels — identical to the legacy CLI tool's calibrate_2d_from_correspondences.)
import cv2
import numpy as np


def image_to_robot_xy(homography_matrix: np.ndarray, image_point) -> np.ndarray:
    """Map an image pixel point to arm-plane (x, y).

    Args:
        homography_matrix: 3x3 homography (image plane → arm plane).
        image_point: pixel coordinates as (u, v).

    Returns:
        (x, y) in the arm base frame, in metres.
    """
    image_point_homogeneous = np.array([image_point[0], image_point[1], 1.0], dtype=np.float64)
    robot_point_homogeneous = homography_matrix @ image_point_homogeneous
    return robot_point_homogeneous[:2] / robot_point_homogeneous[2]


def calibrate_2d_from_correspondences(
    image_points: np.ndarray,
    robot_points: np.ndarray,
    ransac_threshold: float = 5.0,
    max_iters: int = 2000,
    confidence: float = 0.995,
) -> tuple[np.ndarray, np.ndarray]:
    """Fit a homography (RANSAC) from paired image points / arm points.

    Args:
        image_points: Nx2 pixel coordinates.
        robot_points: Nx2 arm-plane coordinates in metres, paired with image_points.
        ransac_threshold: RANSAC inlier threshold; unit follows the input points (pixels or metres).
        max_iters: RANSAC max iterations.
        confidence: RANSAC confidence.

    Returns:
        (3x3 homography float32, length-N bool inlier mask).

    Raises:
        ValueError: bad point shapes, mismatched counts, or fewer than 4 pairs.
        RuntimeError: OpenCV failed to solve.
    """
    image_points = np.asarray(image_points, dtype=np.float32)
    robot_points = np.asarray(robot_points, dtype=np.float32)

    if image_points.ndim != 2 or image_points.shape[1] != 2:
        raise ValueError("invalid image point data format, expected Nx2")
    if robot_points.ndim != 2 or robot_points.shape[1] != 2:
        raise ValueError("invalid arm-plane point data format, expected Nx2")
    if image_points.shape[0] != robot_points.shape[0]:
        raise ValueError("image point and arm-plane point counts do not match")
    if image_points.shape[0] < 4:
        raise ValueError("not enough calibration points, at least 4 required")

    homography_matrix, inlier_mask = cv2.findHomography(
        image_points,
        robot_points,
        method=cv2.RANSAC,
        ransacReprojThreshold=float(ransac_threshold),
        maxIters=int(max_iters),
        confidence=float(confidence),
    )
    if homography_matrix is None or inlier_mask is None:
        raise RuntimeError("failed to compute the homography")
    return homography_matrix.astype(np.float32), inlier_mask.reshape(-1).astype(bool)


def compute_reprojection_errors(homography_matrix: np.ndarray, image_points: np.ndarray, robot_points: np.ndarray) -> np.ndarray:
    """Per-point reprojection error: Euclidean distance (metres) between mapped arm point and measured arm point."""
    projected_points = np.array(
        [image_to_robot_xy(homography_matrix, point) for point in image_points],
        dtype=np.float32,
    )
    return np.linalg.norm(projected_points - robot_points, axis=1)


def format_report(homography_matrix: np.ndarray, image_points: np.ndarray, robot_points: np.ndarray,
                  inlier_mask: np.ndarray) -> str:
    """Format the fit as a human-readable report (including a ready-to-paste manifest YAML block)."""
    errors = compute_reprojection_errors(homography_matrix, image_points, robot_points)
    inlier_errors = errors[inlier_mask]
    lines = [
        f"Total points: {len(image_points)}",
        f"RANSAC inliers: {int(inlier_mask.sum())}",
        f"Mean error over all points: {float(errors.mean()):.6f} m / max {float(errors.max()):.6f} m",
    ]
    if len(inlier_errors) > 0:
        lines.append(f"Mean inlier error: {float(inlier_errors.mean()):.6f} m"
                     f" / max {float(inlier_errors.max()):.6f} m")
    lines.append("Homography matrix:")
    lines.append(str(homography_matrix))
    lines.append("")
    lines.append("Copy into robonix_manifest.yaml and robonix_manifest.local.yaml"
                 " (under skill: name: jaka):")
    lines.append(format_manifest_yaml(homography_matrix))
    return "\n".join(lines)


def format_manifest_yaml(homography_matrix: np.ndarray) -> str:
    """Generate a ready-to-paste YAML block (6-space key / 8-space list items, matching skill: jaka nesting)."""
    rows = "\n".join(
        "        - [" + ", ".join(repr(float(v)) for v in row) + "]"
        for row in np.asarray(homography_matrix, dtype=np.float64)
    )
    return "      homography_matrix:\n" + rows
