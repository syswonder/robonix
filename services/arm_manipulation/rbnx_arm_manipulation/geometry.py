"""Calibrated planar geometry. No hardware or model calls."""

from __future__ import annotations

import math

import cv2
import numpy as np


def finite_vector(value, size, name):
    raw = np.asarray(value, dtype=object)
    if any(
        isinstance(item, (bool, np.bool_))
        or not isinstance(item, (int, float, np.integer, np.floating))
        for item in raw.flat
    ):
        raise ValueError(f"{name} must contain {size} finite numbers")
    array = np.asarray(value, dtype=float)
    if array.shape != (size,) or not np.isfinite(array).all():
        raise ValueError(f"{name} must contain {size} finite numbers")
    return array


def detection_features(detection):
    if detection["grasp_geometry"] == "bbox":
        x0, y0, x1, y1 = detection["bbox_xyxy"]
        return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], float)
    return np.asarray(
        detection.get("top_corners_px", detection.get("side_points_px")), float
    )


def map_pixel(calibration, point, inside=True):
    p = finite_vector(point, 2, "pixel")
    if (
        inside
        and cv2.pointPolygonTest(
            np.asarray(calibration["valid_pixel_polygon"], np.float32), tuple(p), False
        )
        < 0
    ):
        raise ValueError("Target is outside calibration coverage; move it into the calibrated region and detect again")
    H = np.asarray(calibration["pixel_to_xy"], float)
    if H.shape != (3, 3) or not np.isfinite(H).all():
        raise ValueError("Invalid calibration matrix")
    mapped = H @ [*p, 1.0]
    if not np.isfinite(mapped).all() or abs(mapped[2]) < 1e-9:
        raise ValueError("Unstable pixel mapping")
    return mapped[:2] / mapped[2]


def ordered_rectangle(points, width, height):
    points = np.asarray(points, dtype=float)
    if points.shape != (4, 2) or not np.isfinite(points).all():
        raise ValueError("Detection must contain four top-surface rectangle corners")
    if (
        (points < 0).any()
        or (points[:, 0] >= width).any()
        or (points[:, 1] >= height).any()
    ):
        raise ValueError("Detected corners are outside the source image")
    hull = cv2.convexHull(points.astype(np.float32)).reshape(-1, 2)
    if len(hull) != 4 or cv2.contourArea(hull) < 16:
        raise ValueError("Top corners are degenerate or do not form a convex quadrilateral")
    return hull.astype(float)


def center_of_face(points):
    # Intersection of diagonals: unlike bounding-box centre, correct for a
    # projectively imaged planar rectangle.
    a, b, c, d = np.asarray(points, float)
    t, _ = np.linalg.solve(np.column_stack((c - a, b - d)), b - a)
    return a + t * (c - a)


def pixel_pair(points, width, height):
    points = np.asarray(points, dtype=float)
    if points.shape != (2, 2) or not np.isfinite(points).all():
        raise ValueError("Side grasp requires two valid pixels on the same cross section")
    if (
        (points < 0).any()
        or (points[:, 0] >= width).any()
        or (points[:, 1] >= height).any()
    ):
        raise ValueError("Side grasp pixels are outside the source image")
    if np.linalg.norm(points[1] - points[0]) < 2:
        raise ValueError("Side grasp pixels are too close")
    return points


def equivalent_yaw(axis, offset_deg, reference_deg):
    yaw = math.degrees(math.atan2(axis[1], axis[0])) - offset_deg
    # Two-finger closure is symmetric under 180 degrees.
    distance = (yaw - reference_deg + 90) % 180 - 90
    return abs(distance), (reference_deg + distance + 180) % 360 - 180


def side_grasp_geometry(calibration, points, yaw_offset_deg, reference_yaw_deg):
    # Map both sides first so that perspective does not shift the midpoint.
    world = np.asarray([map_pixel(calibration, point) for point in points])
    axis = world[1] - world[0]
    width_mm = float(np.linalg.norm(axis))
    if not 2 <= width_mm <= 200:
        raise ValueError(f"Invalid estimated side grasp width ({width_mm:.1f} mm)")
    xy = np.mean(world, axis=0)
    h_inv = np.linalg.inv(np.asarray(calibration["pixel_to_xy"], float))
    pixel = h_inv @ [*xy, 1.0]
    if not np.isfinite(pixel).all() or abs(pixel[2]) < 1e-9:
        raise ValueError("Unstable side grasp centre projection")
    center = pixel[:2] / pixel[2]
    map_pixel(calibration, center)
    _, yaw = equivalent_yaw(axis, yaw_offset_deg, reference_yaw_deg)
    return dict(
        center_pixel=center.tolist(),
        xy_mm=xy.tolist(),
        closing_axis_pixels=points.tolist(),
        closing_axis_xy=(axis / width_mm).tolist(),
        closing_width_mm=width_mm,
        yaw_deg=yaw,
        jaw_axis_offset_deg=yaw_offset_deg,
    )


def target_geometry(
    calibration,
    corners,
    width,
    height,
    yaw_offset_deg=0.0,
    reference_yaw_deg=0.0,
    square_ratio=1.12,
):
    corners = ordered_rectangle(corners, width, height)
    center = center_of_face(corners)
    xy = map_pixel(calibration, center)
    # Only the commanded centre must be inside the calibrated polygon. A
    # face can straddle its boundary; edge points are used locally for yaw,
    # never as commanded robot positions.
    world = np.asarray([map_pixel(calibration, p, inside=False) for p in corners])
    H = np.asarray(calibration["pixel_to_xy"], float)
    denominators = np.column_stack((corners, np.ones(4))) @ H[2]
    if np.min(denominators) * np.max(denominators) <= 0:
        raise ValueError("Object top surface crosses the mapping line at infinity")
    # Opposite-edge midpoints define the two closing axes in ROBOT space.
    axes = [
        (world[1] + world[2] - world[0] - world[3]) / 2,
        (world[2] + world[3] - world[0] - world[1]) / 2,
    ]
    lengths = [float(np.linalg.norm(v)) for v in axes]
    if min(lengths) < 2 or max(lengths) > 200:
        raise ValueError(f"Invalid estimated object dimensions ({lengths} mm); check top-surface corners and calibration")
    square = max(lengths) / min(lengths) <= square_ratio
    indices = [0, 1] if square else [int(np.argmin(lengths))]
    _, yaw, axis = min(
        (*equivalent_yaw(axes[i], yaw_offset_deg, reference_yaw_deg), i)
        for i in indices
    )
    return dict(
        center_pixel=center.tolist(),
        xy_mm=xy.tolist(),
        corners_pixel=corners.tolist(),
        corners_xy_mm=world.tolist(),
        dimensions_mm=lengths,
        square_ambiguous=square,
        closing_axis_xy=(axes[axis] / np.linalg.norm(axes[axis])).tolist(),
        closing_width_mm=lengths[axis],
        yaw_deg=yaw,
        jaw_axis_offset_deg=yaw_offset_deg,
    )
