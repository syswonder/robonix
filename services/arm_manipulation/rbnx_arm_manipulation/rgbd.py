"""Bounded, aligned RGB-D observation payloads in optical coordinates."""

import base64
import zlib

import cv2
import numpy as np
from .geometry import detection_features


def pack_depth(depth):
    depth = np.asarray(depth, dtype="<f4")
    if depth.ndim != 2 or depth.size > 4_194_304:
        raise ValueError("Invalid depth image dimensions")
    return base64.b64encode(zlib.compress(depth.tobytes())).decode("ascii")


def unpack_depth(payload, image_size):
    width, height = image_size
    if (
        any(isinstance(n, bool) or not isinstance(n, int) for n in (width, height))
        or not 1 <= width <= 4096
        or not 1 <= height <= 4096
        or width * height > 4_194_304
    ):
        raise ValueError("Invalid RGB-D image size")
    if (
        payload["encoding"] != "zlib-f32le"
        or payload["unit"] != "m"
        or payload["aligned_to"] != "color"
    ):
        raise ValueError("Expected color-aligned axial depth in meters")
    encoded = payload["data"]
    if not isinstance(encoded, str) or len(encoded) > 24_000_000:
        raise ValueError("Depth payload too large")
    compressed = base64.b64decode(encoded, validate=True)
    decoder = zlib.decompressobj()
    expected = width * height * 4
    data = decoder.decompress(compressed, expected + 1)
    if len(data) != expected or not decoder.eof or decoder.unused_data:
        raise ValueError("Invalid compressed depth length")
    return np.frombuffer(data, dtype="<f4").reshape(height, width)


def camera_matrix(value):
    matrix = np.asarray(value, float)
    if (
        matrix.shape != (3, 3)
        or not np.isfinite(matrix).all()
        or matrix[0, 0] <= 0
        or matrix[1, 1] <= 0
        or not np.allclose(matrix[2], [0, 0, 1])
        or abs(matrix[0, 1]) > 1e-8
        or abs(matrix[1, 0]) > 1e-8
    ):
        raise ValueError("Invalid rectified camera intrinsics")
    return matrix


def rigid_transform(value):
    matrix = np.asarray(value, float)
    if (
        matrix.shape != (4, 4)
        or not np.isfinite(matrix).all()
        or not np.allclose(matrix[3], [0, 0, 0, 1])
        or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-5)
        or not np.isclose(np.linalg.det(matrix[:3, :3]), 1, atol=1e-5)
    ):
        raise ValueError("Expected a rigid T_base_camera in meters")
    return matrix


def validate_rgbd(data, frame, calibration):
    depth = data["depth"]
    if depth["frame_id"] != frame["frame_id"]:
        raise ValueError("CALIBRATION_MISMATCH: RGB and depth frame IDs differ")
    stamp = depth["captured_at_unix_s"]
    if (
        not isinstance(stamp, (int, float))
        or not np.isfinite(stamp)
        or abs(stamp - frame["captured_at"]) > 0.03
    ):
        raise ValueError("STALE_OBSERVATION: RGB and depth are not synchronized")
    if data["processing"] != "rectified_color_optical_z":
        raise ValueError("Depth must be registered to the rectified color image")
    matrix = camera_matrix(data["intrinsics"])
    if not np.allclose(
        matrix, camera_matrix(calibration["intrinsics"]), rtol=1e-6, atol=1e-6
    ):
        raise ValueError("CALIBRATION_MISMATCH: RGB-D intrinsics differ")
    unpack_depth(depth, calibration["image_size"])
    return {
        "depth": depth,
        "intrinsics": matrix.tolist(),
        "processing": data["processing"],
    }


def backproject(pixels, depth_m, intrinsics):
    pixels = np.asarray(pixels, float)
    k = camera_matrix(intrinsics)
    return np.column_stack(
        (
            (pixels[:, 0] - k[0, 2]) * depth_m / k[0, 0],
            (pixels[:, 1] - k[1, 2]) * depth_m / k[1, 1],
            depth_m,
        )
    )


def support_plane_geometry(detection, observation, calibration, profile):
    """Use the surrounding support plane; the target itself may be curved."""
    depth = unpack_depth(observation["rgbd"]["depth"], observation["image_size"])
    k = camera_matrix(observation["rgbd"]["intrinsics"])
    t = rigid_transform(calibration["T_base_camera"])
    features = detection_features(detection)
    margin = int(profile.get("support_margin_px", 35))
    if not 8 <= margin <= 200:
        raise ValueError("INVALID_CONFIG: support margin outside [8,200] pixels")
    low = np.floor(features.min(axis=0)).astype(int)
    high = np.ceil(features.max(axis=0)).astype(int)
    mask = np.zeros(depth.shape, np.uint8)
    x0, y0 = np.maximum(low - margin, 0)
    x1, y1 = np.minimum(high + margin, [depth.shape[1] - 1, depth.shape[0] - 1])
    mask[y0 : y1 + 1, x0 : x1 + 1] = 1
    x0, y0 = np.maximum(low - 5, 0)
    x1, y1 = np.minimum(high + 5, [depth.shape[1] - 1, depth.shape[0] - 1])
    mask[y0 : y1 + 1, x0 : x1 + 1] = 0
    ys, xs = np.nonzero(mask)
    values = depth[ys, xs]
    valid = (
        np.isfinite(values)
        & (values >= profile["depth_range_m"][0])
        & (values <= profile["depth_range_m"][1])
    )
    if (
        len(values) < profile["minimum_depth_points"]
        or valid.mean() < profile["minimum_valid_depth_fraction"]
    ):
        raise ValueError("INVALID_DEPTH: insufficient support-plane evidence")
    points = backproject(np.column_stack((xs[valid], ys[valid])), values[valid], k)
    points = points[:: max(1, math_ceil(len(points) / 2500))]
    points = points @ t[:3, :3].T + t[:3, 3]
    rng = np.random.default_rng(19)
    best = np.zeros(len(points), bool)
    for _ in range(90):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-9:
            continue
        inside = np.abs((points - a) @ (normal / length)) < profile["plane_tolerance_m"]
        if inside.sum() > best.sum():
            best = inside
    if best.mean() < profile["minimum_plane_inlier_fraction"]:
        raise ValueError("NO_GRASP_CANDIDATE: support plane could not be isolated")
    surface = points[best]
    origin = surface.mean(axis=0)
    _, singular, vh = np.linalg.svd(surface - origin, full_matrices=False)
    normal = vh[-1]
    if singular[1] / np.sqrt(len(surface)) < 0.001:
        raise ValueError("NO_GRASP_CANDIDATE: degenerate support plane")
    if normal @ (t[:3, 3] - origin) < 0:
        normal = -normal
    if normal[2] < np.cos(np.radians(profile["maximum_surface_tilt_deg"])):
        raise ValueError("NO_GRASP_CANDIDATE: support-plane tilt exceeds profile")
    center_px = features.mean(axis=0)
    x, y = np.rint(center_px).astype(int)
    patch = depth[max(0, y - 2) : y + 3, max(0, x - 2) : x + 3]
    good = (
        np.isfinite(patch)
        & (patch >= profile["depth_range_m"][0])
        & (patch <= profile["depth_range_m"][1])
    )
    if good.mean() < profile["minimum_valid_depth_fraction"]:
        raise ValueError("INVALID_DEPTH: target center is unmeasured")
    center_camera = backproject([center_px], [np.median(patch[good])], k)[0]
    center = t[:3, :3] @ center_camera + t[:3, 3]
    height = float((center - origin) @ normal)
    if not 0.001 <= height <= profile.get("maximum_object_height_m", 0.25):
        raise ValueError("NO_GRASP_CANDIDATE: target is not above the measured support")
    n_camera = t[:3, :3].T @ normal
    rays = backproject(features, np.ones(len(features)), k)
    denominators = rays @ n_camera
    if np.any(np.abs(denominators) < 0.05):
        raise ValueError("NO_GRASP_CANDIDATE: grazing target rays")
    vertices = (rays * ((center_camera @ n_camera) / denominators)[:, None]) @ t[
        :3, :3
    ].T + t[:3, 3]
    if len(vertices) == 4:
        a, b, c, d = vertices
        axes = [(b + c - a - d) / 2, (c + d - a - b) / 2]
    else:
        closing = vertices[1] - vertices[0]
        axes = [closing, np.cross(normal, closing)]
    lengths = np.array([np.linalg.norm(axis) for axis in axes])
    if lengths.min() < 0.002 or lengths.max() > profile["maximum_object_span_m"]:
        raise ValueError("NO_GRASP_CANDIDATE: target footprint exceeds profile")
    return {
        "surface_center_m": center.tolist(),
        "surface_normal": normal.tolist(),
        "axes": [axis.tolist() for axis in axes],
        "dimensions_m": lengths.tolist(),
        "depth_points": int(best.sum()),
        "plane_rms_m": float(np.sqrt(np.mean(((surface - origin) @ normal) ** 2))),
        "plane_inlier_fraction": float(best.mean()),
        "normal_source": "support_plane",
        "support_point_m": origin.tolist(),
        "object_height_m": height,
    }


def math_ceil(number):
    return int(np.ceil(number))


def top_surface_geometry(detection, observation, calibration, profile):
    """Fit the visible surface within the detected face, then map it into base."""
    depth = unpack_depth(observation["rgbd"]["depth"], observation["image_size"])
    k = camera_matrix(observation["rgbd"]["intrinsics"])
    t = rigid_transform(calibration["T_base_camera"])
    if detection["grasp_geometry"] != "flat_top":
        raise ValueError(
            "NO_GRASP_CANDIDATE: depth geometry currently needs a visible planar grasp face"
        )
    corners = np.asarray(detection["top_corners_px"], float)
    mask = np.zeros(depth.shape, np.uint8)
    cv2.fillConvexPoly(mask, np.rint(corners).astype(np.int32), 1)
    mask = cv2.erode(mask, np.ones((3, 3), np.uint8))
    ys, xs = np.nonzero(mask)
    if len(xs) < profile["minimum_depth_points"]:
        raise ValueError("INVALID_DEPTH: detected face has too few pixels")
    values = depth[ys, xs]
    valid = (
        np.isfinite(values)
        & (values >= profile["depth_range_m"][0])
        & (values <= profile["depth_range_m"][1])
    )
    if valid.mean() < profile["minimum_valid_depth_fraction"]:
        raise ValueError("INVALID_DEPTH: insufficient valid depth on the detected face")
    # Require the center itself to be measured, so a hole cannot resolve to the table.
    center_px = corners.mean(axis=0)
    x, y = np.rint(center_px).astype(int)
    patch = depth[max(0, y - 2) : y + 3, max(0, x - 2) : x + 3]
    center_valid = (
        np.isfinite(patch)
        & (patch >= profile["depth_range_m"][0])
        & (patch <= profile["depth_range_m"][1])
    )
    if (
        center_valid.size == 0
        or center_valid.mean() < profile["minimum_valid_depth_fraction"]
    ):
        raise ValueError("INVALID_DEPTH: target center is unmeasured")
    pixels, distances = np.column_stack((xs[valid], ys[valid])), values[valid]
    step = max(1, int(np.ceil(len(pixels) / 2500)))
    points = backproject(pixels[::step], distances[::step], k)
    if len(points) < profile["minimum_depth_points"]:
        raise ValueError("INVALID_DEPTH: insufficient surface points")
    rng = np.random.default_rng(17)
    best = np.zeros(len(points), bool)
    threshold = profile["plane_tolerance_m"]
    for _ in range(70):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        axis = np.cross(b - a, c - a)
        norm = np.linalg.norm(axis)
        if norm < 1e-10:
            continue
        mask = np.abs((points - a) @ (axis / norm)) <= threshold
        if mask.sum() > best.sum():
            best = mask
    if best.mean() < profile["minimum_plane_inlier_fraction"]:
        raise ValueError("NO_GRASP_CANDIDATE: no stable planar grasp surface")
    surface = points[best]
    origin = surface.mean(axis=0)
    _, singular, vh = np.linalg.svd(surface - origin, full_matrices=False)
    if singular[1] / np.sqrt(len(surface)) < 0.001:
        raise ValueError("NO_GRASP_CANDIDATE: surface points are degenerate")
    normal = vh[-1]
    if normal @ origin > 0:
        normal = -normal
    residual = float(np.sqrt(np.mean(((surface - origin) @ normal) ** 2)))
    if residual > threshold:
        raise ValueError("NO_GRASP_CANDIDATE: excessive surface fit error")
    # Intersect the original feature rays with the fitted surface. This preserves
    # perspective and avoids sampling foreground/background at boundary pixels.
    rays = backproject(corners, np.ones(4), k)
    denominators = rays @ normal
    if np.any(np.abs(denominators) < 0.05):
        raise ValueError("NO_GRASP_CANDIDATE: grazing observation")
    vertices = rays * ((origin @ normal) / denominators)[:, None]
    if np.any(vertices[:, 2] <= 0):
        raise ValueError("NO_GRASP_CANDIDATE: surface is behind the camera")
    vertices = vertices @ t[:3, :3].T + t[:3, 3]
    normal = t[:3, :3] @ normal
    normal /= np.linalg.norm(normal)
    if normal[2] < np.cos(np.radians(profile["maximum_surface_tilt_deg"])):
        raise ValueError("NO_GRASP_CANDIDATE: surface tilt exceeds configured limit")
    # Diagonal intersection gives the face center in its 3D plane.
    a, b, c, d = vertices
    fractions = np.linalg.lstsq(np.column_stack((c - a, b - d)), b - a, rcond=None)[0]
    if not np.all((fractions >= 0) & (fractions <= 1)):
        raise ValueError("NO_GRASP_CANDIDATE: invalid face diagonals")
    center = a + fractions[0] * (c - a)
    axes = [(b + c - a - d) / 2, (c + d - a - b) / 2]
    lengths = np.array([np.linalg.norm(axis) for axis in axes])
    if lengths.min() < 0.002 or lengths.max() > profile["maximum_object_span_m"]:
        raise ValueError("NO_GRASP_CANDIDATE: face size exceeds the profile")
    return {
        "surface_center_m": center.tolist(),
        "surface_normal": normal.tolist(),
        "axes": [axis.tolist() for axis in axes],
        "dimensions_m": lengths.tolist(),
        "depth_points": int(len(surface)),
        "plane_rms_m": residual,
        "plane_inlier_fraction": float(best.mean()),
    }
