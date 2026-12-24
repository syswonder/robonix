#!/usr/bin/env python3
"""Convert calibration .npy artifacts into the deployment calibration.json.

Reads artifacts/2d_homography.npy (pixel -> robot XY, metres) and the
intrinsics .npy files, then updates the existing config/grasp/calibration.json
template. Metadata that depends on the calibration (camera_key, valid pixel
polygon) is updated or refused instead of being silently carried over.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import yaml

TOOL_DIR = Path(__file__).resolve().parent
DEPLOY_DIR = TOOL_DIR.parent.parent


def normalize_dist_coeffs(values: np.ndarray) -> list[float]:
    coeffs = np.asarray(values, dtype=np.float64).reshape(-1)
    if coeffs.size == 5:
        coeffs = np.concatenate([coeffs, np.zeros(3)])
    elif coeffs.size != 8:
        raise ValueError(
            f"dist_coeffs must contain 5 or 8 coefficients, got {coeffs.size}"
        )
    return [float(v) for v in coeffs]


def default_z_mm() -> float:
    with open(TOOL_DIR / "config.yaml", "r", encoding="utf-8") as handle:
        config = yaml.safe_load(handle)
    return float(config["default_desktop_height"]) * 1000.0


def _robot_points_for(
    image_points: np.ndarray, image_path: Path, artifacts_dir: Path
) -> np.ndarray | None:
    """Pick the point file written together with the image points.

    Both `2d_robot_points.npy` (board mode) and `2d_end_poses.npy` (point
    mode) may be left in artifacts/. Pair image points with the candidate
    whose mtime is closest, so a stale file from the other mode is not used.
    """
    candidates = []
    for path in (
        artifacts_dir / "2d_robot_points.npy",
        artifacts_dir / "2d_end_poses.npy",
    ):
        if not path.exists():
            continue
        points = np.load(path).astype(np.float64)
        if points.ndim != 2 or points.shape[1] < 2:
            continue
        if points.shape[0] != len(image_points):
            continue
        age_gap = abs(path.stat().st_mtime - image_path.stat().st_mtime)
        candidates.append((age_gap, path.name, points[:, :2]))
    if not candidates:
        return None
    return min(candidates, key=lambda item: item[0])[2]


def max_error_mm(homography: np.ndarray, artifacts_dir: Path) -> tuple[float | None, str]:
    image_path = artifacts_dir / "2d_image_points.npy"
    if not image_path.exists():
        return None, "2d_image_points.npy missing"
    image_points = np.load(image_path).astype(np.float64)
    robot_points = _robot_points_for(image_points, image_path, artifacts_dir)
    if robot_points is None:
        return None, "no matching robot point file"
    homogeneous = np.column_stack([image_points, np.ones(len(image_points))])
    projected = (homography @ homogeneous.T).T
    projected = projected[:, :2] / projected[:, 2:3]
    errors = np.linalg.norm(projected - robot_points, axis=1)
    try:
        import cv2
    except ImportError:
        pass
    else:
        _, mask = cv2.findHomography(
            image_points.astype(np.float32),
            robot_points.astype(np.float32),
            cv2.RANSAC,
            5.0,
        )
        if mask is not None and mask.size == errors.size and mask.any():
            errors = errors[mask.reshape(-1).astype(bool)]
    return round(float(errors.max()) * 1000.0, 3), ""


def _same_matrix(left: np.ndarray, right: np.ndarray) -> bool:
    return left.shape == right.shape and bool(
        np.allclose(left, right, rtol=0.0, atol=1e-9)
    )


def remap_valid_polygon(
    polygon, old_h_mm, new_h_mm: np.ndarray, image_size
) -> list[list[float]]:
    """Keep the same robot-space valid region, expressed in new pixels."""
    old_h = np.asarray(old_h_mm, dtype=np.float64)
    inverse_new = np.linalg.inv(new_h_mm)
    remapped = []
    for pixel in polygon:
        homogeneous = old_h @ [float(pixel[0]), float(pixel[1]), 1.0]
        if abs(homogeneous[2]) < 1e-12:
            raise SystemExit("cannot map the old valid_pixel_polygon back to the robot plane")
        xy = homogeneous[:2] / homogeneous[2]
        homogeneous = inverse_new @ [float(xy[0]), float(xy[1]), 1.0]
        if abs(homogeneous[2]) < 1e-12:
            raise SystemExit("cannot map the valid region back to pixel coordinates with the new homography")
        uv = homogeneous[:2] / homogeneous[2]
        if not np.isfinite(uv).all():
            raise SystemExit("remapped valid_pixel_polygon contains non-finite values")
        remapped.append([float(uv[0]), float(uv[1])])
    if image_size:
        width, height = image_size
        if any(
            not (0 <= u < width and 0 <= v < height) for u, v in remapped
        ):
            raise SystemExit(
                "remapped valid_pixel_polygon is outside the image bounds; check the calibration or image_size"
            )
    return remapped


def manifest_expected_camera_key() -> str | None:
    manifest = DEPLOY_DIR / "robonix_manifest.yaml"
    try:
        document = yaml.safe_load(manifest.read_text(encoding="utf-8"))
        for entry in document.get("primitive", []):
            if entry.get("name") == "orbbec_camera":
                return (entry.get("config") or {}).get("expected_camera_key")
    except (OSError, yaml.YAMLError, AttributeError):
        return None
    return None


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Update the deployed calibration.json from calibration .npy artifacts"
    )
    parser.add_argument(
        "--homography",
        type=Path,
        default=TOOL_DIR / "artifacts" / "2d_homography.npy",
        help="pixel -> robot XY homography (metres)",
    )
    parser.add_argument(
        "--camera-matrix",
        type=Path,
        default=TOOL_DIR / "intrinsics-data" / "camera_matrix.npy",
        help="camera intrinsics K (3x3)",
    )
    parser.add_argument(
        "--dist-coeffs",
        type=Path,
        default=TOOL_DIR / "intrinsics-data" / "dist_coeffs.npy",
        help="camera distortion coefficients (5 or 8; output is always 8)",
    )
    parser.add_argument(
        "--template",
        type=Path,
        default=DEPLOY_DIR / "config" / "grasp" / "calibration.json",
        help="existing calibration.json providing metadata such as camera_key/orientation/polygon",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="output path (defaults to overwriting --template)",
    )
    parser.add_argument(
        "--camera-key",
        default="",
        help="camera device fingerprint (the actual value from the camera activation failure); required when the camera is swapped or intrinsics change",
    )
    parser.add_argument(
        "--image-size",
        nargs=2,
        type=int,
        metavar=("WIDTH", "HEIGHT"),
        default=None,
        help="camera resolution; used to update image_size and camera.width/height when the resolution changes",
    )
    parser.add_argument(
        "--max-error-mm",
        type=float,
        default=10.0,
        help="max reprojection error threshold (mm); default 10 mm, aligned with the tabletop profile",
    )
    args = parser.parse_args()

    if not args.template.exists():
        raise SystemExit(f"template not found: {args.template}")
    calibration = json.loads(args.template.read_text(encoding="utf-8"))

    homography = np.load(args.homography).astype(np.float64)
    if homography.shape != (3, 3):
        raise SystemExit(f"homography must be 3x3, got {homography.shape}")
    camera_matrix = np.load(args.camera_matrix).astype(np.float64)
    if camera_matrix.shape != (3, 3):
        raise SystemExit(f"camera_matrix must be 3x3, got {camera_matrix.shape}")
    dist_coeffs = normalize_dist_coeffs(np.load(args.dist_coeffs))

    old_camera = calibration.get("camera") or {}
    old_k = np.asarray(old_camera.get("K"), dtype=np.float64)
    old_d = (
        np.asarray(normalize_dist_coeffs(np.asarray(old_camera["D"])), dtype=np.float64)
        if old_camera.get("D") is not None
        else np.zeros(8)
    )
    intrinsics_changed = not _same_matrix(old_k, camera_matrix) or not _same_matrix(
        old_d, np.asarray(dist_coeffs, dtype=np.float64)
    )
    if args.camera_key:
        calibration["camera_key"] = args.camera_key
    elif intrinsics_changed:
        raise SystemExit(
            "camera K/D changed but calibration camera_key was not updated. "
            "Read the actual fingerprint from the camera activation error "
            "(or camera_key in calibrated_snapshot metadata) and rerun with "
            "--camera-key <sha256>; update robonix_manifest.yaml "
            "expected_camera_key to the same value."
        )
    elif not calibration.get("camera_key"):
        raise SystemExit("calibration template has no camera_key")
    else:
        print(
            "camera_key unchanged; if the camera hardware/serial was replaced, "
            "rerun with --camera-key from the activation error."
        )

    if args.image_size:
        width, height = args.image_size
        calibration["image_size"] = [width, height]
        calibration.setdefault("camera", {})["width"] = width
        calibration["camera"]["height"] = height

    calibration.setdefault("camera", {})["K"] = camera_matrix.tolist()
    calibration["camera"]["D"] = dist_coeffs
    new_h_mm = np.diag([1000.0, 1000.0, 1.0]) @ homography
    old_pixel_to_xy = calibration.get("pixel_to_xy")
    old_polygon = calibration.get("valid_pixel_polygon")
    if old_polygon and old_pixel_to_xy is not None:
        old_h_mm = np.asarray(old_pixel_to_xy, dtype=np.float64)
        if old_h_mm.shape == (3, 3) and not _same_matrix(old_h_mm, new_h_mm):
            calibration["valid_pixel_polygon"] = remap_valid_polygon(
                old_polygon, old_h_mm, new_h_mm, calibration.get("image_size")
            )
            print("remapped valid_pixel_polygon to the new homography")
    calibration["pixel_to_xy"] = new_h_mm.tolist()
    calibration["z_mm"] = default_z_mm()

    error, reason = max_error_mm(homography, args.homography.parent)
    if error is None:
        calibration["accepted"] = False
        print(
            f"WARNING: could not recompute max_error_mm ({reason}); "
            "accepted set false until the calibration is verified",
            file=sys.stderr,
        )
    else:
        calibration["max_error_mm"] = error
        calibration["accepted"] = error <= args.max_error_mm
        print(
            f"max_error_mm={error} (threshold {args.max_error_mm}) "
            f"accepted={calibration['accepted']}"
        )

    output = args.output or args.template
    output.write_text(
        json.dumps(calibration, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(f"wrote {output}")

    camera_key = calibration.get("camera_key")
    expected = manifest_expected_camera_key()
    if expected and camera_key != expected:
        print(
            "WARNING: robonix_manifest.yaml expected_camera_key != "
            f"calibration camera_key ({expected} != {camera_key}); update the manifest",
            file=sys.stderr,
        )


if __name__ == "__main__":
    main()
