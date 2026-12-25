# SPDX-License-Identifier: MulanPSL-2.0
"""Pure computation for D1 EDU planar calibration; no hardware imports."""
from pathlib import Path
from datetime import datetime
import json
import numpy as np
import cv2


def project(H, pixels):
    p = np.asarray(pixels, dtype=float).reshape(-1, 2)
    q = np.column_stack((p, np.ones(len(p)))) @ np.asarray(H).T
    if not np.isfinite(q).all() or np.any(np.abs(q[:, 2]) < 1e-10):
        raise ValueError("Projection is non-finite or at the homography horizon")
    return q[:, :2] / q[:, 2:3]


def fit(pixels, world):
    p, w = np.asarray(pixels, float), np.asarray(world, float)
    if p.ndim != 2 or p.shape[1] != 2 or w.shape != (len(p), 3) or len(p) < 6:
        raise ValueError("Need at least 6 corresponding pixel (N,2), world (N,3) points")
    if not np.isfinite(p).all() or not np.isfinite(w).all():
        raise ValueError("Points must be finite")
    for pts in (p, w[:, :2]):
        if len(np.unique(pts, axis=0)) != len(pts):
            raise ValueError("Duplicate calibration points")
        s = np.linalg.svd(pts - pts.mean(axis=0), compute_uv=False)
        if s[1] < 1e-3 * s[0] or s[0] < 1e-9:
            raise ValueError("Points are collinear or poorly spread")
    H, _ = cv2.findHomography(p, w[:, :2], method=0)
    if H is None or not np.isfinite(H).all() or np.linalg.matrix_rank(H) < 3:
        raise ValueError("Cannot solve a valid homography")
    errors = np.linalg.norm(project(H, p) - w[:, :2], axis=1) * 1000
    plane = np.linalg.lstsq(np.column_stack((w[:, :2], np.ones(len(w)))), w[:, 2], rcond=None)[0]
    return H, plane, errors


def save(path, pixels, world, metadata, max_error_mm=10.0):
    head = np.asarray(metadata['head_rad'], dtype=float)
    if head.shape != (2,) or not np.isfinite(head).all():
        raise ValueError('Expected finite head yaw/pitch in radians')
    H, plane, errors = fit(pixels, world)
    if errors.max() > max_error_mm:
        raise ValueError(f"Maximum training error {errors.max():.2f} mm exceeds {max_error_mm:g}; inspect points")
    path = Path(path)
    if path.suffix != '.npz':
        raise ValueError("Calibration output must end in .npz")
    path.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive creation: never overwrite an existing calibration or backup.
    if path.exists() or path.with_suffix('.head.json').exists():
        path = path.with_name(path.stem + '.' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.npz')
    with path.open('xb') as f:
        np.savez(f, H=H, plane=plane, pixel_pts=np.asarray(pixels), world_pts=np.asarray(world),
                 head_yaw=metadata['head_rad'][0], head_pitch=metadata['head_rad'][1],
                 mean_err_mm=errors.mean(), max_err_mm=errors.max(),
                 metadata_json=json.dumps(metadata, ensure_ascii=False))
    head_path = path.with_suffix('.head.json')
    head_info = dict(
        calibration_file=path.name,
        source='Measured head joint angles when H locked the calibration view',
        yaw_deg=float(np.rad2deg(head[0])), pitch_deg=float(np.rad2deg(head[1])),
        yaw_rad=float(head[0]), pitch_rad=float(head[1]),
        note='Use these angles to reproduce the calibration view. This file does not move the robot.',
    )
    try:
        with head_path.open('x', encoding='utf-8') as f:
            json.dump(head_info, f, ensure_ascii=False, indent=2)
            f.write('\n')
    except OSError as e:
        raise OSError(f'Calibration saved to {path} (including head angles), but head summary failed: {e}') from e
    return path, errors


def load(path):
    with np.load(path, allow_pickle=False) as d:
        H = d['H'].copy()
        p, w = d['pixel_pts'].copy(), d['world_pts'].copy()
        meta = json.loads(str(d['metadata_json']))
        plane = d['plane'].copy()
    if H.shape != (3, 3) or plane.shape != (3,) or not np.isfinite(H).all() or not np.isfinite(plane).all():
        raise ValueError("Invalid calibration geometry")
    if meta.get('schema') != 'd1_edu_planar_v1' or meta.get('frame') != 'link0':
        raise ValueError("Expected an EDU calibration with explicit link0 metadata")
    project(H, p)
    return H, plane, p, w, meta


def inside(pixels, point):
    hull = cv2.convexHull(np.asarray(pixels, np.float32))
    return cv2.pointPolygonTest(hull, tuple(map(float, point)), False) >= 0
