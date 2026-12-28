#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Offline pixel-to-reference mapping; no camera, SDK controller, or motion."""
import argparse
import json
from pathlib import Path

import numpy as np

from geometry import inside, load, project


def map_pixel(calibration, pixel, camera=None, height_mm=None, shift_mm=None, *, allow_extrapolation=False):
    H, plane, pixels, _, meta = calibration
    uv = np.asarray(pixel, dtype=float)
    if uv.shape != (2,) or not np.isfinite(uv).all():
        raise ValueError('Pixel must contain two finite values')
    width, height = meta.get('width'), meta.get('height')
    if meta.get('eye') != 'left' or meta.get('image_geometry') != 'raw_left_eye' or width != 640 or height != 480:
        raise ValueError('Expected calibration metadata for the raw 640x480 left eye')
    if not (0 <= uv[0] < width and 0 <= uv[1] < height):
        raise ValueError('Pixel outside calibration image')
    if not allow_extrapolation and not inside(pixels, uv):
        raise ValueError('Pixel outside calibration sample hull; extrapolation refused')
    xy = project(H, [uv])[0]
    recorded = np.r_[xy, plane @ np.r_[xy, 1.]]
    result = {'pixel_xy': uv.tolist(), 'recorded_reference_xyz_m': recorded.tolist(),
              'note': 'Reference point from calibration, not necessarily physical table or grasp center.'}
    if camera is None:
        return result
    camera = np.asarray(camera, dtype=float)
    shift = np.asarray(shift_mm, dtype=float) / 1000.0
    if camera.shape != (3,) or shift.shape != (3,) or not np.isfinite(camera).all() or not np.isfinite(shift).all():
        raise ValueError('Camera and reference shift must each contain three finite values')
    if not np.isfinite(height_mm) or abs(height_mm) > 200:
        raise ValueError('Point height must be finite and within +/-200 mm')
    surface = recorded + shift
    normal = np.array([-plane[0], -plane[1], 1.0])
    denominator = float(normal @ (surface - camera))
    if abs(denominator) < .02:
        raise ValueError('Camera too close to reference plane')
    t = 1 + (height_mm / 1000.0) / denominator
    if not 0 < t < 2:
        raise ValueError('Invalid ray-plane intersection')
    point = camera + t * (surface - camera)
    result.update(physical_surface_xyz_m=surface.tolist(), corrected_point_xyz_m=point.tolist(),
                  reference_equivalent_xy_m=(point - shift)[:2].tolist(),
                  point_height_mm=height_mm, ray_scale=t,
                  xy_correction_mm=((point - surface)[:2] * 1000).tolist(),
                  note='Geometry only; corrected point is not a verified grasp or motion target.')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('calibration', type=Path)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--pixel', nargs=2, type=float, metavar=('X', 'Y'))
    source.add_argument('--detections', type=Path, help='detections.json from offline_detector')
    parser.add_argument('--frame', type=int, default=0)
    parser.add_argument('--index', type=int, default=0)
    parser.add_argument('--confirm-matching-image', action='store_true', help='Confirm detection image is the calibration left-eye geometry and pose')
    parser.add_argument('--camera-xyz-m', nargs=3, type=float)
    parser.add_argument('--point-height-mm', type=float)
    parser.add_argument('--plane-shift-mm', nargs=3, type=float)
    args = parser.parse_args()
    if args.detections:
        if not args.confirm_matching_image:
            parser.error('Detection input requires --confirm-matching-image')
        if args.frame < 0 or args.index < 0:
            parser.error('Frame and index must be non-negative')
        data = json.loads(args.detections.read_text(encoding='utf-8'))
        frames = [f for f in data['frames'] if f['frame'] == args.frame]
        if len(frames) != 1 or args.index >= len(frames[0]['detections']):
            parser.error('Frame or detection index not found')
        detection = frames[0]['detections'][args.index]
        pixel = detection['center_xy']
    else:
        pixel = args.pixel
        detection = None
    geometry_args = (args.camera_xyz_m, args.point_height_mm, args.plane_shift_mm)
    if any(v is not None for v in geometry_args) and not all(v is not None for v in geometry_args):
        parser.error('Height correction requires --camera-xyz-m, --point-height-mm and --plane-shift-mm together')
    result = map_pixel(load(args.calibration), pixel, *geometry_args)
    if detection is not None:
        result['detection'] = detection
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
