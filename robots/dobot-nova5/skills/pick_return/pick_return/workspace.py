# SPDX-License-Identifier: MulanPSL-2.0
"""Tabletop targets in the calibrated base frame."""
import math

import numpy as np

from handeye.calibration import object_points
from handeye.geometry import validate_transform
from handeye.workflow import require_board, workspace_bounds


def pick_area(config, settings):
    region = settings["allowed_xy_mm"]
    if region != "board":
        limits = np.asarray(region)
        if (limits.shape != (2, 2) or limits.dtype.kind not in "iuf" or not np.all(np.isfinite(limits))
                or not np.all(limits[:, 0] < limits[:, 1])):
            raise ValueError("allowed_xy_mm requires board or increasing X and Y bounds")
        low, high = workspace_bounds(config, tcp=True)
        if np.any(limits[:, 0] < low[:2]) or np.any(limits[:, 1] > high[:2]):
            raise ValueError("allowed_xy_mm extends outside the configured workspace")
        return limits, None

    require_board(config)
    plane = config["_plane"]
    board = validate_transform(plane["T_base_board"])
    normal = np.asarray(plane["normal"])
    if (normal[2] < .95 or not np.allclose(np.cross(board[:3, 2], normal), 0, atol=1e-6)
            or not np.isclose(normal @ board[:3, 3] + plane["offset_mm"],
                              plane.get("surface_offset_mm", 0), atol=1e-5, rtol=0)):
        raise ValueError("Board frame disagrees with the work plane")
    # The first inner corner is one square in from the printed edges.
    square = float(config["board"]["square_size_mm"])
    last = object_points(config["board"])[-1, :2].astype(float)
    inset = settings.get("board_inset_mm", 0)
    if type(inset) not in (int, float) or not math.isfinite(inset) or inset < 0:
        raise ValueError("Expected a nonnegative board_inset_mm")
    limits = np.column_stack((np.full(2, inset - square), last + square - inset))
    if np.any(limits[:, 0] >= limits[:, 1]):
        raise ValueError("No usable board remains after the inset")
    return limits, board


def check_target(config, area, xy, footprint=None):
    xy = np.asarray(xy, dtype=float)
    low, high = workspace_bounds(config, tcp=True)
    if (xy.shape != (2,) or not np.all(np.isfinite(xy))
            or np.any(xy < low[:2]) or np.any(xy > high[:2])):
        raise ValueError("Target outside TCP workspace")
    limits, board = area
    points = xy[None, :]
    if board is not None:
        if footprint is not None:
            points = np.vstack((points, footprint))
        # The descent follows base Z. Invert the printed plane's XY projection.
        points = np.linalg.solve(board[:2, :2], (points - board[:2, 3]).T).T
    if (not np.all(np.isfinite(points)) or np.any(points < limits[:, 0])
            or np.any(points > limits[:, 1])):
        raise ValueError(f"Target {xy.tolist()} outside configured work area")
