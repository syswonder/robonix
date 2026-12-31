# SPDX-License-Identifier: MulanPSL-2.0
import numpy as np
import pytest

from handeye.geometry import pose_to_transform
from pick_return.workspace import check_target, pick_area


@pytest.fixture
def setup():
    board = pose_to_transform([500, -50, 0, 0, 0, 45])
    return dict(board=dict(inner_corners=[9, 6], square_size_mm=25, print_size_verified=True),
                _plane=dict(normal=[0, 0, 1], offset_mm=0, T_base_board=board.tolist()),
                motion=dict(workspace_min_mm=[200, -100, -100], workspace_max_mm=[800, 300, 600]))


def test_rotated_board_uses_outer_squares_and_excludes_bounding_box_corners(setup):
    area = pick_area(setup, {"allowed_xy_mm": "board"})
    rot = np.asarray(setup["_plane"]["T_base_board"])[:2, :2]
    for point in ((-24, -24), (224, 149), (150, 45)):
        check_target(setup, area, rot @ point + [500, -50])
    for point in ((-26, 0), (226, 100), (30, 151), (170, -26)):
        with pytest.raises(ValueError, match="outside configured work area"):
            check_target(setup, area, rot @ point + [500, -50])


def test_board_does_not_expand_arm_motion(setup):
    setup["motion"].update(tcp_workspace_min_mm=[450, -40, 0], tcp_workspace_max_mm=[600, 50, 300])
    area = pick_area(setup, {"allowed_xy_mm": "board"})
    with pytest.raises(ValueError, match="TCP workspace"):
        check_target(setup, area, [500, -50])


def test_inset_applies_to_the_whole_footprint(setup):
    area = pick_area(setup, {"allowed_xy_mm": "board", "board_inset_mm": 25})
    with pytest.raises(ValueError, match="outside configured work area"):
        check_target(setup, area, [500, 0], [[500, -55], [510, -10], [500, 10], [490, -10]])


@pytest.mark.parametrize("bad", [-1, True, 87.5, float("nan"), float("inf")])
def test_invalid_margin(setup, bad):
    with pytest.raises(ValueError):
        pick_area(setup, {"allowed_xy_mm": "board", "board_inset_mm": bad})


def test_inconsistent_plane(setup):
    setup["_plane"]["offset_mm"] = 1
    with pytest.raises(ValueError, match="disagrees"):
        pick_area(setup, {"allowed_xy_mm": "board"})
