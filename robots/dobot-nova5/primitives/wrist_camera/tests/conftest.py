# SPDX-License-Identifier: MulanPSL-2.0
import pytest
from handeye.workflow import digest, save_json


@pytest.fixture
def calibration(tmp_path):
    board = {"inner_corners": [9, 6], "square_size_mm": 25, "top_left_black": True,
             "print_size_verified": True}
    camera = {"backend": "orbbec", "width": 8, "height": 6, "fps": 15, "format": "BGR"}
    config = {
        "camera": camera, "board": board, "robot": {},
        "tcp": {"flange_to_tcp_mm_deg": [0, 0, 174, 0, 0, 0]},
        "validation": {"board_max_rms_px": 1, "intrinsics_max_rms_px": 1,
                       "handeye_translation_rms_mm": 3, "handeye_rotation_rms_deg": 1},
        "files": {"intrinsics": "k.json", "handeye": "hand.json", "plane": "plane.json"},
    }
    save_json(tmp_path / "config.json", config)
    save_json(tmp_path / "k.json", {
        "board": board, "image_size": [8, 6], "rms": 0.2,
        "camera_identity": dict(camera, name="Orbbec Gemini 336L", serial="test"),
        "K": [[6, 0, 4], [0, 6, 3], [0, 0, 1]], "dist": [0.1, 0, 0, 0, 0],
    })
    save_json(tmp_path / "hand.json", {
        "intrinsics_sha256": digest(tmp_path / "k.json"), "quality_passed": True,
        "T_flange_camera": [[1, 0, 0, 10], [0, 1, 0, 0], [0, 0, 1, 2], [0, 0, 0, 1]],
        "metrics": {"board_position_rms_mm": 0.2, "board_rotation_rms_deg": 0.1},
        "views": [{"reprojection_rms_px": 0.1}],
    })
    save_json(tmp_path / "plane.json", {
        "handeye_sha256": digest(tmp_path / "hand.json"), "normal": [0, 0, 1],
        "offset_mm": 0, "quality": {"reprojection_rms_px": 0.2},
    })
    return tmp_path / "config.json"
