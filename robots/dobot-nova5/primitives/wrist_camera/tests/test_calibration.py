# SPDX-License-Identifier: MulanPSL-2.0
import pytest
from handeye.workflow import digest, read_json, save_json

from wrist_rgb.calibration import load_calibration


@pytest.mark.parametrize("file, field, value, message", [
    ("config", "board.print_size_verified", False, "Measure"),
    ("config", "board.square_size_mm", 26, "geometry"),
    ("config", "camera.width", 16, "resolution"),
    ("config", "camera.fps", 30, "profile"),
    ("config", "camera.serial", "other", "Gemini"),
    ("config", "camera.backend", "opencv", "Gemini"),
    ("config", "validation.board_max_rms_px", 0, "limits"),
    ("config", "validation.intrinsics_max_rms_px", 0.1, "reprojection"),
    ("config", "validation.handeye_translation_rms_mm", 0.1, "quality limit"),
    ("k", "dist", [0], "dist"),
    ("k", "K", [[0, 0, 4], [0, 6, 3], [0, 0, 1]], "focal"),
    ("k", "camera_identity.name", "Gemini 335", "Gemini"),
    ("k", "rms", 0.3, "different intrinsics"),
    ("hand", "quality_passed", False, "quality gates"),
    ("hand", "T_flange_camera", [[1]], "4x4"),
    ("hand", "views", [{"reprojection_rms_px": 2}], "reprojection"),
    ("hand", "metrics.board_rotation_rms_deg", 0.3, "different hand-eye"),
    ("plane", "normal", [0, 0, 2], "unit normal"),
    ("plane", "quality.reprojection_rms_px", -1, "negative"),
])
def test_reject_invalid_chain(calibration, file, field, value, message):
    path = calibration.with_name(file + ".json")
    data = read_json(path)
    parts = field.split(".")
    target = data if len(parts) == 1 else data[parts[0]]
    target[parts[-1]] = value
    save_json(path, data)
    if file == "k" and field != "rms":
        # Keep provenance valid so the lens and profile checks must reject the input.
        for name, key in (("hand", "intrinsics_sha256"), ("plane", "handeye_sha256")):
            following = path.with_name(name + ".json")
            save_json(following, {**read_json(following), key: digest(path)})
            path = following
    with pytest.raises(ValueError, match=message):
        load_calibration(calibration)


def test_camera_identity_is_independent_of_the_field_report(calibration):
    *_, signature = load_calibration(calibration)
    save_json(calibration.parent / "calibrations/validation.json", {"setup_sha256": "obsolete"})
    assert load_calibration(calibration)[-1] == signature
    config = read_json(calibration)
    config["tcp"]["flange_to_tcp_mm_deg"][2] += 1
    save_json(calibration, config)
    assert load_calibration(calibration)[-1][1] != signature[1]


@pytest.mark.parametrize("name", ["config.json", "k.json", "hand.json", "plane.json"])
def test_reject_writable_calibration_file(calibration, name):
    calibration.with_name(name).chmod(0o666)
    with pytest.raises(ValueError, match="trusted"):
        load_calibration(calibration)
