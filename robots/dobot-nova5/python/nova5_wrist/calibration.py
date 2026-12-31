# SPDX-License-Identifier: MulanPSL-2.0
"""Check the deployed calibration chain without opening any devices."""
from pathlib import Path

from handeye.calibration import object_points
from handeye.geometry import validate_camera
from handeye.workflow import load_setup, require_board, trusted_json, validate_plane


def _check_profile(camera, identity):
    serial = identity["serial"]
    if (camera["backend"] != "orbbec" or identity["backend"] != "orbbec"
            or "Gemini 336L" not in identity["name"]
            or not isinstance(serial, str) or not serial.strip()
            or camera.get("serial") not in (None, serial)
            or camera.get("format", "MJPG") != identity["format"]):
        raise ValueError("Expected the calibrated Orbbec Gemini 336L")
    for key in ("width", "height", "fps"):
        value = camera[key]
        if type(value) is not int or value <= 0 or value != identity[key]:
            raise ValueError("Camera profile differs from calibration")


def load_calibration(path: Path, *, vision=True):
    path = Path(path)
    if not vision:
        config, signature = trusted_json(path)
        plane, plane_hash = trusted_json(path.parent / config["files"]["plane"])
        config["_plane"] = validate_plane(config, plane)
        return config, None, None, (signature, plane_hash)
    config, intrinsic, handeye, plane, identity = load_setup(path)
    require_board(config)
    object_points(config["board"])
    validate_camera(intrinsic["K"], intrinsic["dist"])
    _check_profile(config["camera"], intrinsic["camera_identity"])
    errors = [intrinsic["rms"], handeye["metrics"]["board_position_rms_mm"],
              handeye["metrics"]["board_rotation_rms_deg"], plane["quality"]["reprojection_rms_px"]]
    errors.extend(view["reprojection_rms_px"] for view in handeye["views"])
    if any(error < 0 for error in errors):
        raise ValueError("Calibration RMS cannot be negative")
    config["_plane"] = plane
    return config, intrinsic, handeye, identity
