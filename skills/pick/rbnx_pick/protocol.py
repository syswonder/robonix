"""Explicit absence values for placement without a visual target."""


def empty_observation():
    return {
        "observation_id": "",
        "frame_id": "",
        "camera_provider_id": "",
        "camera_key": "",
        "calibration_id": "",
        "capture_stamp": 0.0,
        "capture_time_uncertainty_s": 0.0,
        "image_size": [],
        "depth_valid": False,
        "camera_matrix": [],
        "base_from_camera": [],
        "depth_encoding": "",
        "depth_base64": "",
        "depth_stamp": 0.0,
    }


def empty_detection():
    return {
        "detection_id": "",
        "label": "",
        "confidence": 0.0,
        "source": "",
        "grasp_geometry": "",
        "bbox_xyxy": [],
        "top_corners_px": [],
        "side_points_px": [],
        "orientation_valid": False,
        "orientation_ambiguous": False,
        "position_valid": False,
        "position_base_m": [],
        "position_frame_id": "",
    }
