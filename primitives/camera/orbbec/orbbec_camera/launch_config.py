# SPDX-License-Identifier: Apache-2.0
import math
import re
from pathlib import Path

import yaml

SPEC = yaml.safe_load((Path(__file__).parents[1] / "config.spec").read_text())
ROS_LAUNCH = {
    "dabai_dcw": "dabai_dcw.launch.py",
    "gemini330_series": "gemini_330_series.launch.py",
}


def normalize(raw):
    if "launch_file" in raw:
        raise ValueError("Remove launch_file and set camera_model instead")
    model = raw.get("camera_model")
    if model == "gemini2L":
        model = "gemini2l"
    profiles = SPEC["model_defaults"]
    if not isinstance(model, str) or model not in profiles:
        raise ValueError(f"camera_model is required, choose from {', '.join(profiles)}")
    defaults = SPEC["config"] | profiles[model]
    cfg = defaults | raw
    cfg["camera_model"] = model
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", cfg["camera_name"]):
        raise ValueError("invalid camera_name")
    for key, default in defaults.items():
        value = cfg[key]
        if isinstance(default, bool):
            if str(value).lower() not in ("true", "false"):
                raise ValueError(f"{key} must be true or false")
            cfg[key] = str(value).lower() == "true"
        elif isinstance(default, float):
            cfg[key] = float(value)
            if not math.isfinite(cfg[key]) or cfg[key] <= 0:
                raise ValueError(f"{key} must be positive and finite")
        elif isinstance(default, int):
            if not str(value).isdigit():
                raise ValueError(f"invalid {key}")
            cfg[key] = int(value)
    if not 1 <= cfg["snapshot_jpeg_quality"] <= 100:
        raise ValueError("snapshot_jpeg_quality must be 1..100")
    if cfg["expected_camera_key"] and not re.fullmatch(
        "[0-9a-f]{64}", cfg["expected_camera_key"]
    ):
        raise ValueError("expected_camera_key must be a SHA-256 hex digest")
    if str(raw.get("enable_color", True)).lower() != "true":
        raise ValueError("RGB is required")
    for stream in ("color", "depth"):
        profile = raw.get(stream + "_profile")
        if profile is not None:
            if not re.fullmatch(r"\d+x\d+x\d+", profile):
                raise ValueError("expected WxHxFPS")
            for field, value in zip(("width", "height", "fps"), profile.split("x")):
                cfg[f"{stream}_{field}"] = int(value)
    if not all(cfg["color_" + f] for f in ("width", "height", "fps")):
        raise ValueError("color dimensions and fps must be positive")
    if not all(cfg["depth_" + f] for f in ("width", "height", "fps")):
        cfg["enable_depth"] = False
    if not cfg["enable_depth"]:
        cfg.update(
            depth_registration=False, enable_point_cloud=False, enable_d2c_viewer=False
        )
    for key in ("serial_number", "usb_port", "device_preset", "color_format"):
        value = cfg[key]
        if value is None:
            value = ""
        if not isinstance(value, str) or not re.fullmatch(r"[\w. +:-]*", value):
            raise ValueError(f"invalid {key}, expected a string")
        cfg[key] = value.strip()
    if model != "gemini330_series" and cfg["device_preset"]:
        raise ValueError("device_preset requires Gemini 330")
    if model == "dabai_dcw" and cfg["enable_imu"]:
        raise ValueError("IMU requires a Gemini model")
    cam = cfg["camera_name"]
    cfg.setdefault("cam_frame", f"{cam}_color_optical_frame")
    for kind, suffix in (
        ("rgb", "color/image_raw"),
        ("depth", "depth/image_raw"),
        ("camera_info", "color/camera_info"),
        ("intrinsics", "intrinsics"),
        ("extrinsics", "extrinsics"),
    ):
        cfg.setdefault(kind + "_topic", f"/{cam}/{suffix}")
    if cfg["camera_info_topic"] == cfg["intrinsics_topic"]:
        raise ValueError("intrinsics relay must use a separate topic")
    return cfg


def launch_args(cfg):
    model = cfg["camera_model"]
    args = {
        k: cfg[k]
        for k in (
            "camera_name",
            "color_width",
            "color_height",
            "color_fps",
            "color_format",
            "enable_depth",
            "depth_registration",
            "enable_point_cloud",
            "enable_d2c_viewer",
        )
    }
    if cfg["enable_depth"]:
        for field in ("depth_width", "depth_height", "depth_fps"):
            args[field] = cfg[field]
    if model in ("gemini330_series", "gemini2l"):
        args.update(
            time_domain="system",
            enable_accel=cfg["enable_imu"],
            enable_gyro=cfg["enable_imu"],
        )
        if cfg["device_preset"]:
            args["device_preset"] = cfg["device_preset"]
    for key in ("serial_number", "usb_port"):
        if cfg[key]:
            args[key] = cfg[key]
    # Upstream 1.5.12 opens device zero without checking either selector at 1.
    selected = bool(cfg["serial_number"] or cfg["usb_port"])
    count = int(cfg.get("device_num", 2 if selected else 1))
    if selected and count < 2:
        raise ValueError("Omit device_num or set it above 1 with a serial or USB UID")
    if not selected and count != 1:
        raise ValueError("Use device_num=1 for automatic discovery")
    if selected or "device_num" in cfg:
        args["device_num"] = count
    if model == "gemini2l":
        # The pinned 2L launch file omits time_domain. Pass it to the same
        # driver node directly so Capture receives Unix acquisition stamps.
        args.update(
            enable_color=True, depth_format="Y16", enable_frame_sync=cfg["enable_depth"]
        )
        cmd = [
            "ros2",
            "run",
            "orbbec_camera",
            "orbbec_camera_node",
            "--ros-args",
            "-r",
            f"__ns:=/{cfg['camera_name']}",
        ]
        for name, value in args.items():
            # Preserve numeric serials and USB UIDs as ROS string parameters.
            literal = repr(value) if isinstance(value, str) else str(value).lower()
            cmd.extend(["-p", f"{name}:={literal}"])
        return cmd
    return ["ros2", "launch", "orbbec_camera", ROS_LAUNCH[model]] + [
        f"{k}:={str(v).lower() if isinstance(v, bool) else v}" for k, v in args.items()
    ]
