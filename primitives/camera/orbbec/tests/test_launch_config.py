# SPDX-License-Identifier: Apache-2.0
import pytest
import yaml

from orbbec_camera.launch_config import launch_args, normalize


@pytest.mark.parametrize(
    "raw,expected",
    [
        ({}, []),
        ({"serial_number": " ", "usb_port": None}, []),
        ({"serial_number": " TEST "}, ["serial_number:=TEST", "device_num:=2"]),
        ({"usb_port": "1-2"}, ["usb_port:=1-2", "device_num:=2"]),
        (
            {"serial_number": "TEST", "usb_port": "1-2", "device_num": "3"},
            ["serial_number:=TEST", "usb_port:=1-2", "device_num:=3"],
        ),
        (
            {"serial_number": "TEST", "usb_port": "1-2"},
            ["serial_number:=TEST", "usb_port:=1-2", "device_num:=2"],
        ),
    ],
)
def test_selection(raw, expected):
    args = launch_args(normalize({"camera_model": "dabai_dcw"} | raw))
    assert args[3] == "dabai_dcw.launch.py"
    assert [
        a for a in args if a.startswith(("serial_number:", "usb_port:", "device_num:"))
    ] == expected


@pytest.mark.parametrize(
    "raw",
    [
        {"device_num": 1, "usb_port": "1-2"},
        {"device_num": 1, "serial_number": "TEST"},
        {"device_num": 2},
        {"device_preset": "Default"},
        {"camera_model": "gemini330_series", "device_preset": 1},
        {"camera_model": "gemini2l", "device_preset": "Default"},
        {"camera_model": "gemini_215"},
        {"color_profile": "640"},
        {"enable_depth": "maybe"},
        {"camera_name": "/bad"},
        {"sentinel_timeout_s": "nan"},
        {"snapshot_jpeg_quality": 101},
        {"snapshot_max_depth_m": 0},
        {"expected_camera_key": "bad"},
        {"intrinsics_topic": "/camera/color/camera_info"},
    ],
)
def test_invalid(raw):
    with pytest.raises(ValueError):
        launch_args(normalize({"camera_model": "dabai_dcw"} | raw))


@pytest.mark.parametrize(
    "raw", [{"enable_depth": "false"}, {"depth_fps": 0}, {"depth_width": 0}]
)
def test_rgb_only(raw):
    args = launch_args(normalize({"camera_model": "dabai_dcw"} | raw))
    assert "enable_depth:=false" in args and "depth_registration:=false" in args
    assert not any(a.startswith(("depth_width", "device_preset")) for a in args)


def test_gemini():
    args = launch_args(
        normalize(
            {
                "camera_model": "gemini330_series",
                "color_profile": "1280x720x15",
                "device_preset": "High Accuracy",
                "enable_imu": True,
            }
        )
    )
    assert args[3] == "gemini_330_series.launch.py"
    assert {
        "color_width:=1280",
        "color_height:=720",
        "color_fps:=15",
        "enable_accel:=true",
        "device_preset:=High Accuracy",
        "time_domain:=system",
    } <= set(args)


@pytest.mark.parametrize(
    "raw",
    [
        {"launch_file": "gemini2L.launch.py"},
        {"camera_model": "dabai_dcw", "launch_file": "dabai_dcw.launch.py"},
        {"camera_model": "gemini330_series", "launch_file": "custom.launch.py"},
        {"camera_model": "gemini2l", "launch_file": None},
    ],
)
def test_removed_launch_file(raw):
    with pytest.raises(ValueError, match="Remove launch_file and set camera_model"):
        normalize(raw)


@pytest.mark.parametrize("raw", [{}, {"camera_model": None}, {"camera_model": ""}])
def test_explicit_model_required(raw):
    with pytest.raises(ValueError, match="camera_model is required"):
        normalize(raw)


@pytest.mark.parametrize(
    "config,depth_height,fps",
    [
        ({"camera_model": "dabai_dcw"}, 400, 10),
        ({"camera_model": "gemini330_series"}, 480, 15),
    ],
)
def test_default_streams(config, depth_height, fps):
    assert {
        "color_width:=640",
        "color_height:=480",
        f"color_fps:={fps}",
        "depth_width:=640",
        f"depth_height:={depth_height}",
        f"depth_fps:={fps}",
    } <= set(launch_args(normalize(config)))


def test_gemini_overrides():
    raw = {"camera_model": "gemini330_series", "color_fps": 30, "depth_height": 400}
    assert {"color_fps:=30", "depth_height:=400", "depth_fps:=15"} <= set(
        launch_args(normalize(raw))
    )
    raw.update(color_profile="1280x720x15", depth_profile="640x480x30")
    assert {
        "color_width:=1280",
        "color_height:=720",
        "color_fps:=15",
        "depth_height:=480",
        "depth_fps:=30",
    } <= set(launch_args(normalize(raw)))


def test_gemini_zero_depth_disables_stream():
    args = launch_args(
        normalize({"camera_model": "gemini330_series", "depth_height": 0})
    )
    assert "enable_depth:=false" in args
    assert not any(arg.startswith("depth_height:=") for arg in args)


@pytest.mark.parametrize("depth", [True, False])
def test_gemini_2l(depth):
    cmd = launch_args(
        normalize(
            {
                "camera_model": "gemini2l",
                "camera_name": "head",
                "serial_number": "00123",
                "enable_depth": depth,
            }
        )
    )
    assert cmd[:7] == [
        "ros2",
        "run",
        "orbbec_camera",
        "orbbec_camera_node",
        "--ros-args",
        "-r",
        "__ns:=/head",
    ]
    assert all(flag == "-p" for flag in cmd[7::2])
    params = {
        k: yaml.safe_load(v) for k, v in (item.split(":=", 1) for item in cmd[8::2])
    }
    assert params["serial_number"] == "00123"
    assert params["device_num"] == 2
    assert params["camera_name"] == "head" and params["enable_color"]
    assert params["time_domain"] == "system"
    assert (
        params["enable_depth"]
        == params["depth_registration"]
        == params["enable_frame_sync"]
        == depth
    )
    assert "device_preset" not in params
    assert ("depth_width" in params) == depth
    for stream in ["color", "depth"] if depth else ["color"]:
        assert [params[f"{stream}_{key}"] for key in ("width", "height", "fps")] == [
            1280,
            800,
            30,
        ]


def test_lumi_profiles_and_usb_selection():
    cfg = normalize(
        {
            "camera_model": "gemini2L",
            "color_profile": "1280x720x30",
            "depth_profile": "640x400x30",
            "usb_port": "1-2",
        }
    )
    assert {
        "color_height:=720",
        "depth_width:=640",
        "depth_height:=400",
        "device_num:=2",
        "usb_port:='1-2'",
    } <= set(launch_args(cfg))
