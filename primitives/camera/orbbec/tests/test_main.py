# SPDX-License-Identifier: Apache-2.0
import asyncio
import io
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
for folder in ("proto_gen", "robonix_mcp_types"):
    sys.path.insert(0, str(ROOT / "rbnx-build" / "codegen" / folder))

from orbbec_camera import main as m


@pytest.fixture
def stream(monkeypatch):
    m.init({"camera_model": "dabai_dcw"})
    s = m.Stream(m.cfg)
    monkeypatch.setattr(m, "stream", s)
    s.pubs["intrinsics"] = Mock()
    s.proc = Mock(
        stdout=io.StringIO(
            "Serial number: TEST\nstream color is enabled - width: 2, height: 2, fps: 10, Format: MJPG\n"
        )
    )
    s.proc.poll.return_value = None
    s.read_identity()
    for kind in ("camera_info", "rgb", "depth"):
        sec, ns = divmod(time.time_ns(), 10**9)
        header = NS(frame_id=m.cfg["cam_frame"], stamp=NS(sec=sec, nanosec=ns))
        msg = NS(width=2, height=2, header=header)
        if kind == "camera_info":
            msg.k = [2.0, 0.0, 1.0, 0.0, 2.0, 1.0, 0.0, 0.0, 1.0]
            msg.d = [0.0] * 8
            msg.distortion_model = "rational_polynomial"
        elif kind == "rgb":
            msg.data, msg.step, msg.encoding = bytes([255, 0, 0] * 4), 6, "rgb8"
        else:
            msg.data, msg.step, msg.encoding = (b"\x03\xe8" * 2 + b"xx") * 2, 6, "16UC1"
            msg.is_bigendian = True
        assert not s.check_ready()
        s.receive(kind, msg)
    return s


def capture(depth=True):
    return asyncio.run(m.capture(m.Capture_Request(depth)))


def test_capture(stream):
    assert stream.check_ready()
    result = capture()
    assert result.ok and result.depth_valid
    assert (
        result.images.rgb.header
        == result.images.depth.header
        == result.camera_info.header
    )
    assert (
        result.images.rgb.header.stamp.nanosec
        == stream.frames["rgb"][0].header.stamp.nanosec
    )
    assert result.images.rgb.data == bytes([255, 0, 0] * 4)
    assert result.images.depth.encoding == "32FC1"
    assert np.frombuffer(result.images.depth.data, "<f4").tolist() == [1.0] * 4
    assert not any(result.camera_info.d) and len(result.camera_info.p) == 12
    assert m.Capture_Response.from_dict(result.to_dict()) == result
    color = capture(False)
    assert color.ok and not color.depth_valid
    assert color.calibration_revision == result.calibration_revision == stream.key
    assert color.images.rgb == result.images.rgb
    assert color.camera_info == result.camera_info


def test_bad_calibration(stream):
    stream.cfg["expected_camera_key"] = "0" * 64
    with pytest.raises(ValueError, match="camera_key"):
        stream.check_ready()
    stream.cfg["expected_camera_key"] = ""
    stream.frames["camera_info"][0].k[0] = 0
    with pytest.raises(ValueError, match="CameraInfo"):
        stream.check_ready()
    assert not capture().ok


def test_mismatches(stream):
    assert stream.check_ready()
    stream.frames["depth"][0].header.stamp.sec -= 1
    assert not capture().ok
    assert capture(False).ok
    stream.frames["depth"][0].header.stamp.sec += 1
    stream.frames["depth"][0].width = 3
    assert not capture().ok
    stream.cfg["depth_registration"] = False
    assert not capture().ok
    stream.frames["rgb"][0].header.stamp.sec = 0
    assert not capture(False).ok


def test_stale_and_restart(stream):
    assert stream.check_ready()
    stream.frames["rgb"] = (stream.frames["rgb"][0], time.monotonic() - 30)
    assert stream.stalled() and not capture().ok
    new = m.Stream(stream.cfg)
    stream.receive("rgb", stream.frames["rgb"][0])
    assert not new.frames and not new.check_ready()


@pytest.mark.parametrize("depth", [False, True])
def test_lifecycle_manifest(monkeypatch, depth):
    m.init({"camera_model": "dabai_dcw", "enable_depth": depth, "camera_name": "front"})
    monkeypatch.setattr(
        m.subprocess,
        "run",
        Mock(
            return_value=NS(
                stdout=" ".join(repr(arg.split(":=")[0]) for arg in m.args[4:])
            )
        ),
    )
    fake = Mock()
    fake.proc.poll.return_value = None
    fake.check_ready.return_value = True
    monkeypatch.setattr(m, "Stream", Mock(return_value=fake))
    topics = {}

    def declare(name, topic, qos):
        topics[name] = topic

    monkeypatch.setattr(m.camera, "declare_ros2_topic", declare)
    m.activate()
    try:
        manifest = yaml.safe_load((ROOT / "package_manifest.yaml").read_text())
        declared = {c["name"]: c["transport"] for c in manifest["capabilities"]}
        if not depth:
            declared.pop(m.NS + "/depth")
        actual = {name: "ros2" for name in topics}
        actual.update({f._robonix_contract_id: "mcp" for f in m.camera._mcp_handlers})
        assert actual == declared
        assert topics[m.NS + "/rgb"] == "/front/color/image_raw"
        assert m.worker.is_alive()
    finally:
        m.deactivate()
        m.deactivate()
    fake.close.assert_called_once()
    assert m.worker is None and m.stream is None


def test_timeout(monkeypatch):
    m.init({"camera_model": "dabai_dcw", "sentinel_timeout_s": 0.01})
    fake = Mock()
    fake.proc.poll.return_value = None
    fake.check_ready.return_value = False
    fake.frames = {}
    fake.diagnostic = "no frames"
    monkeypatch.setattr(m, "Stream", Mock(return_value=fake))
    monkeypatch.setattr(m, "stream", None)
    m.stop.clear()
    with pytest.raises(TimeoutError):
        m.launch()


def test_watchdog(monkeypatch):
    m.init({"camera_model": "dabai_dcw", "restart_retry_s": 0.01})
    fake = Mock()
    fake.stalled.return_value = True
    fake.proc.poll.return_value = None
    monkeypatch.setattr(m, "stream", fake)
    stop = threading.Event()
    monkeypatch.setattr(m, "stop", stop)
    launch = Mock(side_effect=stop.set)
    monkeypatch.setattr(m, "launch", launch)
    thread = threading.Thread(target=m.watchdog)
    thread.start()
    thread.join(2)
    stop.set()
    assert not thread.is_alive()
    launch.assert_called_once()
    fake.close.assert_called_once()


def test_delayed_depth(stream):
    from copy import deepcopy

    assert stream.check_ready()
    latest = deepcopy(stream.frames["rgb"][0])
    latest.header.stamp.sec += 1
    stream.receive("rgb", latest)
    result = capture()
    assert (
        result.ok and result.images.rgb.header.stamp.sec == latest.header.stamp.sec - 1
    )


def test_calibration_change(stream):
    assert stream.check_ready()
    info = stream.frames["camera_info"][0]
    info.k[0] += 1
    stream.receive("camera_info", info)
    assert stream.stalled() and not capture().ok


def test_wrapper_color_mode(stream):
    stream.proc.stdout = io.StringIO(
        "stream color is enabled - width: 2, height: 2, fps: 10, Format: OB_FORMAT_MJPG\n"
    )
    stream.read_identity()
    assert stream.check_ready()
    stream.cfg["expected_camera_key"] = stream.key
    stream.identity = None
    stream.ready = False
    stream.proc.stdout = io.StringIO(
        "[INFO] color Frame - Width: 2 Height: 2 fps: 10 Format: MJPG\n"
        "[INFO] depth Frame - Width: 2 Height: 2 fps: 10 Format: Y16\n"
    )
    stream.read_identity()
    assert stream.check_ready()
    stream.proc.stdout = io.StringIO(
        "color Frame - Width: 2 Height: 2 fps: 10 Format: YUYV\n"
    )
    stream.read_identity()
    assert not stream.ready
    with pytest.raises(ValueError, match="camera_key"):
        stream.check_ready()


def test_no_identity(stream):
    stream.serial = None
    assert not stream.check_ready()
    assert not capture().ok


def test_frames_are_isolated(stream):
    other = m.Stream(m.normalize({"camera_model": "gemini2l", "camera_name": "right"}))
    assert other.cfg["rgb_topic"] != stream.cfg["rgb_topic"]
    assert not other.frames
    with pytest.raises(RuntimeError):
        other.sample("rgb")


def test_tf_direction_and_recalibration(monkeypatch, stream):
    monkeypatch.setitem(sys.modules, "rclpy.time", NS(Time=object))
    monkeypatch.setitem(sys.modules, "tf2_ros", NS(TransformException=RuntimeError))
    stream.tf = Mock()
    pub = stream.pubs["extrinsics"] = Mock()
    stream.tf.lookup_transform.side_effect = [
        RuntimeError(),
        NS(transform=1),
        NS(transform=1),
        NS(transform=2),
    ]
    assert not stream.publish_transform()
    pub.publish.assert_not_called()
    for _ in range(3):
        assert stream.publish_transform()
    assert stream.tf.lookup_transform.call_args.args[:2] == (
        "base_link",
        "camera_color_optical_frame",
    )
    assert pub.publish.call_count == 2


def test_wrong_serial(stream):
    stream.cfg["serial_number"] = "ANOTHER"
    with pytest.raises(ValueError, match="serial"):
        stream.check_ready()
    assert not stream.ready


def test_restart_during_encoding(stream, monkeypatch):
    assert stream.check_ready()

    def encode(*args, **kwargs):
        monkeypatch.setattr(m, "stream", None)
        return bytes(12), 2, 2

    monkeypatch.setattr(m, "calibrated_rgb", encode)
    assert not capture(False).ok
