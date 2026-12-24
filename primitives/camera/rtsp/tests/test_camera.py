from io import BytesIO
import importlib
import logging
import sys
import threading
import time
from types import ModuleType

import numpy as np
from PIL import Image as PILImage
import pytest


class _Stamp:
    def __init__(self):
        self.sec = 0
        self.nanosec = 0


class _Header:
    def __init__(self):
        self.stamp = _Stamp()
        self.frame_id = ""


class _Image:
    def __init__(self):
        self.header = _Header()
        self.height = 0
        self.width = 0
        self.encoding = ""
        self.is_bigendian = 0
        self.step = 0
        self.data = b""


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class _Primitive:
    def __init__(self, *args, **kwargs):
        pass

    def mcp(self, *args, **kwargs):
        return lambda fn: fn

    def on_init(self, fn):
        return fn

    def on_shutdown(self, fn):
        return fn

    def declare_ros2_topic(self, *args, **kwargs):
        pass

    def create_publisher(self, *args, **kwargs):
        return _Publisher()

    def run(self):
        pass


class _FastStop:
    def __init__(self):
        self._event = threading.Event()

    def is_set(self):
        return self._event.is_set()

    def set(self):
        self._event.set()

    def clear(self):
        self._event.clear()

    def wait(self, timeout=None):
        if timeout:
            self._event.wait(min(timeout, 0.01))
        return self._event.is_set()


def _jpeg(color):
    buf = BytesIO()
    PILImage.new("RGB", (8, 8), color).save(buf, format="JPEG", quality=95)
    return buf.getvalue()


@pytest.fixture
def camera_main(monkeypatch):
    robonix_api = ModuleType("robonix_api")
    robonix_api.Primitive = _Primitive
    robonix_api.Ok = object()
    robonix_api.Err = object()

    sensor_msgs = ModuleType("sensor_msgs")
    sensor_msgs_msg = ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.Image = _Image
    sensor_msgs.msg = sensor_msgs_msg

    builtin_interfaces_mcp = ModuleType("builtin_interfaces_mcp")
    builtin_interfaces_mcp.Time = lambda **kwargs: kwargs

    std_msgs_mcp = ModuleType("std_msgs_mcp")
    std_msgs_mcp.Header = lambda **kwargs: kwargs

    sensor_msgs_mcp = ModuleType("sensor_msgs_mcp")
    sensor_msgs_mcp.Image = lambda **kwargs: kwargs

    camera_mcp = ModuleType("camera_mcp")
    camera_mcp.GetCameraImage_Request = object
    camera_mcp.GetCameraImage_Response = lambda **kwargs: kwargs

    for name, module in {
        "robonix_api": robonix_api,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
        "builtin_interfaces_mcp": builtin_interfaces_mcp,
        "std_msgs_mcp": std_msgs_mcp,
        "sensor_msgs_mcp": sensor_msgs_mcp,
        "camera_mcp": camera_mcp,
    }.items():
        monkeypatch.setitem(sys.modules, name, module)
    sys.modules.pop("lynx_camera.main", None)
    module = importlib.import_module("lynx_camera.main")
    try:
        yield module
    finally:
        sys.modules.pop("lynx_camera.main", None)


def _wait_for(predicate, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return predicate()


def test_reconnect_clears_old_frame_then_snapshot_returns_latest(camera_main, monkeypatch, caplog):
    main = camera_main
    main._primary_name = "video4"
    main._frame_timeout_s = 5.0
    main._publish_hz = 5.0
    stop = _FastStop()
    monkeypatch.setattr(main, "_stop", stop)
    red_jpeg = _jpeg((255, 0, 0))
    green_jpeg = _jpeg((0, 255, 0))
    calls = []
    second_call_started = threading.Event()
    release_second = threading.Event()

    def fake_jpeg_frames(url, _stop, _fps, _timeout):
        calls.append(url)
        if len(calls) == 1:
            yield red_jpeg
            raise RuntimeError("stream ended")
        second_call_started.set()
        while not release_second.wait(0.02):
            if _stop.is_set():
                return
        yield green_jpeg
        while not _stop.wait(0.01):
            pass

    monkeypatch.setattr(main, "jpeg_frames", fake_jpeg_frames)
    caplog.set_level(logging.INFO, logger="lynx_camera")
    pub = _Publisher()
    thread = threading.Thread(
        target=main._decoder_loop,
        args=("video4", "rtsp://camera.invalid/stream", pub),
        daemon=True,
    )
    thread.start()
    try:
        assert _wait_for(lambda: len(pub.messages) == 1)
        assert second_call_started.wait(2.0)
        assert main._latest == {}
        with pytest.raises(RuntimeError, match="no fresh RGB frame available"):
            main.snapshot(None)
        release_second.set()
        assert _wait_for(lambda: len(pub.messages) >= 2 and "video4" in main._latest)
        response = main.snapshot(None)
        image = PILImage.open(BytesIO(response["image"]["data"])).convert("RGB")
        r, g, b = image.getpixel((4, 4))
        assert g > 200 and r < 50 and b < 50
        assert len(calls) >= 2
        assert "camera.invalid" not in caplog.text
    finally:
        release_second.set()
        stop.set()
        thread.join(timeout=2.0)


def test_snapshot_rejects_stale_cached_frame(camera_main):
    main = camera_main
    main._primary_name = "video4"
    main._frame_timeout_s = 5.0
    frame = np.zeros((2, 2, 3), dtype=np.uint8)
    main._latest["video4"] = (frame, time.monotonic() - 6.0, (1, 0))
    with pytest.raises(RuntimeError, match="no fresh RGB frame available"):
        main.snapshot(None)
