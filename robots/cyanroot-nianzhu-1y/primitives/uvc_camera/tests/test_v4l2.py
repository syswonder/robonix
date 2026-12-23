"""V4L2 backend against a fake ``cv2`` module: format choice and failures."""

from __future__ import annotations

import pytest

from uvc_camera.backends import CameraUnavailable, V4L2Backend, fourcc_to_str
from uvc_camera.config import load_config


def _code(fmt: str) -> int:
    return sum(ord(c) << (8 * i) for i, c in enumerate(fmt))


class FakeArray:
    def __init__(self, height: int, width: int, tag: str) -> None:
        self.shape = (height, width, 3)
        self.tag = tag

    def tobytes(self) -> bytes:
        return bytes(self.shape[0] * self.shape[1] * 3)


class FakeCapture:
    def __init__(self, cv, path, api):
        self.cv, self.path, self.api = cv, path, api
        self.props: dict[int, float] = {}
        self.released = False
        self.reads = 0
        cv.captures.append(self)

    def isOpened(self):
        return self.cv.openable

    def set(self, prop, value):
        if prop == self.cv.CAP_PROP_FOURCC and value not in self.cv.formats:
            return False
        self.props[prop] = value
        return True

    def get(self, prop):
        return self.props.get(prop, 0.0)

    def read(self):
        self.reads += 1
        if not self.cv.readable:
            return False, None
        w = int(self.props.get(self.cv.CAP_PROP_FRAME_WIDTH, 0))
        h = int(self.props.get(self.cv.CAP_PROP_FRAME_HEIGHT, 0))
        return True, FakeArray(h, w, "bgr")

    def release(self):
        self.released = True


class FakeCv2:
    CAP_V4L2 = 200
    CAP_PROP_FOURCC = 6
    CAP_PROP_FRAME_WIDTH = 3
    CAP_PROP_FRAME_HEIGHT = 4
    CAP_PROP_FPS = 5
    COLOR_BGR2RGB = 4

    def __init__(self, formats=("MJPG", "YUYV")):
        self.formats = {_code(f) for f in formats}
        self.openable = True
        self.readable = True
        self.captures: list[FakeCapture] = []
        self.conversions: list[int] = []

    def VideoCapture(self, path, api):
        return FakeCapture(self, path, api)

    @staticmethod
    def VideoWriter_fourcc(*chars):
        return _code("".join(chars))

    def cvtColor(self, img, code):
        self.conversions.append(code)
        return FakeArray(img.shape[0], img.shape[1], "rgb")


@pytest.fixture
def device(tmp_path):
    path = tmp_path / "video0"
    path.write_bytes(b"")
    return path


def _backend(device, cv, **cfg):
    raw = {"device": str(device), "width": 160, "height": 120, "fps": 30,
           "warmup_frames": 2}
    raw.update(cfg)
    return V4L2Backend(load_config(raw), cv2_module=cv)


def test_fourcc_round_trip():
    assert fourcc_to_str(_code("MJPG")) == "MJPG"


def test_prefers_mjpg(device):
    cv = FakeCv2()
    backend = _backend(device, cv)
    backend.open()
    assert backend.pixel_format == "MJPG"
    cap = cv.captures[0]
    assert cap.api == FakeCv2.CAP_V4L2
    assert cap.props[FakeCv2.CAP_PROP_FRAME_WIDTH] == 160
    assert cap.props[FakeCv2.CAP_PROP_FPS] == 30
    assert cap.reads == 2  # warm-up frames dropped


def test_falls_back_to_yuyv(device):
    cv = FakeCv2(formats=("YUYV",))
    backend = _backend(device, cv)
    backend.open()
    assert backend.pixel_format == "YUYV"


def test_neither_format_fails_and_releases(device):
    cv = FakeCv2(formats=("GREY",))
    with pytest.raises(CameraUnavailable, match="neither MJPG nor YUYV"):
        _backend(device, cv).open()
    assert cv.captures[0].released


def test_missing_device(tmp_path):
    with pytest.raises(CameraUnavailable, match="not found"):
        _backend(tmp_path / "nope", FakeCv2()).open()


def test_by_id_symlink_resolved(device, tmp_path):
    link = tmp_path / "usb-Generic_Camera-video-index0"
    link.symlink_to(device)
    cv = FakeCv2()
    _backend(link, cv).open()
    assert cv.captures[0].path == str(device.resolve())


def test_busy_device(device):
    cv = FakeCv2()
    cv.openable = False
    with pytest.raises(CameraUnavailable, match="busy"):
        _backend(device, cv).open()
    assert cv.captures[0].released


def test_read_converts_bgr_to_rgb(device):
    cv = FakeCv2()
    backend = _backend(device, cv, warmup_frames=0)
    backend.open()
    frame = backend.read()
    assert (frame.width, frame.height) == (160, 120)
    assert cv.conversions == [FakeCv2.COLOR_BGR2RGB]


def test_read_failure_raises(device):
    cv = FakeCv2()
    backend = _backend(device, cv, warmup_frames=0)
    backend.open()
    cv.readable = False
    with pytest.raises(CameraUnavailable, match="read"):
        backend.read()


def test_warmup_failure_closes(device):
    cv = FakeCv2()
    cv.readable = False
    with pytest.raises(CameraUnavailable):
        _backend(device, cv).open()
    assert cv.captures[0].released


def test_missing_opencv_reports_reason(device, monkeypatch):
    import builtins

    real_import = builtins.__import__

    def no_cv2(name, *args, **kwargs):
        if name == "cv2":
            raise ImportError("No module named 'cv2'")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", no_cv2)
    with pytest.raises(CameraUnavailable, match="OpenCV is not installed"):
        V4L2Backend(load_config({"device": str(device)})).open()
