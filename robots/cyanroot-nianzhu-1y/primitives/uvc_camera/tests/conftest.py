"""Shared fixtures: a steppable clock and fake Robonix / gRPC pieces.

Nothing here needs a camera, V4L2, ROS 2 or a Robonix runtime.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from uvc_camera.backends import FakeBackend
from uvc_camera.config import load_config


class FakeClock:
    def __init__(self, start: float = 1000.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


def _image() -> SimpleNamespace:
    stamp = SimpleNamespace(sec=0, nanosec=0)
    return SimpleNamespace(
        header=SimpleNamespace(stamp=stamp, frame_id=""),
        height=0, width=0, encoding="", is_bigendian=1, step=0, data=b"",
    )


class FakeImage(SimpleNamespace):
    """Stands in for both sensor_msgs.msg.Image and the protobuf Image."""

    def __init__(self) -> None:
        super().__init__(**vars(_image()))


class FakePublisher:
    msg_type = FakeImage

    def __init__(self) -> None:
        self.subscribers = 0
        self.published: list[FakeImage] = []

    def get_subscription_count(self) -> int:
        return self.subscribers

    def publish(self, msg: FakeImage) -> None:
        self.published.append(msg)


class FakePrimitive:
    def __init__(self) -> None:
        self.publisher = FakePublisher()
        self.declared: list[dict] = []

    def create_publisher(self, contract_id, **kwargs):
        self.declared.append({"contract_id": contract_id, **kwargs})
        return self.publisher


class FakeReply:
    def __init__(self) -> None:
        self.image = FakeImage()


FAKE_PB = SimpleNamespace(GetCameraImage_Response=FakeReply)


class Aborted(Exception):
    pass


class FakeContext:
    def __init__(self) -> None:
        self.code = None
        self.details = ""

    def abort(self, code, details):
        self.code, self.details = code, details
        raise Aborted(details)


@pytest.fixture
def clock() -> FakeClock:
    return FakeClock()


@pytest.fixture
def make_cfg():
    def _make(**overrides):
        raw = {"backend": "fake", "width": 64, "height": 48, "fps": 10,
               "idle_close_s": 5.0, "reopen_interval_s": 2.0}
        raw.update(overrides)
        return load_config(raw)

    return _make


@pytest.fixture
def fake_backend(make_cfg) -> FakeBackend:
    return FakeBackend(make_cfg())
