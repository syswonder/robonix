"""Robonix wiring with fakes: snapshot reply, failures, and the rgb topic."""

from __future__ import annotations

import array

import grpc
import pytest

from conftest import FAKE_PB, Aborted, FakeContext, FakePrimitive
from uvc_camera.backends import FakeBackend
from uvc_camera.node import RGB_CONTRACT, CameraNode


@pytest.fixture
def setup(clock):
    prim = FakePrimitive()
    backends: list[FakeBackend] = []

    def factory(cfg):
        backends.append(FakeBackend(cfg))
        return backends[-1]

    node = CameraNode(prim, backend_factory=factory, pb_module=FAKE_PB, clock=clock)
    return node, prim, backends


def _start(node, **cfg):
    raw = {"backend": "fake", "width": 320, "height": 240, "frame_id": "cam_optical"}
    raw.update(cfg)
    assert node.init(raw) == ""
    node._active.set()  # activate() minus the background thread


def test_init_declares_only_the_rgb_topic(setup):
    node, prim, _ = setup
    _start(node, topic="/front/image")
    assert [d["contract_id"] for d in prim.declared] == [RGB_CONTRACT]
    assert prim.declared[0]["topic"] == "/front/image"
    assert prim.declared[0]["msg_type"] == "sensor_msgs/Image"


def test_init_does_not_open_the_device(setup):
    node, _, backends = setup
    _start(node)
    assert backends[0].open_count == 0


def test_init_rejects_bad_config(setup):
    node, prim, _ = setup
    assert "width" in node.init({"width": 0})
    assert prim.declared == []


def test_snapshot_reply_size_and_encoding(setup):
    node, _, _ = setup
    _start(node)
    reply = node.snapshot(object(), FakeContext())
    img = reply.image
    assert (img.width, img.height) == (320, 240)
    assert img.encoding == "rgb8"
    assert img.step == 320 * 3
    assert img.is_bigendian == 0
    assert isinstance(img.data, bytes) and len(img.data) == 320 * 240 * 3
    assert img.header.frame_id == "cam_optical"
    assert img.header.stamp.sec > 0 and 0 <= img.header.stamp.nanosec < 10**9


def test_snapshot_with_device_missing_aborts_unavailable(setup):
    node, _, backends = setup
    _start(node)
    backends[0].present = False
    ctx = FakeContext()
    with pytest.raises(Aborted):
        node.snapshot(object(), ctx)
    assert ctx.code == grpc.StatusCode.UNAVAILABLE
    assert "not found" in ctx.details


def test_snapshot_refused_when_not_active(setup):
    node, _, backends = setup
    _start(node)
    node._active.clear()
    ctx = FakeContext()
    with pytest.raises(Aborted):
        node.snapshot(object(), ctx)
    assert "not active" in ctx.details
    assert backends[0].open_count == 0


def test_stream_publishes_only_with_subscribers(setup):
    node, prim, backends = setup
    _start(node)
    assert node.stream_once() is False
    assert backends[0].open_count == 0
    prim.publisher.subscribers = 1
    assert node.stream_once() is True
    msg = prim.publisher.published[-1]
    assert (msg.width, msg.height, msg.encoding) == (320, 240, "rgb8")
    assert isinstance(msg.data, array.array) and msg.data.typecode == "B"


def test_stream_closes_after_subscriber_leaves(setup, clock):
    node, prim, backends = setup
    _start(node, idle_close_s=1.0)
    prim.publisher.subscribers = 1
    node.stream_once()
    prim.publisher.subscribers = 0
    clock.advance(1.0)
    node.stream_once()
    assert not backends[0].is_open


def test_deactivate_closes_device(setup):
    node, prim, backends = setup
    _start(node)
    prim.publisher.subscribers = 1
    node.stream_once()
    node.deactivate()
    assert not backends[0].is_open


def test_activate_thread_streams_and_stops(setup):
    node, prim, _ = setup
    _start(node, fps=50)
    node._active.clear()
    prim.publisher.subscribers = 1
    node.activate()
    for _ in range(100):
        if prim.publisher.published:
            break
        node._stop.wait(0.02)
    node.deactivate()
    assert prim.publisher.published, "stream thread published nothing"
    assert node._thread is None
