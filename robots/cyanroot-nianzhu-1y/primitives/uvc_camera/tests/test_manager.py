"""On-demand open, idle close, and missing / busy / recovered devices."""

from __future__ import annotations

import logging

import pytest

from uvc_camera.backends import CameraUnavailable, FakeBackend
from uvc_camera.manager import CameraManager


@pytest.fixture
def mgr(fake_backend, make_cfg, clock):
    return CameraManager(fake_backend, make_cfg(), clock)


# -- open only with a subscriber, close after idle --------------------------

def test_no_subscriber_never_opens(mgr, fake_backend, clock):
    for _ in range(50):
        assert mgr.stream_step(0) is None
        clock.advance(0.2)
    assert fake_backend.open_count == 0
    assert not mgr.is_open


def test_subscriber_opens_and_streams(mgr, fake_backend):
    frame = mgr.stream_step(1)
    assert frame is not None and (frame.width, frame.height) == (64, 48)
    assert mgr.is_open and fake_backend.open_count == 1
    mgr.stream_step(2)
    assert fake_backend.open_count == 1  # stays open, not reopened per frame


def test_idle_close_after_last_subscriber_leaves(mgr, fake_backend, clock):
    mgr.stream_step(1)
    clock.advance(4.75)  # binary-exact steps keep the boundary check exact
    mgr.stream_step(0)
    assert mgr.is_open, "closed before idle_close_s elapsed"
    clock.advance(0.25)
    mgr.stream_step(0)
    assert not mgr.is_open and fake_backend.close_count == 1


def test_subscriber_returning_before_idle_keeps_device_open(mgr, fake_backend, clock):
    mgr.stream_step(1)
    clock.advance(3.0)
    mgr.stream_step(0)
    mgr.stream_step(1)
    clock.advance(4.0)
    mgr.stream_step(0)
    assert mgr.is_open and fake_backend.open_count == 1


def test_idle_close_zero_closes_on_first_idle_tick(fake_backend, make_cfg, clock):
    mgr = CameraManager(fake_backend, make_cfg(idle_close_s=0), clock)
    mgr.stream_step(1)
    mgr.stream_step(0)
    assert not mgr.is_open


def test_snapshot_opens_closed_device_then_idle_closes(mgr, fake_backend, clock):
    frame = mgr.snapshot()
    assert (frame.width, frame.height) == (64, 48)
    assert fake_backend.open_count == 1 and mgr.is_open
    clock.advance(5.0)
    mgr.stream_step(0)
    assert not mgr.is_open


def test_snapshot_while_streaming_reuses_open_device(mgr, fake_backend):
    mgr.stream_step(1)
    mgr.snapshot()
    assert fake_backend.open_count == 1


def test_close_is_unconditional(mgr, fake_backend):
    mgr.stream_step(1)
    mgr.close()
    assert not mgr.is_open and not fake_backend.is_open


# -- missing, busy, recovered ----------------------------------------------

def test_missing_device_does_not_raise_from_stream(mgr, fake_backend, clock):
    fake_backend.present = False
    for _ in range(10):
        assert mgr.stream_step(1) is None
        clock.advance(0.2)
    assert "not found" in mgr.last_error


def test_missing_device_retry_honours_reopen_interval(mgr, fake_backend, clock):
    fake_backend.present = False
    attempts = []
    real_open = fake_backend.open

    def counting_open():
        attempts.append(clock())
        real_open()

    fake_backend.open = counting_open
    for _ in range(16):  # 4 s of 0.25 s ticks
        mgr.stream_step(1)
        clock.advance(0.25)
    assert len(attempts) == 2
    assert attempts[1] - attempts[0] == pytest.approx(2.0)


def test_snapshot_reports_missing_device_reason(mgr, fake_backend):
    fake_backend.present = False
    with pytest.raises(CameraUnavailable, match="not found"):
        mgr.snapshot()


def test_snapshot_reports_busy_device_reason(mgr, fake_backend):
    fake_backend.busy = True
    with pytest.raises(CameraUnavailable, match="busy"):
        mgr.snapshot()


def test_stream_recovers_when_device_returns(mgr, fake_backend, clock):
    fake_backend.present = False
    assert mgr.stream_step(1) is None
    fake_backend.present = True
    clock.advance(1.0)
    assert mgr.stream_step(1) is None, "retried before reopen_interval_s"
    clock.advance(1.0)
    assert mgr.stream_step(1) is not None
    assert mgr.last_error == ""


def test_snapshot_retries_at_once_after_replug(mgr, fake_backend):
    fake_backend.present = False
    with pytest.raises(CameraUnavailable):
        mgr.snapshot()
    fake_backend.present = True
    assert mgr.snapshot() is not None  # no back-off wait for an explicit request


def test_unplug_while_streaming_closes_then_recovers(mgr, fake_backend, clock):
    assert mgr.stream_step(1) is not None
    fake_backend.present = False
    assert mgr.stream_step(1) is None
    assert not mgr.is_open and "read" in mgr.last_error
    fake_backend.present = True
    clock.advance(2.0)
    assert mgr.stream_step(1) is not None
    assert fake_backend.open_count == 2


def test_unavailable_reason_logged_once_per_change(mgr, fake_backend, clock, caplog):
    fake_backend.present = False
    with caplog.at_level(logging.WARNING, logger="uvc_camera.manager"):
        for _ in range(5):
            mgr.stream_step(1)
            clock.advance(2.0)
        fake_backend.present, fake_backend.busy = True, True
        mgr.stream_step(1)
    warnings = [r.getMessage() for r in caplog.records if r.levelno == logging.WARNING]
    assert len(warnings) == 2
    assert "not found" in warnings[0] and "busy" in warnings[1]


def test_fake_backend_frames_are_valid_rgb8(make_cfg):
    backend = FakeBackend(make_cfg(width=33, height=17))
    backend.open()
    first, second = backend.read(), backend.read()
    assert len(first.data) == 33 * 17 * 3
    assert first.data != second.data  # the pattern scrolls
