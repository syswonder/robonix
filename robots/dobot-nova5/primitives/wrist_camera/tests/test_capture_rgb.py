# SPDX-License-Identifier: MulanPSL-2.0
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock

import dobot_nova_pb2 as messages
import numpy as np
import pytest
from handeye.camera import Camera
from handeye.workflow import read_json, save_json

from wrist_rgb import capture_rgb
from wrist_rgb.feedback import ArmFeedback


@pytest.fixture
def scene(calibration, monkeypatch):
    state = SimpleNamespace(now=100.0, frames=0, serial="test", closed=False, update=lambda row: None,
                            queue=[], latency=0.08, sequence=0)

    def advance(seconds):
        state.now += seconds

    clock = SimpleNamespace(monotonic=lambda: state.now, time=lambda: state.now, sleep=advance)
    monkeypatch.setattr(capture_rgb, "time", clock)

    def open_camera(camera, config):
        assert config["serial"] == "test"
        camera.config = config
        camera.identity = dict(config, serial=state.serial, name="Orbbec Gemini 336L")
        camera.backend = config["backend"]
        camera.last_frame_metadata = {"sdk_device_timestamp_us": 100}
        camera.handle = SimpleNamespace(wait_for_frames=lambda ms: state.queue.pop(0) if state.queue else None)

    def read(camera):
        state.frames += 1
        assert not state.queue
        advance(state.latency)
        camera.last_frame_metadata = {"sdk_device_timestamp_us": 0}
        return np.full((6, 8, 3), state.frames, dtype=np.uint8), state.now

    monkeypatch.setattr(Camera, "__init__", open_camera)
    monkeypatch.setattr(Camera, "read", read)
    monkeypatch.setattr(Camera, "close", lambda self: setattr(state, "closed", True))

    def status(request, timeout):
        assert request.session_id == ("" if request.after_sequence == -1 else "one")
        assert request.include_joints
        state.sequence += 1
        row = messages.Feedback(
            sequence=state.sequence, received_at=state.now - 0.001, controller_timestamp=0,
            joint_speed_deg_s=[0.] * 6,
            flange_pose_mm_deg=[100, 200, 300, 0, 0, 90], mode=4, capture_idle=True, stationary=True,
        )
        response = messages.GetStatus_Response(session_id="one", arm_samples=[row])
        state.update(response)
        return response

    arm = ArmFeedback(SimpleNamespace(GetStatus=status), include_joints=True)
    monkeypatch.setattr(capture_rgb, "arm_feedback", lambda provider: nullcontext(arm))
    signature = capture_rgb.load_calibration(calibration)[-1]
    state.acquire = lambda: capture_rgb.acquire(calibration, "test-arm", signature)
    return state


def test_stationary_flange_and_trailing_feedback(scene):
    scene.queue = [object(), object()]
    frame, data = scene.acquire()
    assert scene.closed and scene.frames == 1 and (frame == 1).all()
    assert data["session_id"] == "one"
    sample = data["sample"]
    assert sample["capture_stability"]["feedback_samples"] == 3
    assert 0.08 <= sample["capture_stability"]["duration_s"] < 1
    assert sample["robot_pose_source"] == "feedback"
    np.testing.assert_allclose(np.array(sample["T_base_camera"])[:3, 3], [100, 210, 302])


def test_no_speed_window_or_packet_counter_requirements(scene):
    def update(response):
        row = response.arm_samples[0]
        row.stationary = False
        row.sequence = scene.sequence * 9
        row.controller_timestamp = 100 if not scene.frames else 0
        row.joint_speed_deg_s[0] = 0.08

    scene.latency = 0.4
    scene.update = update
    _, data = scene.acquire()
    assert data["sample"]["capture_stability"]["duration_s"] > 0.25


def test_motion_during_read_is_not_hidden_by_later_idle_pose(scene):
    def update(response):
        if scene.frames:
            row = response.arm_samples[0]
            response.arm_samples.add().CopyFrom(row)
            row.joint_speed_deg_s[0] = 0.5

    scene.update = update
    with pytest.raises(ValueError, match="not idle"):
        scene.acquire()


@pytest.mark.parametrize("change", [
    {"busy": True}, {"fault": "lockout"}, {"session_id": ""}, {"session_id": "two"},
    {"capture_idle": False}, {"error": True}, {"enabled": True}, {"mode": 6}, {"mode": 7}, {"mode": 10},
    {"received_at": 110}, {"received_at": float("nan")}, {"received_at": 0},
])
def test_reject_one_bad_packet(scene, change):
    def update(response):
        if scene.frames:
            for field, value in change.items():
                target = response if hasattr(response, field) else response.arm_samples[0]
                setattr(target, field, value)

    scene.update = update
    with pytest.raises(ValueError):
        scene.acquire()
    assert scene.closed and scene.frames == 1


@pytest.mark.parametrize("index, delta", [(0, 0.21), (4, 0.11), (2, float("nan"))])
def test_report_exposure_motion_but_reject_invalid_poses(scene, index, delta):
    def update(response):
        if scene.frames:
            row = response.arm_samples[0]
            latest = response.arm_samples.add()
            latest.CopyFrom(row)
            latest.sequence += 1
            latest.controller_timestamp += 1
            row.received_at -= 0.01
            row.flange_pose_mm_deg[index] += delta

    scene.update = update
    if not np.isfinite(delta):
        with pytest.raises(ValueError, match="finite"):
            scene.acquire()
        return
    _, data = scene.acquire()
    report = data["sample"]["capture_stability"]
    key = "max_translation_from_start_mm" if index == 0 else "max_rotation_from_start_deg"
    assert report[key] == pytest.approx(delta)


@pytest.mark.parametrize("at_frame", [0, 1])
def test_missing_feedback_including_final_coverage(scene, at_frame):
    def update(response):
        if scene.frames >= at_frame:
            response.ClearField("arm_samples")

    scene.update = update
    with pytest.raises((ValueError, TimeoutError), match="current feedback|deadline"):
        scene.acquire()


def test_old_host_feedback_cannot_supply_the_image_pose(scene):
    def update(response):
        if scene.frames:
            response.arm_samples[0].received_at = 99
            scene.now += 1

    scene.update = update
    with pytest.raises(TimeoutError, match="deadline"):
        scene.acquire()
    assert scene.closed


def test_wrong_device_is_closed_before_read(scene):
    scene.serial = "other"
    with pytest.raises(ValueError, match="identity"):
        scene.acquire()
    assert scene.closed and scene.frames == 0


@pytest.mark.parametrize("shape, dtype", [((6, 8, 3), np.uint16), ((6, 8), np.uint8)])
def test_malformed_frame(scene, monkeypatch, shape, dtype):
    def bad_read(camera):
        return np.zeros(shape, dtype=dtype), scene.now

    monkeypatch.setattr(Camera, "read", bad_read)
    with pytest.raises(ValueError, match="native BGR"):
        scene.acquire()


def test_calibration_changed_mid_capture(scene, calibration):
    def update(response):
        if scene.frames == 1 and scene.sequence == 2:
            plane = calibration.with_name("plane.json")
            save_json(plane, dict(read_json(plane), offset_mm=1))

    scene.update = update
    with pytest.raises(ValueError, match="changed during capture"):
        scene.acquire()


def test_do_not_open_after_config_change(scene, calibration, monkeypatch):
    save_json(calibration, dict(read_json(calibration), robot={"host": "changed"}))
    bind = Mock(side_effect=AssertionError)
    monkeypatch.setattr(capture_rgb, "arm_feedback", bind)
    with pytest.raises(ValueError, match="since initialization"):
        scene.acquire()
    bind.assert_not_called()


def test_capture_deadline_closes_camera(scene, monkeypatch):
    def delayed_read(camera):
        scene.now += 31
        camera.last_frame_metadata = {"sdk_device_timestamp_us": 1}
        return np.zeros((6, 8, 3), dtype=np.uint8), scene.now

    monkeypatch.setattr(Camera, "read", delayed_read)
    with pytest.raises(TimeoutError, match="deadline"):
        scene.acquire()
    assert scene.closed
