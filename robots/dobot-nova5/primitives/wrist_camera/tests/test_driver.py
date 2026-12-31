# SPDX-License-Identifier: MulanPSL-2.0
import asyncio
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock
import uuid

import atlas_pb2
import atlas_pb2_grpc
import camera_pb2
import cv2
import grpc
import numpy as np
from nova5_wrist import capture_sample
import pytest
import robonix_contracts_pb2_grpc as contracts
from robonix_api import Err, Ok

from wrist_rgb import driver


@pytest.fixture
def active(calibration):
    assert isinstance(driver.initialize({"calibration_config": str(calibration)}), Ok)
    assert isinstance(driver.activate(), Ok)
    yield
    assert isinstance(driver.shutdown(), Ok)


@pytest.mark.parametrize("config", [{}, {"calibration_config": "relative"},
                                    {"calibration_config": "/missing", "arm_provider_id": " "}])
def test_invalid_config_cannot_activate(config):
    assert isinstance(driver.initialize(config), Err)
    assert isinstance(driver.activate(), Err)


def test_timeout_retains_worker_until_deactivation(active, monkeypatch):
    process = Mock()
    process.wait.side_effect = subprocess.TimeoutExpired("fake", 35)
    start = Mock(return_value=process)
    monkeypatch.setattr(driver.subprocess, "Popen", start)
    with pytest.raises(RuntimeError, match="timed out"):
        driver.capture()
    directory = start.call_args.kwargs["cwd"]
    assert directory.exists() and isinstance(driver.deactivate(), Err)
    assert isinstance(driver.activate(), Err)
    with pytest.raises(RuntimeError, match="inactive"):
        driver.capture()
    start.assert_called_once()
    process.wait.side_effect = None
    assert isinstance(driver.deactivate(), Ok)
    assert not directory.exists() and isinstance(driver.activate(), Ok)


@pytest.mark.parametrize("during", ["wait", "read", "jpeg"])
def test_deactivation_discards_inflight_frame(active, monkeypatch, during):
    process = Mock()
    started = threading.Event()

    def pause(stage):
        if during == stage:
            started.set()
            deadline = time.monotonic() + 3
            while driver._active.is_set() and time.monotonic() < deadline:
                time.sleep(0.001)

    def start(*args, cwd, **kwargs):
        (cwd / "capture.json").write_text('{"width":1,"height":1}')
        return process

    def wait(timeout):
        pause("wait")
        return 0

    def read(path):
        pause("read")
        return bytes(3)

    def preview(image):
        pause("jpeg")
        return image

    process.wait.side_effect = wait
    monkeypatch.setattr(driver.subprocess, "Popen", start)
    monkeypatch.setattr(Path, "read_bytes", read)
    monkeypatch.setattr(driver, "_preview", preview)
    with ThreadPoolExecutor() as pool:
        result = pool.submit(driver.capture, jpeg=during == "jpeg")
        assert started.wait(2)
        with pytest.raises(RuntimeError, match="already running"):
            driver.capture()
        assert isinstance(driver.deactivate(), Ok)
        with pytest.raises(RuntimeError, match="deactivated"):
            result.result(timeout=2)


def test_mcp_jpeg_keeps_bgr_color_and_size(active, monkeypatch):
    frame = np.full((6, 800, 3), [5, 20, 220], dtype=np.uint8)

    def capture(context):
        assert threading.current_thread() is not threading.main_thread()
        return driver.sensor_msgs_pb2.Image(
            width=800, height=6, encoding="bgr8", data=frame.tobytes(), step=2400
        )

    monkeypatch.setattr(driver, "_run_worker", capture)
    image = asyncio.run(driver.snapshot_for_pilot(None))
    assert image.encoding == "jpeg" and image.step == len(image.data)
    decoded = cv2.imdecode(np.frombuffer(image.data, np.uint8), cv2.IMREAD_COLOR)
    np.testing.assert_allclose(decoded, frame, atol=3)


def test_incomplete_frame_never_published(tmp_path):
    (tmp_path / "capture.json").write_text('{"width":8,"height":6}')
    (tmp_path / "rgb.bgr").write_bytes(bytes(143))
    with pytest.raises(ValueError, match="Incomplete"):
        driver._read_image(tmp_path)


def test_cancelled_rpc_discards_image(active, monkeypatch):
    context = Mock()
    context.is_active.return_value = False
    context.abort.side_effect = grpc.RpcError()
    monkeypatch.setattr(driver, "_run_worker", lambda context: driver.sensor_msgs_pb2.Image())
    with pytest.raises(grpc.RpcError):
        driver.snapshot(None, context)
    assert context.abort.call_args.args[0] == grpc.StatusCode.CANCELLED


@pytest.mark.parametrize("capture_idle", [True, False])
def test_snapshot_through_worker_and_arm_status(active, monkeypatch, capture_idle):
    repo = Path(__file__).resolve().parents[5]
    # Only the arm status server in this process needs the device guard.
    monkeypatch.syspath_prepend(str(repo / "primitives/_shared"))
    monkeypatch.syspath_prepend(str(repo / "primitives/arm/dobot_nova"))
    from dobot_nova import driver as arm

    def samples(after):
        sequence = 0 if after is None else after + 1
        return [dict(sequence=sequence, received_at=time.monotonic(), controller_timestamp=sequence,
                     flange_pose_mm_deg=[100, 200, 300, 0, 0, 90],
                     state=dict(mode=5, enabled=True, capture_idle=capture_idle or sequence != 1,
                                joint_speed_deg_s=[0.] * 6, error=False, stationary=False))]

    monkeypatch.setattr(arm.hardware, "_active", True)
    monkeypatch.setattr(arm.hardware, "_session", "session")
    monkeypatch.setattr(arm.hardware, "_robot", SimpleNamespace(capture_feedback=samples))
    atlas = Mock()
    atlas.ConnectCapability.return_value = atlas_pb2.ConnectCapabilityResponse(
        endpoint="127.0.0.1:50052", channel_id="camera"
    )
    atlas.DisconnectCapability.return_value = atlas_pb2.DisconnectCapabilityResponse(was_open=True)
    address = "unix-abstract:wrist-" + uuid.uuid4().hex
    monkeypatch.setenv("TEST_SOCKET", address)
    monkeypatch.setenv("PYTHONPATH", ":".join(map(str, (
        Path(__file__).resolve().parents[1], repo / "robots/dobot-nova5/python",
        Path(atlas_pb2.__file__).parent,
    ))))
    worker = Path(__file__).with_name("offline_worker.py")
    monkeypatch.setattr(driver, "_command", [*driver._command[:2], str(worker), *driver._command[4:]])
    with ThreadPoolExecutor(max_workers=4) as pool:
        server = grpc.server(pool)
        atlas_pb2_grpc.add_AtlasServicer_to_server(atlas, server)
        contracts.add_RobonixPrimitiveArmDobotNovaStatusServicer_to_server(
            SimpleNamespace(GetStatus=arm.status), server
        )
        contracts.add_RobonixPrimitiveCameraSnapshotServicer_to_server(
            SimpleNamespace(GetCameraImage=driver.snapshot), server
        )
        server.add_insecure_port(address)
        server.start()
        try:
            with grpc.insecure_channel(address) as channel:
                stub = contracts.RobonixPrimitiveCameraSnapshotStub(channel)
                if not capture_idle:
                    with pytest.raises(grpc.RpcError) as failure:
                        stub.GetCameraImage(camera_pb2.GetCameraImage_Request(), timeout=12)
                    assert failure.value.code() == grpc.StatusCode.UNAVAILABLE
                    atlas.DisconnectCapability.assert_called_once()
                    return
                response, call = stub.GetCameraImage.with_call(camera_pb2.GetCameraImage_Request(), timeout=12)
                image = response.image
                metadata = dict(call.trailing_metadata())
                sample = capture_sample(metadata.items())
                assert sample["capture_stability"]["feedback_samples"] == 2
                assert len(sample["T_base_flange"]) == 4
                del metadata["x-robonix-wrist-sample-bin"]
                assert metadata == {
                    "x-robonix-arm-session": "session",
                    "x-robonix-config-sha256": driver._command[-2],
                    "x-robonix-setup-sha256": driver._command[-1],
                }
        finally:
            server.stop(0).wait()
    atlas.ConnectCapability.assert_called_once()
    request = atlas.ConnectCapability.call_args.args[0]
    assert request.contract_id == "robonix/primitive/arm/dobot_nova/status"
    assert request.provider_id == "nova5_arm"
    assert atlas.DisconnectCapability.call_args.args[0].channel_id == "camera"
    assert image.header.frame_id == "nova5_wrist_camera_optical"
    assert image.header.stamp.sec == image.header.stamp.nanosec == 0
    assert (image.encoding, image.width, image.height, image.step) == ("bgr8", 8, 6, 24)
    assert image.data == bytes([5, 20, 220]) * 48
