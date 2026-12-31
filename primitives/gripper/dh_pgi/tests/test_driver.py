# SPDX-License-Identifier: MulanPSL-2.0
"""Use generated clients and the shared Driver over a local Unix socket."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import uuid
from unittest.mock import Mock

import grpc
import pytest
from google.protobuf.empty_pb2 import Empty
from robonix_api import lifecycle
from robonix_device_guard import Guard

import dh_pgi_pb2
import gripper_pb2
import lifecycle_pb2
import robonix_contracts_pb2_grpc as services

from dh_pgi import driver, hardware
from dh_pgi.hardware import Hardware
from simulated_pgi import settled


@pytest.mark.parametrize("standalone", [True, False])
def test_driver_round_trip(monkeypatch, settings, port, tmp_path, standalone):
    monkeypatch.setattr(driver, "hardware", Hardware())
    provider = driver.gripper
    instance, register, base, _, _ = lifecycle.build_lifecycle_servicer(
        provider.namespace, services, lifecycle_pb2.Driver_Response,
        on_init=provider._on_init, on_activate=provider._on_activate,
        on_deactivate=provider._on_deactivate, on_shutdown=provider._on_shutdown)
    address = f"unix-abstract:pgi-test-{uuid.uuid4().hex}"
    with ThreadPoolExecutor(6) as workers:
        server = grpc.server(workers)
        register(instance, server)
        for contract, fn, _ in provider._grpc_handlers:
            cls, method, add, _ = lifecycle.resolve_servicer(contract, services)
            add(lifecycle.bind_user_handler(cls, method, fn)(), server)
        server.add_insecure_port(address)
        server.start()
        try:
            with grpc.insecure_channel(address) as channel:
                call = getattr(services, base + "Stub")(channel).Driver
                if standalone:
                    Path(settings["calibration_config"]).write_text('{"motion_enabled": true}')
                else:
                    settings.pop("require_task_owner")
                    port.registers.update({0x0200: 0, 0x0101: 100, 0x0104: 100})
                init = lifecycle_pb2.Driver_Request(command=lifecycle.CMD_INIT, config_json=json.dumps(settings))
                assert call(init, timeout=3).state == "inactive"
                assert not port.reads
                assert call(lifecycle_pb2.Driver_Request(command=lifecycle.CMD_ACTIVATE), timeout=3).ok
                assert not port.preparations
                if standalone:
                    check_standard_client(address, tmp_path)
                else:
                    root = Path(__file__).resolve().parents[1]
                    imports = os.pathsep.join([str(root), str(root / "rbnx-build/codegen/proto_gen")])
                    subprocess.run([sys.executable, "-B", __file__, address, str(tmp_path)],
                                   env={**os.environ, "PYTHONPATH": imports}, timeout=15, check=True)
                    assert port.preparations == [(0x0100, 1), (0x0101, 20), (0x0104, 1)]
                assert call(lifecycle_pb2.Driver_Request(command=lifecycle.CMD_DEACTIVATE), timeout=3).ok
                assert call(lifecycle_pb2.Driver_Request(command=lifecycle.CMD_SHUTDOWN), timeout=3).ok
                port.close.assert_called_once()
                assert port.targets == ([480] if standalone else [300])
        finally:
            server.stop(0).wait(3)


def test_custom_line_and_fingertips(monkeypatch, settings, port):
    device = Hardware()
    monkeypatch.setattr(driver, "hardware", device)
    port.slave_id = 7
    port.baudrate = 9600
    port.registers.update({0x0101: 30, 0x0104: 5})
    Path(settings["calibration_config"]).write_text('{"motion_enabled": true}')
    device.initialize(dict(settings, baudrate=9600, slave_id=7, force_setpoint_percent=30,
                           speed_setpoint_percent=5, min_opening_width_m=.008, max_opening_width_m=.068))
    device.activate()
    try:
        assert hardware.serial.Serial.call_args.kwargs["baudrate"] == 9600
        info = driver.info(None, None)
        assert (info.min_opening_width_m, info.max_opening_width_m) == (.008, .068)
        assert not info.move_speed_configurable
        for target, raw in ((.0368, 480), (.038, 500)):
            assert driver.move(gripper_pb2.Move_Request(opening_width_m=target), None).ok
            settled(device)
            result = driver.get_state(None, None)
            assert result.ok and not result.faults and result.state.opening_width_valid
            assert result.state.opening_width_m == pytest.approx(target)
            assert port.targets[-1] == raw
        port.registers[0x0104] = 1
        assert not driver.move(gripper_pb2.Move_Request(opening_width_m=.0368), None).ok
        assert port.targets == [480, 500]
    finally:
        port.registers[0x0104] = 5
        device.deactivate()


def check_standard_client(address, directory):
    from robonix_api.atlas_types import Channel, GrpcParams, Transport
    from robonix_api.channel import _ChannelClient

    contract = "robonix/primitive/gripper/move"
    atlas = Mock()
    atlas._wire_stub.Query.return_value.providers = []
    atlas._allocate_channel.return_value = Channel(
        "independent_pgi", contract, Transport.GRPC, address, "test",
        GrpcParams(service_name="RobonixPrimitiveGripperMove", method="Move"))
    client = _ChannelClient(atlas)
    client._descriptor = Mock(return_value=Mock(mode="rpc"))
    request = {"opening_width_m": 0.0384}
    with client.connect(consumer_id="other_arm", provider_id="independent_pgi",
                        contract_id=contract, transport=Transport.GRPC) as channel:
        owner = directory / "owner"
        owner.touch(mode=0o600)
        owner.write_text("someone-else")
        assert not channel.call(request, timeout=3).ok
        owner.unlink()
        assert channel.call(request, timeout=3).ok


def check_feedback(channel):
    info = services.RobonixPrimitiveGripperInfoStub(channel).GetGripperInfo(
        gripper_pb2.GetGripperInfo_Request(), timeout=3)
    assert info.ok and info.opening_width_range_valid
    assert (info.min_opening_width_m, info.max_opening_width_m) == (0.0, 0.080)
    assert not info.gripping_force_range_valid and not info.move_speed_configurable
    assert not info.grip_without_expected_object_width_supported
    assert not info.grip_with_expected_object_width_supported
    raw = services.RobonixPrimitiveGripperDhPgiStatusStub(channel).GetStatus
    sample = raw(dh_pgi_pb2.GetStatus_Request(), timeout=3)
    assert sample.session_id and sample.stamp.sec > 0 and not sample.fault
    assert sample.hand.position_raw == 500 and sample.hand.force_setpoint_percent == 20
    with pytest.raises(grpc.RpcError) as stale:
        raw(dh_pgi_pb2.GetStatus_Request(session_id="old"), timeout=3)
    assert stale.value.code() == grpc.StatusCode.FAILED_PRECONDITION
    stream = services.RobonixPrimitiveGripperStateStub(channel).State(Empty(), timeout=3)
    current = next(stream)
    assert current.opening_width_valid and current.opening_width_m == 0.040
    assert current.grasp_state == gripper_pb2.GraspState.NOT_HOLDING
    assert current.motion_state == gripper_pb2.MotionState.STOPPED
    assert next(stream).stamp != current.stamp
    stream.cancel()


def check_commands(channel, directory):
    send = services.RobonixPrimitiveGripperMoveStub(channel).Move
    command = gripper_pb2.Move_Request(opening_width_m=0.024)
    assert not send(command, timeout=3).ok
    owner = directory / "owner"
    owner.touch(mode=0o600)
    owner.write_text("task-5\n")
    read = services.RobonixPrimitiveGripperDhPgiStatusStub(channel).GetStatus
    sample = read(dh_pgi_pb2.GetStatus_Request(), timeout=3)
    assert sample.fault and sample.hand.initialization_raw == 0
    assert sample.hand.force_setpoint_percent == sample.hand.speed_setpoint_percent == 100
    digest = hashlib.sha256((directory / "installation.json").read_bytes()).hexdigest()
    metadata = (("x-robonix-task-id", "task-5"), ("x-robonix-gripper-session", sample.session_id),
                ("x-robonix-config-sha256", digest))
    with closing(Guard(directory)) as arm:
        arm.publish_session("arm-session", digest)
        prepare = services.RobonixPrimitiveGripperDhPgiPrepareStub(channel).Prepare
        request = dh_pgi_pb2.Prepare_Request(session_id=sample.session_id)
        assert not prepare(request, metadata=metadata, timeout=3).ok
        metadata += (("x-robonix-arm-session", "arm-session"),)
        assert prepare(request, metadata=metadata, timeout=3).ok
        check_feedback(channel)
        check_move(channel, send, command, metadata)


def check_move(channel, send, command, metadata):
    for bad in ((), metadata * 2, (("x-robonix-task-id", "another"),), metadata[:1],
                metadata[:2] + (("x-robonix-config-sha256", "wrong"),), metadata + metadata[1:2]):
        assert not send(command, metadata=bad, timeout=3).ok
    for speed in (-1.0, 0.01, 1.0, 1.1, float("nan"), float("inf")):
        bad_speed = gripper_pb2.Move_Request(opening_width_m=0.0384, relative_speed=speed)
        result = send(bad_speed, metadata=metadata, timeout=3)
        assert not result.ok and result.message
    for width in (0.04004, 0.48, -0.1, float("nan"), float("inf"), 0.040):
        result = send(gripper_pb2.Move_Request(opening_width_m=width), metadata=metadata, timeout=3)
        assert not result.ok and result.message
    assert send(command, metadata=metadata, timeout=3).ok
    result = services.RobonixPrimitiveGripperGetStateStub(channel).GetGripperState(
        gripper_pb2.GetGripperState_Request(), timeout=3)
    assert result.ok and not result.faults
    assert result.state.opening_width_valid and result.state.opening_width_m == pytest.approx(0.024)
    assert result.state.motion_state == gripper_pb2.MotionState.STOPPED
    assert result.state.grasp_state == gripper_pb2.GraspState.NOT_HOLDING


@pytest.mark.parametrize("status,grasp,motion", [
    (0, "UNKNOWN", "MOVING"), (1, "NOT_HOLDING", "STOPPED"), (2, "HOLDING", "STOPPED"),
    (3, "UNKNOWN", "UNKNOWN"), (44, "UNKNOWN", "UNKNOWN")])
def test_invalid_and_contact_feedback(monkeypatch, pgi, port, status, grasp, motion):
    monkeypatch.setattr(driver, "hardware", pgi)
    port.registers[0x0201] = status
    result = driver.get_state(None, None)
    assert result.ok and result.state.opening_width_valid and result.state.opening_width_m == 0.040
    assert result.state.grasp_state == getattr(gripper_pb2.GraspState, grasp)
    assert result.state.motion_state == getattr(gripper_pb2.MotionState, motion)
    assert bool(result.faults) == (status not in (1, 2))
    port.failure = "crc"
    result = driver.get_state(None, None)
    assert not result.ok and not result.HasField("state")


@pytest.mark.parametrize("address,value", [(0x0200, 0), (0x0200, 2), (0x0202, 1001)])
def test_unusable_position_invalidates_opening(monkeypatch, pgi, port, address, value):
    monkeypatch.setattr(driver, "hardware", pgi)
    port.registers[address] = value
    result = driver.get_state(None, None)
    assert result.ok and result.faults and not result.state.opening_width_valid


def test_contact_reports_measured_gap_instead_of_target(monkeypatch, pgi, port):
    monkeypatch.setattr(driver, "hardware", pgi)
    port.registers.update({0x0201: 2, 0x0103: 480})
    result = driver.get_state(None, None)
    assert result.ok and result.state.grasp_state == gripper_pb2.GraspState.HOLDING
    assert result.state.opening_width_valid and result.state.opening_width_m == 0.040


if __name__ == "__main__":
    with grpc.insecure_channel(sys.argv[1]) as client:
        check_commands(client, Path(sys.argv[2]))
