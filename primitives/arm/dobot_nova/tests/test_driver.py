# SPDX-License-Identifier: MulanPSL-2.0
"""Use generated clients and the shared Driver over a local Unix socket."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
import uuid
from unittest.mock import Mock

import grpc
import pytest
from google.protobuf.empty_pb2 import Empty
from robonix_api import lifecycle

import dobot_nova_pb2
import geometry_msgs_pb2
import lifecycle_pb2
import robonix_contracts_pb2_grpc as services

from dobot_nova import driver
from dobot_nova.hardware import Hardware


@pytest.mark.parametrize("standalone,speed", [(True, 20), (False, 50)])
def test_driver_round_trip(monkeypatch, settings, controller, tmp_path, standalone, speed):
    path = Path(settings["calibration_config"])
    config = json.loads(path.read_text())
    config["motion"]["speed_mm_s"] = speed
    path.write_text(json.dumps(config))
    settings["speed_mm_s"] = speed
    monkeypatch.setattr(driver, "hardware", Hardware())
    provider = driver.arm
    instance, register, base, _, _ = lifecycle.build_lifecycle_servicer(
        provider.namespace, services, lifecycle_pb2.Driver_Response,
        on_init=provider._on_init, on_activate=provider._on_activate,
        on_deactivate=provider._on_deactivate, on_shutdown=provider._on_shutdown)
    address = f"unix-abstract:dobot-test-{uuid.uuid4().hex}"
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
                if not standalone:
                    settings.pop("require_task_owner")
                init = lifecycle_pb2.Driver_Request(command=lifecycle.CMD_INIT, config_json=json.dumps(settings))
                assert call(init, timeout=3).state == "inactive"
                controller.Connect.assert_not_called()
                assert call(lifecycle_pb2.Driver_Request(command=lifecycle.CMD_ACTIVATE), timeout=3).ok
                if standalone:
                    check_standard_client(address, tmp_path)
                else:
                    root = Path(__file__).resolve().parents[1]
                    imports = os.pathsep.join([str(root), str(root / "rbnx-build/codegen/proto_gen")])
                    subprocess.run([sys.executable, "-B", __file__, address, str(tmp_path)],
                                   env={**os.environ, "PYTHONPATH": imports}, timeout=15, check=True)
                assert call(lifecycle_pb2.Driver_Request(command=lifecycle.CMD_DEACTIVATE), timeout=3).ok
                assert call(lifecycle_pb2.Driver_Request(command=lifecycle.CMD_SHUTDOWN), timeout=3).ok
                controller.Disconnect.assert_called_once()
                controller.motion.MovL.assert_called_once()
                assert controller.motion.MovL.call_args.kwargs["speed"] == speed
        finally:
            server.stop(0).wait(3)


def check_standard_client(address, directory):
    from robonix_api.atlas_types import Channel, GrpcParams, Transport
    from robonix_api.channel import _ChannelClient

    contract = "robonix/primitive/arm/pos_command"
    atlas = Mock()
    atlas._allocate_channel.return_value = Channel(
        "independent_arm", contract, Transport.GRPC, address, "test",
        GrpcParams(service_name="RobonixPrimitiveArmPosCommand", method="PosCommand"))
    client = _ChannelClient(atlas)
    client._descriptor = Mock(return_value=Mock(mode="topic_in"))
    pose = {"position": {"x": .6, "y": -.02, "z": .086}, "orientation": {"x": 1}}
    with client.connect(consumer_id="example", provider_id="independent_arm",
                        contract_id=contract, transport=Transport.GRPC) as channel:
        owner = directory / "owner"
        owner.touch(mode=0o600)
        owner.write_text("someone-else")
        with pytest.raises(RuntimeError, match="owner"):
            channel.call([pose], timeout=3)
        owner.unlink()
        assert channel.call([pose], timeout=3) == Empty()


def check_feedback(channel):
    read = services.RobonixPrimitiveArmDobotNovaStatusStub(channel).GetStatus
    snapshot = read(dobot_nova_pb2.GetStatus_Request(after_sequence=-1), timeout=3)
    sample, = snapshot.arm_samples
    assert sample.mode == 5 and sample.enabled and sample.capture_idle and not sample.error
    assert sample.flange_pose_mm_deg[2] == 260
    assert sample.received_at > 0 and sample.controller_timestamp > 0
    follow = dobot_nova_pb2.GetStatus_Request(session_id=snapshot.session_id, after_sequence=sample.sequence)
    assert not read(follow, timeout=3).arm_samples
    poses = services.RobonixPrimitiveArmEndPoseStub(channel).EndPose(Empty(), timeout=3)
    assert next(poses).position.z == pytest.approx(.086)
    poses.cancel()
    states = services.RobonixPrimitiveArmJointStatesStub(channel).JointStates(Empty(), timeout=3)
    state = next(states)
    assert state.header.frame_id == "base_link"
    assert len(state.name) == len(state.velocity) == len(state.position) == 6
    assert not state.effort
    states.cancel()


def check_commands(channel, directory):
    send = services.RobonixPrimitiveArmPosCommandStub(channel).PosCommand
    pose = geometry_msgs_pb2.Pose(position=geometry_msgs_pb2.Point(x=.6, y=-.02, z=.086),
                                  orientation=geometry_msgs_pb2.Quaternion(x=1))
    for targets in ([], [pose, pose]):
        with pytest.raises(grpc.RpcError) as invalid:
            send(iter(targets), timeout=3)
        assert invalid.value.code() == grpc.StatusCode.INVALID_ARGUMENT
    with pytest.raises(grpc.RpcError) as missing:
        send(iter([pose]), timeout=3)
    assert missing.value.code() == grpc.StatusCode.FAILED_PRECONDITION
    owner = directory / "owner"
    owner.touch(mode=0o600)
    owner.write_text("job-7\n")
    read = services.RobonixPrimitiveArmDobotNovaStatusStub(channel).GetStatus
    snapshot = read(dobot_nova_pb2.GetStatus_Request(after_sequence=-1), timeout=3)
    digest = hashlib.sha256((directory / "installation.json").read_bytes()).hexdigest()
    metadata = (("x-robonix-task-id", "job-7"), ("x-robonix-arm-session", snapshot.session_id),
                ("x-robonix-config-sha256", digest))
    for bad in ((), (("x-robonix-task-id", "wrong"),), metadata * 2, metadata[:1],
                metadata[:2] + (("x-robonix-config-sha256", "wrong"),), metadata + metadata[1:2]):
        with pytest.raises(grpc.RpcError) as mismatch:
            send(iter([pose]), metadata=bad, timeout=3)
        assert mismatch.value.code() == grpc.StatusCode.FAILED_PRECONDITION
    assert send(iter([pose]), metadata=metadata, timeout=3) == Empty()


def test_status_preserves_over_limit_samples(arm, controller, monkeypatch):
    monkeypatch.setattr(driver, "hardware", arm)
    request = dobot_nova_pb2.GetStatus_Request(after_sequence=-1)
    first = driver.status(request, None)
    for z in (.1, -.11, 0.):
        controller.packet.tcp_speed_actual.values[2] = z
        controller.tick()
    request.after_sequence = first.arm_samples[0].sequence
    request.session_id = first.session_id
    samples = driver.status(request, None).arm_samples
    assert all(row.capture_idle for row in samples)
    assert [row.stationary for row in samples] == [True, False, True]
    assert dobot_nova_pb2.Feedback.DESCRIPTOR.fields_by_name["stationary"].number == 7
    assert not any(row.error for row in samples)
    controller.motion.MovL.assert_not_called()


def test_motion_vectors_require_a_joint_aware_reader(monkeypatch):
    state = dict(mode=5, enabled=True, capture_idle=True, stationary=False, error=False,
                 tcp_linear_mm_s=[.15, 0, 0], joint_position_deg=[1, 2, 3, 4, 5, 6],
                 joint_speed_deg_s=[-.08, 0, 0, 0, 0, 0])
    row = dict(sequence=1, received_at=100., controller_timestamp=10,
               flange_pose_mm_deg=[0.] * 6, state=state)
    monkeypatch.setattr(driver.hardware, "status", Mock(return_value=dict(
        session_id="arm", arm_samples=[row], busy=False, fault="")))
    request = dobot_nova_pb2.GetStatus_Request(after_sequence=-1)
    old = driver.status(request, None).arm_samples[0]
    assert not old.stationary and not old.tcp_linear_mm_s and not old.joint_speed_deg_s
    request.include_joints = True
    new = driver.status(request, None).arm_samples[0]
    assert not new.stationary
    for key in ("tcp_linear_mm_s", "joint_position_deg", "joint_speed_deg_s"):
        assert list(getattr(new, key)) == state[key]


def test_open_stream_cannot_cross_reactivation(arm, controller, monkeypatch):
    monkeypatch.setattr(driver, "hardware", arm)
    context = Mock()
    context.abort.side_effect = RuntimeError("aborted")

    def stream():
        yield geometry_msgs_pb2.Pose(position=geometry_msgs_pb2.Point(x=.6, y=-.02, z=.086),
                                     orientation=geometry_msgs_pb2.Quaternion(x=1))
        arm.deactivate()
        arm.activate()

    feedback = driver.joint_states(Empty(), context)
    next(feedback)
    with pytest.raises(RuntimeError, match="aborted"):
        driver.pos_command(stream(), context)
    assert context.abort.call_args.args[0] == grpc.StatusCode.FAILED_PRECONDITION
    controller.motion.MovL.assert_not_called()
    with pytest.raises(RuntimeError, match="aborted"):
        next(feedback)


def test_missing_file_error_hides_local_path(tmp_path):
    missing = str(tmp_path / "private.json")
    result = driver.initialize({"calibration_config": missing, "operation_dir": str(tmp_path)})
    assert isinstance(result, driver.Err)
    assert missing not in result.message


def test_launch_is_local_before_registration(monkeypatch, controller):
    monkeypatch.setenv("ROBONIX_PROVIDER_BIND_HOST", "0.0.0.0")
    monkeypatch.setenv("ROBONIX_ADVERTISE_HOST", "0.0.0.0")
    monkeypatch.delitem(sys.modules, "dobot_nova.driver")
    run = Mock()
    monkeypatch.setattr(driver.Primitive, "run", run)
    module = runpy.run_module("dobot_nova.driver", run_name="__main__")
    run.assert_called_once()
    assert module["arm"]._bind_host == "127.0.0.1"
    assert os.environ["ROBONIX_ADVERTISE_HOST"] == "127.0.0.1"
    controller.Connect.assert_not_called()


if __name__ == "__main__":
    with grpc.insecure_channel(sys.argv[1]) as client:
        check_feedback(client)
        check_commands(client, Path(sys.argv[2]))
