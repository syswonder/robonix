"""Real Atlas/Executor verification checks used by smoke_mcp."""
import asyncio
from contextlib import ExitStack
import json
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import shlex
from unittest.mock import patch

import grpc
import atlas_pb2 as pb
import atlas_pb2_grpc
import pilot_pb2
import robonix_contracts_pb2_grpc as contracts

from robonix_api.atlas import _Atlas
from vlm_verifier.camera import CameraPool
from vlm_verifier.directory import CameraDirectory


def free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


async def ready(endpoint):
    async with grpc.aio.insecure_channel(endpoint) as channel:
        await asyncio.wait_for(channel.channel_ready(), 10)


async def check(entry, mcp_port, model, overlap=False, cameras=("wrist",)):
    """Assert one terminal result per node, original output, and fail-closed errors."""
    root = Path(__file__).resolve().parents[4]
    atlas_bin = os.environ.get("VLM_TEST_ATLAS_BIN", str(Path.home()/".cargo/bin/robonix-atlas"))
    executor_bin = os.environ.get("VLM_TEST_EXECUTOR_BIN", str(root/"target/debug/robonix-executor"))
    atlas_endpoint = f"127.0.0.1:{free_port()}"
    executor_endpoint = f"127.0.0.1:{free_port()}"
    processes = []
    with tempfile.TemporaryDirectory(prefix="vlm-executor-") as work:
        with open(Path(work)/"process.log", "w+") as log:
            try:
                processes.append(subprocess.Popen([
                    atlas_bin, "--listen", atlas_endpoint, "--capabilities", str(root/"capabilities"),
                ], stdout=log, stderr=log))
                await ready(atlas_endpoint)
                async with grpc.aio.insecure_channel(atlas_endpoint) as atlas_channel:
                    atlas = atlas_pb2_grpc.AtlasStub(atlas_channel)
                    for provider in cameras:
                        await atlas.RegisterPrimitive(pb.RegisterRequest(
                            id=provider, namespace="robonix/primitive/camera"))
                    await atlas.RegisterService(pb.RegisterRequest(
                        id="vlm_verifier", namespace="robonix/service/verifier"))
                    for provider in cameras:
                        await atlas.DeclareCapability(pb.DeclareCapabilityRequest(
                            provider_id=provider, contract_id="robonix/primitive/camera/rgb",
                            transport=pb.TRANSPORT_ROS2,
                            endpoint="/verifier_test/rgb" if provider == "wrist" else "/verifier_test/head_rgb",
                            params=pb.TransportParams(ros2=pb.Ros2Params())))
                    await atlas.DeclareCapability(pb.DeclareCapabilityRequest(
                        provider_id="vlm_verifier", contract_id="robonix/service/verifier/verify",
                        transport=pb.TRANSPORT_MCP, endpoint=f"http://127.0.0.1:{mcp_port}/mcp",
                        params=pb.TransportParams(mcp=pb.McpParams())))
                    for provider in (*cameras, "vlm_verifier"):
                        await atlas.DeclareCapability(pb.DeclareCapabilityRequest(
                            provider_id=provider, contract_id="robonix/lifecycle/driver",
                            transport=pb.TRANSPORT_GRPC, endpoint=f"127.0.0.1:{free_port()}",
                            params=pb.TransportParams(grpc=pb.GrpcParams(
                                service_name="robonix.contracts.RobonixLifecycleDriver",
                                method="/robonix.contracts.RobonixLifecycleDriver/Driver"))))
                        await atlas.SetLifecycleState(pb.SetLifecycleStateRequest(
                            id=provider, state=pb.STATE_INACTIVE))
                        await atlas.SetLifecycleState(pb.SetLifecycleStateRequest(
                            id=provider, state=pb.STATE_ACTIVE))
                    config = {"verification": {"overlap": overlap, "rules": [{
                        "target_contract_id": "robonix/system/executor/builtin/run_command",
                        "target_provider_id": "executor",
                        "verifier_provider_id": "vlm_verifier",
                        "verifier_args": ({"camera_provider_id": cameras[0]} if len(cameras) == 1
                                          else {"camera_provider_ids": list(cameras)}),
                    }]}}
                    processes.append(subprocess.Popen([
                        executor_bin, "--atlas", atlas_endpoint, "--listen", executor_endpoint,
                        "--id", "executor", "--config-json", json.dumps(config),
                    ], stdout=log, stderr=log, env=dict(os.environ, ROBONIX_WORKSPACE=work)))
                    await ready(executor_endpoint)
                    with patch.object(entry, "ATLAS", CameraDirectory(_Atlas(atlas_endpoint))), ExitStack() as cleanup:
                        cleanup.callback(lambda: entry.CAMERAS.close())
                        async with grpc.aio.insecure_channel(executor_endpoint) as channel:
                            stub = contracts.RobonixSystemExecutorExecuteStub(channel)
                            for mode in ("passed", "rejected", "unobservable", "malformed",
                                         "target_failed", "missing_camera"):
                                verify_after = mode not in ("missing_camera", "target_failed")
                                target_marker = Path(work)/f"{mode}-target"
                                successor_marker = Path(work)/f"{mode}-successor"
                                model.wait_for_marker = str(successor_marker) if overlap else None
                                model.verdict = (
                                    '{"observable":true,"passed":"true","detail":"invalid"}' if mode == "malformed"
                                    else {"observable": mode != "unobservable", "passed": mode == "passed", "detail": "visual evidence"})
                                if mode == "missing_camera":
                                    entry.CAMERAS.close()
                                    entry.CAMERAS = CameraPool(lambda: entry.ATLAS, entry.service.id)
                                    # Keep a valid view open to exercise cleanup after partial capture failure.
                                    for provider in cameras[1:]:
                                        await entry.CAMERAS.capture(provider)
                                    await atlas.Unregister(pb.UnregisterRequest(id="wrist"))
                                command = f"printf reached > {shlex.quote(str(target_marker))}\nprintf original-marker"
                                # Nonzero shell exit codes are successful calls with diagnostic output.
                                args = {} if mode == "target_failed" else {"command": command}
                                plan = pilot_pb2.Plan(
                                    plan_id=mode, session_id="vlm-smoke", root_index=0,
                                    nodes=[pilot_pb2.RtdlNode(node_kind=0, op_id="sequence", description="Verify before continuing", children=[1, 2]), pilot_pb2.RtdlNode(
                                        node_kind=2, op_id="pick", description="Pick up the red object",
                                        call=pilot_pb2.CapabilityCall(
                                            call_id=f"{mode}:{overlap}:{len(cameras)}:pick", provider_id="executor",
                                            contract_id="robonix/system/executor/builtin/run_command",
                                            args_json=json.dumps(args),
                                        )), pilot_pb2.RtdlNode(node_kind=2, op_id="successor", description="Record successor",
                                            call=pilot_pb2.CapabilityCall(call_id=mode+":successor", provider_id="executor",
                                                contract_id="robonix/system/executor/builtin/write_file",
                                                args_json=json.dumps({"path": str(successor_marker), "content": "reached"})))])
                                terminal = []
                                verifying = []
                                plan_failed = None
                                calls_before = model.calls
                                async for event in stub.Execute(plan, timeout=20):
                                    if event.HasField("plan_complete"):
                                        plan_failed = event.plan_complete.any_failed
                                    if event.HasField("node_state"):
                                        ns = event.node_state
                                        if ns.op_id == "pick" and ns.state == 7:
                                            verifying.append(ns)
                                        if ns.op_id == "pick" and ns.state in (2, 3, 4):
                                            terminal.append(ns)
                                assert len(terminal) == 1, terminal
                                assert plan_failed is (mode != "passed")
                                result = terminal[0].leaf_result
                                assert result.success is (mode == "passed"), result
                                assert target_marker.exists() is verify_after
                                assert bool(verifying) is (overlap and verify_after)
                                assert successor_marker.exists() is (mode == "passed" or (overlap and verify_after))
                                assert model.calls - calls_before == int(verify_after)
                                if mode == "missing_camera":
                                    assert not result.output, result
                                    assert "capability was not dispatched" in result.error, result
                                elif mode == "target_failed":
                                    assert "missing field" in result.error and "command" in result.error, result
                                else:
                                    assert "original-marker" in result.output, result
                                if mode == "rejected":
                                    assert result.error.startswith("result verification failed:"), result
                                if mode in ("unobservable", "malformed", "missing_camera"):
                                    assert result.error.startswith("result verification unavailable:"), result
                                if mode in ("rejected", "unobservable", "malformed"):
                                    assert "capability reported success" in result.error, result
                                if mode == "unobservable":
                                    assert "insufficient visual evidence" in result.error, result
                                print(f"PASS: cameras={cameras} overlap={overlap} {mode}; target={target_marker.exists()} successor={successor_marker.exists()}")
                    model.wait_for_marker = None
            except BaseException:
                log.flush()
                log.seek(0)
                print(log.read()[-6000:])
                raise
            finally:
                for process in reversed(processes):
                    process.terminate()
                for process in reversed(processes):
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
