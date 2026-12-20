# SPDX-License-Identifier: MulanPSL-2.0
"""Exercise a local pick provider through Atlas, Executor and Pilot."""
import json
import os
from contextlib import ExitStack
from http.server import ThreadingHTTPServer
from pathlib import Path
import re
import shutil
import socket
import subprocess
import threading
import time

import grpc
import uvicorn
from mcp.server.fastmcp import FastMCP
import atlas_pb2 as pb
import atlas_pb2_grpc
import pilot_pb2
import robonix_contracts_pb2_grpc as contracts
from fake_vlm import server

ROOT = Path(__file__).resolve().parents[2]
CONTRACT = "robonix/skill/pick/pick"


def port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def register(channel, endpoint):
    atlas = atlas_pb2_grpc.AtlasStub(channel)
    atlas.RegisterSkill(pb.RegisterRequest(id="gripper", namespace="robonix/skill/pick"))
    atlas.DeclareCapability(pb.DeclareCapabilityRequest(
        provider_id="gripper", contract_id=CONTRACT, transport=pb.TRANSPORT_MCP,
        endpoint=endpoint, params=pb.TransportParams(mcp=pb.McpParams())))
    atlas.DeclareCapability(pb.DeclareCapabilityRequest(
        provider_id="gripper", contract_id="robonix/lifecycle/driver",
        transport=pb.TRANSPORT_GRPC, endpoint=f"127.0.0.1:{port()}",
        params=pb.TransportParams(grpc=pb.GrpcParams(
            service_name="robonix.contracts.RobonixLifecycleDriver",
            method="/robonix.contracts.RobonixLifecycleDriver/Driver"))))
    for state in (pb.STATE_INACTIVE, pb.STATE_ACTIVE):
        atlas.SetLifecycleState(pb.SetLifecycleStateRequest(id="gripper", state=state))


def plan(leaves, caps):
    leaf = leaves[-1] if leaves else {}
    retry = (len(leaves) == 1 and leaf.get("contract_id") == CONTRACT
             and leaf.get("success") is False
             and re.search(r"JEV_STOPPED (wrong|drop|stall)\b", leaf.get("error", "")))
    if (not leaves or retry) and "gripper.pick_pick" in caps:
        action = "retarget" if leaves else "start"
        node = dict(op="do", cap="gripper.pick_pick", args=dict(action=action))
        step = dict(status="in_progress", rtdl=dict(op="sequence", children=[node]))
        return server.build_envelope(step, caps, {}, [], set())
    ok = leaf.get("contract_id") == CONTRACT and leaf.get("success") is True
    envelope = server.terminal_envelope("complete" if ok else "halted")
    if not ok:
        envelope["task_updates"][0].update(status="failed", status_reason="no safe retry")
    return envelope


class Planner(server.Handler):
    def do_POST(self):
        request = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        messages = request["messages"]
        caps = server.advertised_caps(messages)
        leaves = server._leaf_results_from_messages(messages)
        self._stream_envelope(request, plan(leaves, caps))


def exercise(dest, pick):
    with ExitStack() as stack:
        log = stack.enter_context((dest / "services.log").open("w"))
        env = dict(PATH=os.environ["PATH"], HOME=str(dest), ROBONIX_WORKSPACE=str(dest),
                   ROBONIX_DATA_DIR=str(dest), ROBONIX_SESSION_DIR=str(dest / "sessions"),
                   ROBONIX_PILOT_MAX_TOOL_ROUNDS="4")

        def start(name, address, *args):
            proc = subprocess.Popen([ROOT / "target/debug" / ("robonix-" + name),
                                     "--listen", address, *args], env=env, cwd=dest,
                                    stdout=log, stderr=log)
            stack.enter_context(proc)
            stack.callback(proc.terminate)
            channel = stack.enter_context(grpc.insecure_channel(address))
            grpc.channel_ready_future(channel).result(timeout=8)
            return channel

        catalog = dest / "capabilities"
        shutil.copytree(ROOT / "capabilities", catalog)
        shutil.copytree(Path(__file__).parent / "fixture", catalog, dirs_exist_ok=True)
        atlas = f"127.0.0.1:{port()}"
        channel = start("atlas", atlas, "--capabilities", str(catalog))
        mcp_port = port()
        mcp = FastMCP("gripper", host="127.0.0.1", port=mcp_port, stateless_http=True, json_response=True)
        mcp.tool(name="pick")(pick)
        app = uvicorn.Server(uvicorn.Config(mcp.streamable_http_app(), host="127.0.0.1",
                                            port=mcp_port, log_level="warning"))
        worker = threading.Thread(target=app.run, daemon=True)
        worker.start()
        stack.callback(worker.join, 5)
        stack.callback(setattr, app, "should_exit", True)
        for _ in range(100):
            if app.started:
                break
            if not worker.is_alive():
                raise RuntimeError("MCP server exited")
            time.sleep(.05)
        else:
            raise TimeoutError("MCP startup")
        register(channel, f"http://127.0.0.1:{mcp_port}/mcp")
        start("executor", f"127.0.0.1:{port()}", "--atlas", atlas, "--id", "executor")
        planner = stack.enter_context(ThreadingHTTPServer(("127.0.0.1", 0), Planner))
        threading.Thread(target=planner.serve_forever, daemon=True).start()
        stack.callback(planner.shutdown)
        pilot = start("pilot", f"127.0.0.1:{port()}", "--atlas", atlas,
                      "--vlm-upstream", f"http://127.0.0.1:{planner.server_port}/v1",
                      "--vlm-api-key", "test", "--vlm-model", "fake-vlm",
                      "--vlm-context-window-tokens", "64000")
        task = pilot_pb2.Task(task_id="trial", session_id="episode", text="Lift and carry the red block right.")
        status = None
        for event in contracts.RobonixSystemPilotStub(pilot).SubmitTask(task, timeout=100):
            if event.HasField("task_state"):
                status = event.task_state.status
            with (dest / "events.log").open("a") as events:
                print(event, file=events)
        return status
