# SPDX-License-Identifier: MulanPSL-2.0
"""Run from test_sentinel_keystone.sh with its generated gRPC modules."""

from concurrent import futures
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import subprocess
import sys
import threading
import time

if __name__ == "__main__":
    import grpc
    import atlas_pb2 as pb
    import atlas_pb2_grpc
    import executor_pb2
    import pilot_pb2
    import robonix_contracts_pb2_grpc as contracts
    from sentinel_pb2 import CheckCallDecision as Decision, CheckCallInput as Input, DispatchState

    atlas_addr, binary = sys.argv[1:]
    executor = "executor-check"
    sentinel = "external-sentinel"
    seen = {}
    confirmed = threading.Event()
    initializing = threading.Event()
    resume = threading.Event()
    sibling_ready = threading.Event()
    sibling_canceled = threading.Event()
    navigation = "robonix/service/navigation/navigate"


    class Navigation(BaseHTTPRequestHandler):
        """Lose the first status observation while the async execution continues."""

        status_calls = 0

        def do_POST(self):
            req = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            if "id" not in req:
                self.send_response(202)
                self.end_headers()
                return
            if req["method"] == "initialize":
                initializing.set()
                assert resume.wait(5)
                result = dict(protocolVersion=req["params"]["protocolVersion"], capabilities={"tools": {}},
                              serverInfo={"name": "navigation", "version": "1"})
            else:
                if req["params"]["name"] == "navigate":
                    data = {"accepted": True, "run_id": "run-1"}
                else:
                    assert req["params"]["name"] == "status"
                    assert req["params"]["arguments"] == {"run_id": "run-1"}
                    Navigation.status_calls += 1
                    data = {} if Navigation.status_calls == 1 else {"state": "SUCCEEDED"}
                result = {"content": [{"type": "text", "text": json.dumps(data)}]}
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(json.dumps(dict(jsonrpc="2.0", id=req["id"], result=result)).encode())

        def log_message(self, *args):
            pass


    class Sentinel(contracts.RobonixSystemSentinelCheckCallServicer):
        def CheckCall(self, requests, context):
            before = next(requests)
            if before.timing == Input.AFTER:
                events = seen[before.execution_id]
                if events[0].plan_id == "recover":
                    assert events[-1].dispatch_state == DispatchState.TERMINATION_UNCONFIRMED
                    assert before.dispatch_state == DispatchState.TERMINATION_CONFIRMED
                    assert before.state == events[-1].state and before.result == events[-1].result
                    confirmed.set()
                yield Decision(execution_id=before.execution_id, timing=Input.AFTER)
                return
            key = before.plan_id
            assert before.timing == Input.BEFORE and before.execution_id
            assert before.dispatch_state == DispatchState.UNSPECIFIED
            assert not before.identity_known and not before.roles
            assert before.call.provider_id == {"prepare": sentinel, "recover": sentinel,
                                               "missing": "absent"}.get(key, executor)
            assert before.execution_id not in seen
            events = seen[before.execution_id] = [before]
            sibling = before.call.call_id == "sibling"
            monitor = not sibling and key in ("stop", "silent", "disconnect", "late", "missing",
                                              "prepare", "no-after", "no-limit")
            yield Decision(
                execution_id="wrong" if key == "mismatch" else before.execution_id,
                timing=Input.BEFORE,
                effect=Decision.UNSPECIFIED if key == "invalid" else Decision.ALLOW,
                while_check=monitor, after_check=key != "no-after",
                max_silence_ms=250 if monitor and key != "no-limit" else 0,
            )
            if key in ("invalid", "mismatch", "no-after", "no-limit"):
                return
            if sibling:
                sibling_ready.set()
            if monitor and key not in ("missing", "prepare"):
                start = next(requests)
                events.append(start)
                assert start.timing == Input.WHILE and start.started_at_ns > 0
                assert start.dispatch_state == DispatchState.UNSPECIFIED
                assert start.execution_id == before.execution_id
                if key == "disconnect":
                    return
                if key == "stop":
                    # Stay active beyond the initial deadline before requesting a stop.
                    for _ in range(4):
                        time.sleep(0.08)
                        yield Decision(execution_id=start.execution_id, timing=Input.WHILE,
                                       effect=Decision.ALLOW)
                    yield Decision(execution_id=start.execution_id, timing=Input.WHILE,
                                   effect=Decision.STOP, messages=["stop test"])
            end = next(requests)
            events.append(end)
            assert end.timing == Input.AFTER and end.execution_id == before.execution_id
            assert end.dispatch_state in (DispatchState.NOT_DISPATCHED,
                                          DispatchState.TERMINATION_UNCONFIRMED,
                                          DispatchState.TERMINATION_CONFIRMED)
            assert end.result.call_id == before.call.call_id
            if sibling:
                if end.state == 4:
                    sibling_canceled.set()
            elif key == "late":
                assert sibling_ready.wait(2)
                yield Decision(execution_id=end.execution_id, timing=Input.WHILE,
                               effect=Decision.STOP, messages=["late stop"])
                assert sibling_canceled.wait(2), "STOP must take effect before AFTER is acknowledged"
            if key != "after-error":
                yield Decision(execution_id=end.execution_id, timing=Input.AFTER, messages=["checked"])


    def exercise(channel):
        stub = contracts.RobonixSystemExecutorExecuteStub(channel)
        for key, state in (("success", 2), ("after-error", 2), ("invalid", 3), ("mismatch", 3),
                           ("no-after", 3), ("no-limit", 3), ("missing", 3),
                           ("stop", 4), ("silent", 4), ("disconnect", 4), ("success", 2),
                           ("late", 4), ("prepare", 4), ("recover", 3)):
            command = "sleep 12" if key in ("stop", "silent", "disconnect") else "true"
            call = pilot_pb2.CapabilityCall(
                call_id="same", provider_id=executor, args_json=json.dumps({"command": command}),
                contract_id="robonix/system/executor/builtin/run_command",
            )
            if key in ("prepare", "recover"):
                call = pilot_pb2.CapabilityCall(call_id="async", provider_id=sentinel,
                                                args_json="{}", contract_id=navigation)
            if key == "missing":
                call.provider_id = "absent"
            plan = pilot_pb2.Plan(plan_id=key, nodes=[
                pilot_pb2.RtdlNode(node_kind=2, op_id="test", description=key, call=call)
            ])
            if key == "late":
                plan.nodes.add(node_kind=2, op_id="sibling", description="sibling", call=pilot_pb2.CapabilityCall(
                    call_id="sibling", provider_id=executor, contract_id=call.contract_id,
                    args_json=json.dumps({"command": "sleep 12"}),
                ))
                plan.nodes.add(node_kind=1, op_id="parallel", description="parallel", children=[0, 1])
                plan.root_index = 2
            stream = stub.Execute(plan, timeout=8)
            if key == "prepare":
                assert initializing.wait(3)
                control = contracts.RobonixSystemExecutorControlPlanStub(channel)
                assert control.ControlPlan(executor_pb2.ControlPlan_Request(
                    action="cancel", plan_id=key, wait_ms=1), timeout=2).success
                resume.set()
            events = list(stream)
            if key == "late":
                assert sibling_canceled.is_set()
                events = [e for e in events if e.node_state.op_id != "sibling"]
            leaf, = [e.node_state for e in events if e.node_state.HasField("leaf_result")]
            assert leaf.state == state and leaf.leaf_result.success == (state == 2), events
            if key == "after-error":
                assert "Sentinel AFTER failed" in leaf.operator_detail, leaf
            if key == "late":
                assert "late stop" in leaf.leaf_result.error, leaf
                assert leaf.operator_detail == "checked", leaf
            if key == "stop":
                assert "stop test" in leaf.leaf_result.error, leaf
                assert "command canceled" in leaf.leaf_result.error, leaf
                assert list(seen.values())[-1][-1].result.error == leaf.leaf_result.error
            if key in ("missing", "prepare"):
                before, end = list(seen.values())[-1]
                assert end.timing == Input.AFTER and end.state == state, end
                assert end.dispatch_state == DispatchState.NOT_DISPATCHED, end
            if key in ("success", "stop", "silent"):
                end = list(seen.values())[-1][-1]
                assert end.state == state, end
                assert end.dispatch_state == DispatchState.TERMINATION_CONFIRMED, end
                assert leaf.operator_detail == "checked", leaf
        assert confirmed.wait(8), seen
        assert len(seen) == 15


    with grpc.insecure_channel(atlas_addr) as connection, futures.ThreadPoolExecutor(2) as pool:
        atlas = atlas_pb2_grpc.AtlasStub(connection)
        server = grpc.server(pool)
        contracts.add_RobonixSystemSentinelCheckCallServicer_to_server(Sentinel(), server)
        port = server.add_insecure_port("127.0.0.1:0")
        server.start()
        mcp = HTTPServer(("127.0.0.1", 0), Navigation)
        threading.Thread(target=mcp.serve_forever, daemon=True).start()
        atlas.RegisterService(pb.RegisterRequest(id=sentinel, namespace="robonix/system/sentinel"))
        for suffix in ("", "/status", "/cancel"):
            atlas.DeclareCapability(pb.DeclareCapabilityRequest(
                provider_id=sentinel, contract_id=navigation + suffix, transport=pb.TRANSPORT_MCP,
                endpoint=f"http://127.0.0.1:{mcp.server_port}/mcp",
                params=pb.TransportParams(mcp=pb.McpParams(input_schema_json="{}")),
            ))
        for name, service, method in (
            ("lifecycle/driver", "RobonixLifecycleDriver", "Driver"),
            ("system/sentinel/check_call", "RobonixSystemSentinelCheckCall", "CheckCall"),
        ):
            atlas.DeclareCapability(pb.DeclareCapabilityRequest(
                provider_id=sentinel, contract_id=f"robonix/{name}", transport=pb.TRANSPORT_GRPC,
                endpoint=f"127.0.0.1:{port}", params=pb.TransportParams(grpc=pb.GrpcParams(
                    service_name=f"robonix.contracts.{service}",
                    method=f"/robonix.contracts.{service}/{method}",
                    proto_file=f"capabilities/{name}.v1.toml",
                )),
            ))
        for state in (pb.STATE_INACTIVE, pb.STATE_ACTIVE):
            atlas.SetLifecycleState(pb.SetLifecycleStateRequest(id=sentinel, state=state))
        process = subprocess.Popen([binary, "--atlas", atlas_addr, "--listen", "127.0.0.1:0",
                                    "--id", executor, "--sentinel-provider-id", sentinel])
        try:
            deadline = time.monotonic() + 10
            while True:
                providers = atlas.Query(pb.QueryRequest(id=executor), timeout=2).providers
                if providers and providers[0].state == pb.STATE_ACTIVE:
                    break
                assert process.poll() is None and time.monotonic() < deadline, "Executor startup failed"
                time.sleep(0.05)
            target = atlas.ConnectCapability(pb.ConnectCapabilityRequest(
                consumer_id="test", provider_id=executor, contract_id="robonix/system/executor/execute",
                transport=pb.TRANSPORT_GRPC,
            ))
            with grpc.insecure_channel(target.endpoint) as channel:
                exercise(channel)
            atlas.DisconnectCapability(pb.DisconnectCapabilityRequest(channel_id=target.channel_id))
            print("PASS external Sentinel decisions, monitoring, completion and failure handling")
        finally:
            process.terminate()
            process.wait(timeout=5)
            server.stop(0)
            mcp.shutdown()
            mcp.server_close()
