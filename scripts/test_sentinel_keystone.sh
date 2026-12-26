#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Exercise Keystone, Liaison, Pilot, Sentinel, and Executor on localhost.
set -euo pipefail

ROOT="${ROBONIX_SOURCE_PATH:-$(cd "$(dirname "$0")/.." && pwd)}"
TEST_PYTHON="${RBNX_TEST_PYTHON:-python3}"
pick_free_ports() {
  "$TEST_PYTHON" - "$1" <<'PYPORT'
import socket, sys
socks = []
ports = []
for _ in range(int(sys.argv[1])):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    ports.append(str(s.getsockname()[1]))
    socks.append(s)
for s in socks:
    s.close()
print(" ".join(ports))
PYPORT
}
read -r _P_ATLAS _P_EXEC _P_SENT _P_KEY _P_PILOT _P_LIAISON _P_VLM <<<"$(pick_free_ports 7)"
ATLAS_ADDR="${RBNX_TEST_ATLAS_ADDR:-127.0.0.1:${_P_ATLAS}}"
EXECUTOR_ADDR="${RBNX_TEST_EXECUTOR_ADDR:-127.0.0.1:${_P_EXEC}}"
SENTINEL_ADDR="${RBNX_TEST_SENTINEL_ADDR:-127.0.0.1:${_P_SENT}}"
KEYSTONE_ADDR="${RBNX_TEST_KEYSTONE_ADDR:-127.0.0.1:${_P_KEY}}"
PILOT_ADDR="${RBNX_TEST_PILOT_ADDR:-127.0.0.1:${_P_PILOT}}"
LIAISON_ADDR="${RBNX_TEST_LIAISON_ADDR:-127.0.0.1:${_P_LIAISON}}"
VLM_ADDR="${RBNX_TEST_VLM_ADDR:-127.0.0.1:${_P_VLM}}"
ATLAS_BIN="${ROBONIX_ATLAS_BIN:-$ROOT/target/debug/robonix-atlas}"
KEYSTONE_BIN="${ROBONIX_KEYSTONE_BIN:-$ROOT/target/debug/robonix-keystone}"
SENTINEL_BIN="${ROBONIX_SENTINEL_BIN:-$ROOT/target/debug/robonix-sentinel}"
EXECUTOR_BIN="${ROBONIX_EXECUTOR_BIN:-$ROOT/target/debug/robonix-executor}"
PILOT_BIN="${ROBONIX_PILOT_BIN:-$ROOT/target/debug/robonix-pilot}"
LIAISON_BIN="${ROBONIX_LIAISON_BIN:-$ROOT/target/debug/robonix-liaison}"
RBNX_BIN="${RBNX_BIN:-$ROOT/target/debug/rbnx}"
CODEGEN_BIN="${ROBONIX_CODEGEN_BIN:-$ROOT/target/debug/robonix-codegen}"
WORK="$(mktemp -d /tmp/robonix-sentinel-keystone.XXXXXX)"
ATLAS_LOG="$WORK/atlas.log"
KEYSTONE_LOG="$WORK/keystone.log"
SENTINEL_LOG="$WORK/sentinel.log"
EXECUTOR_LOG="$WORK/executor.log"
PILOT_LOG="$WORK/pilot.log"
LIAISON_LOG="$WORK/liaison.log"
VLM_LOG="$WORK/vlm.log"
BOOTSTRAP_FILE="$WORK/bootstrap-admin.txt"
OPERATOR_PASSWORD_FILE="$WORK/operator-password.txt"
ADMIN_TOKEN_FILE="$WORK/admin-token.txt"

cleanup() {
  local rc=$1
  trap - EXIT INT TERM
  local pids=("${LIAISON_PID:-}" "${PILOT_PID:-}" "${VLM_PID:-}" "${EXECUTOR_PID:-}"
              "${SENTINEL_PID:-}" "${KEYSTONE_PID:-}" "${ATLAS_PID:-}")
  for pid in "${pids[@]}"; do
    if [[ -n "$pid" ]]; then kill "$pid" 2>/dev/null || true; fi
  done
  for pid in "${pids[@]}"; do
    if [[ -n "$pid" ]]; then wait "$pid" 2>/dev/null || true; fi
  done
  rm -f "$BOOTSTRAP_FILE"
  if [[ $rc -ne 0 ]]; then
    echo "FAIL: component logs follow" >&2
    for log in "$ATLAS_LOG" "$KEYSTONE_LOG" "$SENTINEL_LOG" "$EXECUTOR_LOG" "$PILOT_LOG" "$LIAISON_LOG" "$VLM_LOG"; do
      echo "--- $log ---" >&2
      tail -80 "$log" >&2 || true
    done
  fi
  rm -rf "$WORK"
  exit "$rc"
}
trap 'cleanup $?' EXIT
trap 'cleanup 130' INT
trap 'cleanup 143' TERM

if ! command -v "$TEST_PYTHON" >/dev/null 2>&1; then
  echo "Python executable not found: $TEST_PYTHON" >&2
  exit 2
fi
for binary in "$ATLAS_BIN" "$KEYSTONE_BIN" "$SENTINEL_BIN" "$EXECUTOR_BIN" "$PILOT_BIN" "$LIAISON_BIN" "$RBNX_BIN" "$CODEGEN_BIN"; do
  if [[ ! -x "$binary" ]]; then
    echo "missing executable: $binary" >&2
    echo "build with: cargo build --workspace" >&2
    exit 2
  fi
done

if ! "$TEST_PYTHON" -c 'import grpc, grpc_tools' >/dev/null 2>&1; then
  echo "$TEST_PYTHON needs grpcio and grpcio-tools" >&2
  exit 2
fi

wait_for_port() {
  local address=$1
  local pid=$2
  "$TEST_PYTHON" - "$address" <<'PY'
import socket
import sys
import time

host, port = sys.argv[1].rsplit(":", 1)
deadline = time.monotonic() + 10
while time.monotonic() < deadline:
    try:
        with socket.create_connection((host, int(port)), timeout=0.25):
            raise SystemExit(0)
    except OSError:
        time.sleep(0.1)
raise SystemExit(f"{sys.argv[1]} did not listen within 10 seconds")
PY
  if ! kill -0 "$pid" 2>/dev/null; then
    echo "process $pid exited while waiting for $address" >&2
    return 1
  fi
}

cd "$ROOT"
export ROBONIX_SOURCE_PATH="$ROOT"
export ROBONIX_DATA_DIR="$WORK/data"
export SCRIBE_STDOUT_LEVEL=warn
export SCRIBE_FILE_LEVEL=debug
export ROBONIX_SESSION_DIR="$WORK/sessions"

for key in ROBONIX_SENTINEL_RULES ROBONIX_SENTINEL_RULES_SEED; do
  if env -u ROBONIX_CONFIG_PATH -u ROBONIX_SENTINEL_PROVIDER_ID \
      -u ROBONIX_SENTINEL_RULES -u ROBONIX_SENTINEL_RULES_SEED \
      "$key=$WORK/rules.json" timeout 5 "$EXECUTOR_BIN" --atlas "$ATLAS_ADDR" \
      >"$EXECUTOR_LOG" 2>&1 || ! grep -q "$key.*--sentinel-provider-id" "$EXECUTOR_LOG"; then
    echo "Executor did not reject $key without a Sentinel provider" >&2
    exit 1
  fi
done
echo "PASS standalone Executor rejected rule settings without a Sentinel provider"

PROTO_GEN="$WORK/proto_gen"
"$CODEGEN_BIN" -I "$ROOT/capabilities/lib" --contracts "$ROOT/capabilities" -o "$PROTO_GEN"
"$TEST_PYTHON" -m grpc_tools.protoc \
  -I "$PROTO_GEN" -I "$ROOT/system/atlas/proto" \
  --python_out="$PROTO_GEN" \
  --grpc_python_out="$PROTO_GEN" \
  "$PROTO_GEN"/*.proto "$ROOT/system/atlas/proto/atlas.proto"

"$ATLAS_BIN" \
  --listen "$ATLAS_ADDR" \
  --capabilities "$ROOT/capabilities" \
  >"$ATLAS_LOG" 2>&1 &
ATLAS_PID=$!
wait_for_port "$ATLAS_ADDR" "$ATLAS_PID"

"$KEYSTONE_BIN" \
  --atlas "$ATLAS_ADDR" \
  --listen "$KEYSTONE_ADDR" \
  --database "$WORK/keystone.db" \
  --bootstrap-credentials-file "$BOOTSTRAP_FILE" \
  >"$KEYSTONE_LOG" 2>&1 &
KEYSTONE_PID=$!
wait_for_port "$KEYSTONE_ADDR" "$KEYSTONE_PID"

"$SENTINEL_BIN" \
  --atlas "$ATLAS_ADDR" --listen "$SENTINEL_ADDR" --rules "$WORK/sentinel-rules.json" \
  >"$SENTINEL_LOG" 2>&1 &
SENTINEL_PID=$!
wait_for_port "$SENTINEL_ADDR" "$SENTINEL_PID"

"$EXECUTOR_BIN" \
  --atlas "$ATLAS_ADDR" \
  --listen "$EXECUTOR_ADDR" \
  --sentinel-provider-id sentinel \
  --require-keystone true \
  --id executor \
  >"$EXECUTOR_LOG" 2>&1 &
EXECUTOR_PID=$!
wait_for_port "$EXECUTOR_ADDR" "$EXECUTOR_PID"

cat >"$WORK/vlm.py" <<'PY'
import json
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class Handler(BaseHTTPRequestHandler):
    planning_round = {"admin": 0, "operator": 0}

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        if self.path != "/v1/chat/completions":
            self.send_error(404)
            return
        messages = json.dumps(body.get("messages", []))
        scenario = "admin" if "admin test" in messages else "operator"
        if body.get("response_format"):
            Handler.planning_round[scenario] += 1
            if Handler.planning_round[scenario] == 1:
                reply = {
                    "content": "",
                    "rtdl_description": "list the test workspace",
                    "message_updates": [],
                    "rtdl_parent_task_id": "T1",
                    "task_updates": [],
                    "rtdl": {
                        "op": "do",
                        "op_id": 0,
                        "description": "list the test workspace",
                        "cap": "executor.builtin_list_dir",
                        "args": {"path": "."},
                    },
                }
            else:
                reply = {
                    "content": (
                        "The test workspace was listed."
                        if scenario == "admin" else "The request was denied."
                    ),
                    "rtdl_description": "finish the test",
                    "message_updates": [],
                    "rtdl_parent_task_id": "T1",
                    "task_updates": [{
                        "task_id": "T1",
                        "goal": f"{scenario} test: list the test workspace",
                        "success_criterion": "The workspace policy was checked",
                        "status": "done",
                    }],
                    "rtdl": {"op": "sequence", "children": []},
                }
            content = json.dumps(reply)
        else:
            content = "The test workspace was listed."
        payload = json.dumps({"choices": [{"delta": {"content": content}, "finish_reason": "stop"}]})
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.end_headers()
        self.wfile.write(f"data: {payload}\n\ndata: [DONE]\n\n".encode())
        self.wfile.flush()

    def log_message(self, format, *args):
        print(format % args, file=sys.stderr, flush=True)


host, port = sys.argv[1].rsplit(":", 1)
ThreadingHTTPServer((host, int(port)), Handler).serve_forever()
PY
"$TEST_PYTHON" -u "$WORK/vlm.py" "$VLM_ADDR" >"$VLM_LOG" 2>&1 &
VLM_PID=$!
wait_for_port "$VLM_ADDR" "$VLM_PID"

"$PILOT_BIN" \
  --atlas "$ATLAS_ADDR" \
  --listen "$PILOT_ADDR" \
  --require-keystone true \
  --vlm-upstream "http://$VLM_ADDR/v1" \
  --vlm-api-key test-only \
  --vlm-model test-model \
  --vlm-context-window-tokens 8192 \
  >"$PILOT_LOG" 2>&1 &
PILOT_PID=$!
wait_for_port "$PILOT_ADDR" "$PILOT_PID"

"$LIAISON_BIN" \
  --atlas "$ATLAS_ADDR" \
  --listen "$LIAISON_ADDR" \
  --require-keystone true \
  --keystone-endpoint "$KEYSTONE_ADDR" \
  >"$LIAISON_LOG" 2>&1 &
LIAISON_PID=$!
wait_for_port "$LIAISON_ADDR" "$LIAISON_PID"

PYTHONPATH="$PROTO_GEN${PYTHONPATH:+:$PYTHONPATH}" "$TEST_PYTHON" - \
  "$KEYSTONE_ADDR" "$SENTINEL_ADDR" "$EXECUTOR_ADDR" "$BOOTSTRAP_FILE" \
  "$OPERATOR_PASSWORD_FILE" "$ADMIN_TOKEN_FILE" "$LIAISON_ADDR" "$PILOT_ADDR" <<'PY'
import json
import os
import pathlib
import queue
import secrets
import sys

import grpc
import executor_pb2
import keystone_pb2
import lifecycle_pb2
import liaison_pb2
import pilot_pb2
import robonix_contracts_pb2_grpc as contracts
import sentinel_pb2

if not __debug__:
    raise SystemExit("the test requires Python assertions")

keystone_endpoint, sentinel_endpoint, executor_endpoint, bootstrap_file, operator_password_file, admin_token_file, liaison_endpoint, pilot_endpoint = sys.argv[1:]
bootstrap_path = pathlib.Path(bootstrap_file)
credentials = dict(
    line.split("=", 1)
    for line in bootstrap_path.read_text().splitlines()
    if "=" in line
)
password = credentials["password"]
operator_password = secrets.token_urlsafe(24)
operator_password_path = pathlib.Path(operator_password_file)
operator_password_path.write_text(operator_password + "\n")
os.chmod(operator_password_path, 0o600)


def expect_rpc_error(expected, operation, failure):
    try:
        operation()
    except grpc.RpcError as error:
        assert error.code() == expected, error
        return
    raise AssertionError(failure)

with grpc.insecure_channel(keystone_endpoint) as channel:
    login = contracts.RobonixSystemKeystoneLoginStub(channel)
    register = contracts.RobonixSystemKeystoneRegisterStub(channel)
    get_profile = contracts.RobonixSystemKeystoneGetProfileStub(channel)
    change_password = contracts.RobonixSystemKeystoneChangePasswordStub(channel)
    response = login.Login(
        keystone_pb2.Login_Request(username="admin", password=password), timeout=5
    )
    assert response.user.password_change_required, response.user
    token = response.session_token
    expect_rpc_error(
        grpc.StatusCode.UNAUTHENTICATED,
        lambda: login.Login(
            keystone_pb2.Login_Request(
                username="admin' OR 1=1 --", password=password
            ),
            timeout=5,
        ),
        "Keystone accepted SQL injection in the username",
    )
    expect_rpc_error(
        grpc.StatusCode.FAILED_PRECONDITION,
        lambda: get_profile.GetProfile(
            keystone_pb2.GetProfile_Request(session_token=token), timeout=5
        ),
        "Keystone allowed a session that requires a password change",
    )
    new_admin_password = secrets.token_urlsafe(24)
    change_password.ChangePassword(
        keystone_pb2.ChangePassword_Request(
            session_token=token,
            current_password=password,
            new_password=new_admin_password,
        ),
        timeout=5,
    )
    assert not bootstrap_path.exists(), "bootstrap credentials file was not removed"
    profile = get_profile.GetProfile(
        keystone_pb2.GetProfile_Request(session_token=token), timeout=5
    )
    assert profile.user.username == "admin", profile.user
    registration = keystone_pb2.Register_Request(
        username="operator", display_name="Test Operator",
        email="operator@example.invalid", password=operator_password,
    )
    expect_rpc_error(grpc.StatusCode.FAILED_PRECONDITION,
                     lambda: register.Register(registration, timeout=5),
                     "Keystone allowed signup before the administrator enabled it")
    config = contracts.RobonixSystemKeystoneUpdateSystemConfigStub(channel)
    config.UpdateSystemConfig(
        keystone_pb2.UpdateSystemConfig_Request(session_token=token, signup_enabled=True),
        timeout=5,
    )
    user_response = register.Register(registration, timeout=5)

assert token, "Keystone returned an empty session token"
assert response.user.username == "admin", response.user
assert "admin" in response.user.roles, response.user
user_token = user_response.session_token
assert user_token, "Keystone returned an empty user session token"
assert "user" in user_response.user.roles, user_response.user
print("PASS Keystone authenticated the bootstrap administrator")
print("PASS Keystone registered and authenticated a normal user")
admin_token_path = pathlib.Path(admin_token_file)
admin_token_path.write_text(token + "\n")
os.chmod(admin_token_path, 0o600)

with grpc.insecure_channel(liaison_endpoint) as channel:
    submit = contracts.RobonixSystemLiaisonSubmitStub(channel)
    voice = contracts.RobonixSystemLiaisonVoiceStub(channel)
    expect_rpc_error(grpc.StatusCode.UNAUTHENTICATED,
                     lambda: list(voice.StartVoiceSession(liaison_pb2.StartVoiceSession_Request(), timeout=5)),
                     "Liaison opened a voice session without login")
    set_handsfree = contracts.RobonixSystemLiaisonHandsfreeSetEnabledStub(channel)
    status = contracts.RobonixSystemLiaisonHandsfreeStatusStub(channel).GetHandsfreeStatus
    watch = contracts.RobonixSystemLiaisonHandsfreeEventsStub(channel).WatchHandsfreeEvents
    expect_rpc_error(grpc.StatusCode.UNAUTHENTICATED,
                     lambda: status(liaison_pb2.GetHandsfreeStatus_Request(), timeout=5),
                     "Liaison exposed hands-free status without login")
    expect_rpc_error(grpc.StatusCode.UNAUTHENTICATED,
                     lambda: list(watch(liaison_pb2.WatchHandsfreeEvents_Request(), timeout=5)),
                     "Liaison exposed hands-free events without login")
    for enabled in (True, False):
        expect_rpc_error(
            grpc.StatusCode.UNAUTHENTICATED,
            lambda enabled=enabled: set_handsfree.SetHandsfree(
                liaison_pb2.SetHandsfree_Request(enabled=enabled), timeout=5
            ),
            f"Liaison accepted unauthenticated hands-free enabled={enabled}",
        )
    for credential in (token, user_token):
        assert set_handsfree.SetHandsfree(liaison_pb2.SetHandsfree_Request(
            enabled=True, session_token=credential, mic_provider_id="test-mic",
            speaker_provider_id="test-speaker"), timeout=5).enabled
        assert status(liaison_pb2.GetHandsfreeStatus_Request(session_token=credential), timeout=5).enabled
        if credential == token:
            admin_events = watch(liaison_pb2.WatchHandsfreeEvents_Request(session_token=token), timeout=5)
            admin_events.initial_metadata()
        else:
            assert list(admin_events) == [], "old observer survived the switch"
            expect_rpc_error(grpc.StatusCode.PERMISSION_DENIED,
                             lambda: status(liaison_pb2.GetHandsfreeStatus_Request(session_token=token), timeout=5),
                             "administrator could read another account's hands-free status")
            expect_rpc_error(grpc.StatusCode.PERMISSION_DENIED,
                             lambda: list(watch(liaison_pb2.WatchHandsfreeEvents_Request(session_token=token), timeout=5)),
                             "administrator could observe another account's hands-free events")
    disabled = set_handsfree.SetHandsfree(
        liaison_pb2.SetHandsfree_Request(enabled=False, session_token=token), timeout=5
    )
    assert disabled.ok and not disabled.enabled, disabled
    for bad_token in ("", "invalid-session"):
        expect_rpc_error(
            grpc.StatusCode.UNAUTHENTICATED,
            lambda bad_token=bad_token: list(submit.SubmitTask(
                pilot_pb2.Task(
                    task_id="unauthenticated-test",
                    session_id="unauthenticated-test",
                    text="list the test workspace",
                    context_json=json.dumps({"session_token": bad_token}),
                ),
                timeout=5,
            )),
            "Liaison forwarded an unauthenticated task to Pilot",
        )
print("PASS Liaison protected text submission and both hands-free transitions")

with grpc.insecure_channel(pilot_endpoint) as channel:
    submit = contracts.RobonixSystemPilotStub(channel)
    for bad_token in ("", "invalid-session"):
        for context in ("{}", '{"abort_turn":true}'):
            expect_rpc_error(
                grpc.StatusCode.UNAUTHENTICATED,
                lambda bad_token=bad_token, context=context: list(submit.SubmitTask(
                    pilot_pb2.Task(
                        session_id="direct-pilot-test",
                        text="direct task",
                        context_json=context,
                        auth_session_token=bad_token,
                    ),
                    timeout=5,
                )),
                "Pilot accepted an unauthenticated direct task",
            )
    response = list(submit.SubmitTask(
        pilot_pb2.Task(
            session_id="direct-pilot-test",
            context_json='{"abort_turn":true}',
            auth_session_token=token,
        ),
        timeout=5,
    ))
    assert response and response[0].status.session_id == "direct-pilot-test", response
    for context in ('{"interaction_mode":"steer"}', '{"abort_turn":true}'):
        expect_rpc_error(
            grpc.StatusCode.PERMISSION_DENIED,
            lambda: list(submit.SubmitTask(pilot_pb2.Task(
                session_id="direct-pilot-test", auth_session_token=user_token,
                context_json=context,
            ), timeout=5)), "Pilot allowed another account to control the session",
        )
print("PASS Pilot authenticated direct tasks and restricted session controls to their owner")

with grpc.insecure_channel(sentinel_endpoint) as channel:
    list_rules = contracts.RobonixSystemSentinelListRulesStub(channel)
    response = list_rules.ListRules(
        sentinel_pb2.ListRules_Request(session_token=token), timeout=5
    )
    assert json.loads(response.rules_json) == [], response.rules_json
    expect_rpc_error(
        grpc.StatusCode.UNAUTHENTICATED,
        lambda: list_rules.ListRules(
            sentinel_pb2.ListRules_Request(session_token="invalid-session"), timeout=5
        ),
        "Sentinel accepted an invalid Keystone session",
    )
print("PASS Sentinel resolved the administrator through Keystone")

def plan(plan_id, session_token):
    return pilot_pb2.Plan(
        plan_id=plan_id,
        session_id="sentinel-keystone-smoke",
        nodes=[
            pilot_pb2.RtdlNode(
                node_kind=2,
                op_id="list-workspace",
                description="list the test workspace",
                call=pilot_pb2.CapabilityCall(
                    call_id=f"{plan_id}:list-workspace",
                    provider_id="executor",
                    contract_id="robonix/system/executor/builtin/list_dir",
                    args_json=json.dumps({"path": "."}),
                ),
            )
        ],
        root_index=0,
        auth_session_token=session_token,
    )


with grpc.insecure_channel(sentinel_endpoint) as channel:
    checks = contracts.RobonixSystemSentinelCheckCallStub(channel)
    before = sentinel_pb2.CheckCallInput(
        execution_id="local-check",
        timing=sentinel_pb2.CheckCallInput.BEFORE,
        plan_id="local-plan",
        call=plan("local-plan", "").nodes[0].call,
    )
    decision, = checks.CheckCall(iter([before]), timeout=5)
    assert decision.effect == sentinel_pb2.CheckCallDecision.ALLOW, decision
print("PASS local CheckCall accepted a request without credentials")


def run_plan(execute, plan_id, session_token):
    return list(execute.Execute(plan(plan_id, session_token), timeout=10))


def run_streamed_plan(execute_stream, plan_id, session_token):
    requests = [
        executor_pb2.ExecuteStreamInput(
            message_kind=0,
            plan_id=plan_id,
            session_id="sentinel-keystone-smoke",
            auth_session_token=session_token,
        ),
        executor_pb2.ExecuteStreamInput(
            message_kind=1,
            node_index=0,
            node=plan(plan_id, session_token).nodes[0],
        ),
        executor_pb2.ExecuteStreamInput(message_kind=3),
    ]
    return list(execute_stream.ExecuteStream(iter(requests), timeout=10))


def terminal_state(events, state):
    matches = [
        event.node_state
        for event in events
        if event.HasField("node_state") and event.node_state.state == state
    ]
    assert len(matches) == 1, events
    return matches[0]

with grpc.insecure_channel(executor_endpoint) as channel:
    execute = contracts.RobonixSystemExecutorExecuteStub(channel)
    execute_stream = contracts.RobonixSystemExecutorExecuteStreamStub(channel)
    control_plan = contracts.RobonixSystemExecutorControlPlanStub(channel)
    cancel_all = contracts.RobonixSystemExecutorCancelAllPlansStub(channel)
    events = run_plan(execute, "empty-policy-admin", token)
    terminal = terminal_state(events, 2)
    assert terminal.leaf_result.success, terminal.leaf_result
    assert any(
        event.HasField("plan_complete") and not event.plan_complete.any_failed
        for event in events
    ), events

    expect_rpc_error(
        grpc.StatusCode.UNAUTHENTICATED,
        lambda: run_plan(execute, "empty-policy-unauthenticated", ""),
        "Executor accepted a plan without a Keystone session",
    )
    expect_rpc_error(
        grpc.StatusCode.UNAUTHENTICATED,
        lambda: run_plan(execute, "empty-policy-invalid-session", "invalid-session"),
        "Executor accepted an invalid Keystone session",
    )
    for bad_token in ("", "invalid-session"):
        expect_rpc_error(
            grpc.StatusCode.UNAUTHENTICATED,
            lambda bad_token=bad_token: run_streamed_plan(
                execute_stream, "empty-policy-stream-unauthenticated", bad_token
            ),
            "Executor accepted a streamed plan without a valid Keystone session",
        )
    streamed_events = run_streamed_plan(execute_stream, "empty-policy-stream-admin", token)
    assert terminal_state(streamed_events, 2).leaf_result.success, streamed_events
    for bad_token in ("", "invalid-session"):
        expect_rpc_error(
            grpc.StatusCode.UNAUTHENTICATED,
            lambda bad_token=bad_token: control_plan.ControlPlan(
                executor_pb2.ControlPlan_Request(
                    session_token=bad_token, action="cancel_all"
                ),
                timeout=5,
            ),
            "Executor accepted unauthenticated plan control",
        )
        expect_rpc_error(
            grpc.StatusCode.UNAUTHENTICATED,
            lambda bad_token=bad_token: cancel_all.CancelAll(
                executor_pb2.CancelAll_Request(session_token=bad_token), timeout=5
            ),
            "Executor accepted unauthenticated cancel_all",
        )
    expect_rpc_error(grpc.StatusCode.PERMISSION_DENIED,
                     lambda: cancel_all.CancelAll(
                         executor_pb2.CancelAll_Request(session_token=user_token), timeout=5),
                     "a regular account could cancel all plans")
    assert control_plan.ControlPlan(
        executor_pb2.ControlPlan_Request(session_token=token, action="cancel_all"),
        timeout=5,
    ).success
    assert cancel_all.CancelAll(
        executor_pb2.CancelAll_Request(session_token=token), timeout=5
    ).success

print("PASS Executor authenticated complete, streamed, and control requests")

policy = [
    {
        "id": "allow-admin-list-dir",
        "effect": "allow",
        "priority": 100,
        "conditions": {
            "contract": "robonix/system/executor/builtin/list_dir",
            "roles": ["admin"],
        },
        "reason": "Administrators may list the test workspace",
    },
    {
        "id": "deny-non-admin-list-dir",
        "effect": "deny",
        "priority": 10,
        "conditions": {
            "contract": "robonix/system/executor/builtin/list_dir",
        },
        "reason": "Listing the test workspace requires the administrator role",
    },
]
policy_json = json.dumps(policy)
policy_ids = [rule["id"] for rule in policy]

with grpc.insecure_channel(sentinel_endpoint) as channel:
    list_rules = contracts.RobonixSystemSentinelListRulesStub(channel)
    replace_rules = contracts.RobonixSystemSentinelReplaceRulesStub(channel)

    for operation in (
        lambda: list_rules.ListRules(
            sentinel_pb2.ListRules_Request(session_token=user_token), timeout=5
        ),
        lambda: replace_rules.ReplaceRules(
            sentinel_pb2.ReplaceRules_Request(
                session_token=user_token, rules_json=policy_json
            ),
            timeout=5,
        ),
    ):
        expect_rpc_error(
            grpc.StatusCode.PERMISSION_DENIED,
            operation,
            "Sentinel allowed a normal user to manage rules",
        )

    response = replace_rules.ReplaceRules(
        sentinel_pb2.ReplaceRules_Request(
            session_token=token, rules_json=policy_json
        ),
        timeout=5,
    )
    active = json.loads(response.rules_json)
    assert [rule["id"] for rule in active] == policy_ids, active

    invalid_policy = json.dumps(
        [
            {"id": "duplicate", "effect": "deny"},
            {"id": "duplicate", "effect": "allow"},
        ]
    )
    expect_rpc_error(
        grpc.StatusCode.INVALID_ARGUMENT,
        lambda: replace_rules.ReplaceRules(
            sentinel_pb2.ReplaceRules_Request(
                session_token=token, rules_json=invalid_policy
            ),
            timeout=5,
        ),
        "Sentinel accepted duplicate rule IDs",
    )

    response = list_rules.ListRules(
        sentinel_pb2.ListRules_Request(session_token=token), timeout=5
    )
    active = json.loads(response.rules_json)
    assert [rule["id"] for rule in active] == policy_ids, active

print("PASS Sentinel restricted rule management to Keystone administrators")
print("PASS Sentinel kept the active rules after rejecting an invalid replacement")

with grpc.insecure_channel(executor_endpoint) as channel:
    execute = contracts.RobonixSystemExecutorExecuteStub(channel)
    execute_stream = contracts.RobonixSystemExecutorExecuteStreamStub(channel)

    with grpc.insecure_channel(sentinel_endpoint) as service:
        driver = contracts.RobonixLifecycleDriverStub(service)
        checks = contracts.RobonixSystemSentinelCheckCallStub(service)
        delayed = queue.Queue()
        stream = checks.CheckCall(iter(delayed.get, None), timeout=5)
        # Complete another RPC on this connection while the first stream waits for BEFORE.
        before.execution_id = "active-check"
        next(checks.CheckCall(iter([before]), timeout=5))
        request = lifecycle_pb2.Driver_Request
        assert driver.Driver(request(command=request.CMD_DEACTIVATE), timeout=5).ok
        before.execution_id = "delayed-check"
        delayed.put(before)
        delayed.put(None)
        expect_rpc_error(grpc.StatusCode.UNAVAILABLE, lambda: next(stream),
                         "Sentinel decided a delayed BEFORE after deactivation")
        failed = terminal_state(run_plan(execute, "inactive-sentinel", token), 3)
        assert "Sentinel is inactive" in failed.leaf_result.error, failed
        assert driver.Driver(request(command=request.CMD_ACTIVATE), timeout=5).ok
    print("PASS deactivating Sentinel blocks dispatch while Executor remains active")
    admin_events = run_plan(execute, "role-policy-admin", token)
    admin_terminal = terminal_state(admin_events, 2)
    assert admin_terminal.leaf_result.success, admin_terminal.leaf_result

    user_events = run_plan(execute, "role-policy-user", user_token)
    user_terminal = terminal_state(user_events, 3)
    assert not user_terminal.leaf_result.success, user_terminal.leaf_result
    assert "deny-non-admin-list-dir" in user_terminal.leaf_result.error, (
        user_terminal.leaf_result
    )
    assert any(
        event.HasField("plan_complete") and event.plan_complete.any_failed
        for event in user_events
    ), user_events
    streamed_admin = run_streamed_plan(execute_stream, "role-policy-stream-admin", token)
    assert terminal_state(streamed_admin, 2).leaf_result.success, streamed_admin
    streamed_user = run_streamed_plan(execute_stream, "role-policy-stream-user", user_token)
    streamed_terminal = terminal_state(streamed_user, 3)
    assert not streamed_terminal.leaf_result.success, streamed_terminal
    assert "deny-non-admin-list-dir" in streamed_terminal.leaf_result.error, streamed_terminal

print("PASS Sentinel allowed the administrator and denied the normal user on both execution paths")
PY

PYTHONPATH="$PROTO_GEN${PYTHONPATH:+:$PYTHONPATH}" "$TEST_PYTHON" \
  "$ROOT/scripts/test_sentinel_check_call.py" "$ATLAS_ADDR" "$EXECUTOR_BIN"

for database_file in "$WORK/keystone.db" "$WORK/keystone.db-wal" "$WORK/keystone.db-shm"; do
  if [[ -e "$database_file" && "$(stat -c '%a' "$database_file")" != "600" ]]; then
    echo "Keystone database file is not private: $database_file" >&2
    exit 1
  fi
done

IFS= read -r OPERATOR_PASSWORD < "$OPERATOR_PASSWORD_FILE"
rm -f "$OPERATOR_PASSWORD_FILE"
if ROBONIX_HOME="$WORK/rbnx-home" "$RBNX_BIN" ask \
  "list the test workspace" --server "$ATLAS_ADDR" --json \
  >"$WORK/unauthenticated-ask.out" 2>&1; then
  echo "rbnx ask accepted a request without a Keystone login" >&2
  exit 1
fi
printf '%s\n' "$OPERATOR_PASSWORD" | \
  ROBONIX_HOME="$WORK/rbnx-home" "$RBNX_BIN" login operator --server "$ATLAS_ADDR"
SESSION_FILE="$WORK/rbnx-home/session.yaml"
if [[ ! -f "$SESSION_FILE" || "$(stat -c '%a' "$SESSION_FILE")" != "600" ]]; then
  echo "rbnx login did not create a user-only session file" >&2
  exit 1
fi
IFS= read -r ADMIN_TOKEN < "$ADMIN_TOKEN_FILE"
rm -f "$ADMIN_TOKEN_FILE"
ROBONIX_HOME="$WORK/rbnx-home" ROBONIX_SESSION_TOKEN="$ADMIN_TOKEN" \
  timeout 45 "$RBNX_BIN" ask \
  "admin test: list the test workspace" --server "$ATLAS_ADDR" --json \
  >"$WORK/admin-ask.jsonl"
unset ADMIN_TOKEN
ROBONIX_HOME="$WORK/rbnx-home" timeout 45 "$RBNX_BIN" ask \
  "operator test: list the test workspace" --server "$ATLAS_ADDR" --json \
  >"$WORK/operator-ask.jsonl"
"$TEST_PYTHON" - "$WORK/admin-ask.jsonl" "$WORK/operator-ask.jsonl" <<'PY'
import json
import pathlib
import sys

for path, allowed in ((sys.argv[1], True), (sys.argv[2], False)):
    events = [json.loads(line) for line in pathlib.Path(path).read_text().splitlines()]
    results = [
        result["leaf_result"]
        for event in events
        for result in (event.get("batch_result") or {}).get("results", [])
        if result.get("leaf_result")
    ]
    assert any(
        result["contract_id"] == "robonix/system/executor/builtin/list_dir"
        and result["success"] == allowed
        and (allowed or "deny-non-admin-list-dir" in result["error"])
        for result in results
    ), f"unexpected Executor result for {path}: {results}"
    assert any(event.get("final_text") for event in events), path
PY
echo "PASS rbnx ask carried administrator and user identities through Liaison, Pilot, Executor, and Sentinel"
ROBONIX_HOME="$WORK/rbnx-home" "$RBNX_BIN" logout --server "$ATLAS_ADDR"
if [[ -e "$SESSION_FILE" ]]; then
  echo "rbnx logout did not remove the saved session" >&2
  exit 1
fi
echo "PASS rbnx logged in through Keystone and revoked the saved session"

PYTHONPATH="$PROTO_GEN${PYTHONPATH:+:$PYTHONPATH}" "$TEST_PYTHON" - "$ATLAS_ADDR" "$SENTINEL_ADDR" <<'PY'
import sys
import grpc
import atlas_pb2
import atlas_pb2_grpc
import lifecycle_pb2
import pilot_pb2
import robonix_contracts_pb2_grpc as contracts
import sentinel_pb2

with grpc.insecure_channel(sys.argv[1]) as registry, grpc.insecure_channel(sys.argv[2]) as service:
    atlas = atlas_pb2_grpc.AtlasStub(registry)
    driver = contracts.RobonixLifecycleDriverStub(service)
    checks = contracts.RobonixSystemSentinelCheckCallStub(service)
    before = sentinel_pb2.CheckCallInput(
        execution_id="before", plan_id="plan", timing=sentinel_pb2.CheckCallInput.BEFORE,
        call=pilot_pb2.CapabilityCall(call_id="test", provider_id="executor",
                                     contract_id="robonix/system/executor/builtin/list_dir", args_json="{}"),
    )
    next(checks.CheckCall(iter([before]), timeout=5))
    # Force lifecycle publication to fail while the existing connection remains open.
    assert atlas.Unregister(atlas_pb2.UnregisterRequest(id="sentinel"), timeout=5).was_present
    request = lifecycle_pb2.Driver_Request
    for command in (request.CMD_DEACTIVATE, request.CMD_ACTIVATE):
        assert not driver.Driver(request(command=command), timeout=5).ok
        before.execution_id = f"failed-{command}"
        try:
            next(checks.CheckCall(iter([before]), timeout=5))
        except grpc.RpcError as error:
            assert error.code() == grpc.StatusCode.UNAVAILABLE, error
        else:
            raise AssertionError("Sentinel accepted a check after failed lifecycle publication")
print("PASS failed deactivation and activation keep Sentinel inactive")
PY

echo "PASS Keystone, Liaison, Pilot, Sentinel, and Executor are connected"
