#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Exercise Keystone, Liaison, Pilot, Sentinel, and Executor on localhost.
set -euo pipefail

ROOT="${ROBONIX_SOURCE_PATH:-$(cd "$(dirname "$0")/.." && pwd)}"
ATLAS_ADDR="${RBNX_TEST_ATLAS_ADDR:-127.0.0.1:52051}"
EXECUTOR_ADDR="${RBNX_TEST_EXECUTOR_ADDR:-127.0.0.1:52061}"
SENTINEL_ADDR="${RBNX_TEST_SENTINEL_ADDR:-127.0.0.1:52062}"
KEYSTONE_ADDR="${RBNX_TEST_KEYSTONE_ADDR:-127.0.0.1:52095}"
PILOT_ADDR="${RBNX_TEST_PILOT_ADDR:-127.0.0.1:52071}"
LIAISON_ADDR="${RBNX_TEST_LIAISON_ADDR:-127.0.0.1:52081}"
VLM_ADDR="${RBNX_TEST_VLM_ADDR:-127.0.0.1:52091}"
TEST_PYTHON="${RBNX_TEST_PYTHON:-python3}"
BUILD_DIR="$(realpath -m -- "${CARGO_TARGET_DIR:-$ROOT/target}/debug")"
ATLAS_BIN="${ROBONIX_ATLAS_BIN:-$BUILD_DIR/robonix-atlas}"
KEYSTONE_BIN="${ROBONIX_KEYSTONE_BIN:-$BUILD_DIR/robonix-keystone}"
EXECUTOR_BIN="${ROBONIX_EXECUTOR_BIN:-$BUILD_DIR/robonix-executor}"
PILOT_BIN="${ROBONIX_PILOT_BIN:-$BUILD_DIR/robonix-pilot}"
LIAISON_BIN="${ROBONIX_LIAISON_BIN:-$BUILD_DIR/robonix-liaison}"
RBNX_BIN="${RBNX_BIN:-$BUILD_DIR/rbnx}"
CODEGEN_BIN="${ROBONIX_CODEGEN_BIN:-$BUILD_DIR/robonix-codegen}"
WORK="$(mktemp -d /tmp/robonix-sentinel-keystone.XXXXXX)"
ATLAS_LOG="$WORK/atlas.log"
KEYSTONE_LOG="$WORK/keystone.log"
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
  for pid in "${LIAISON_PID:-}" "${PILOT_PID:-}" "${VLM_PID:-}" "${EXECUTOR_PID:-}" "${KEYSTONE_PID:-}" "${ATLAS_PID:-}"; do
    if [[ -n "$pid" ]]; then kill "$pid" 2>/dev/null || true; fi
  done
  for pid in "${LIAISON_PID:-}" "${PILOT_PID:-}" "${VLM_PID:-}" "${EXECUTOR_PID:-}" "${KEYSTONE_PID:-}" "${ATLAS_PID:-}"; do
    if [[ -n "$pid" ]]; then wait "$pid" 2>/dev/null || true; fi
  done
  rm -f "$BOOTSTRAP_FILE"
  if [[ $rc -ne 0 ]]; then
    echo "FAIL: component logs follow" >&2
    for log in "$ATLAS_LOG" "$KEYSTONE_LOG" "$EXECUTOR_LOG" "$PILOT_LOG" "$LIAISON_LOG" "$VLM_LOG"; do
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
for binary in "$ATLAS_BIN" "$KEYSTONE_BIN" "$EXECUTOR_BIN" "$PILOT_BIN" "$LIAISON_BIN" "$RBNX_BIN" "$CODEGEN_BIN"; do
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

env -u ROBONIX_KEYSTONE_BOOTSTRAP_ADMIN_PASSWORD -u ROBONIX_KEYSTONE_BOOTSTRAP_ADMIN_USERNAME \
  ROBONIX_VOICEPRINT_PROVIDER_ID=test-voice "$KEYSTONE_BIN" \
  --atlas "$ATLAS_ADDR" \
  --listen "$KEYSTONE_ADDR" \
  --database "$WORK/keystone.db" \
  --bootstrap-credentials-file "$BOOTSTRAP_FILE" \
  >"$KEYSTONE_LOG" 2>&1 &
KEYSTONE_PID=$!
wait_for_port "$KEYSTONE_ADDR" "$KEYSTONE_PID"

# Configure a stable user-ID rule before Executor loads the SRDL source.
"$TEST_PYTHON" - "$WORK/keystone.db" "$WORK/sentinel-rules.srdl" <<'PYRULE'
import json
import pathlib
import sqlite3
import sys

with sqlite3.connect(sys.argv[1]) as database:
    admin_id = database.execute("SELECT user_id FROM users WHERE username = ?", ("admin",)).fetchone()[0]
pathlib.Path(sys.argv[2]).write_text(f'''trigger require_admin_user before "robonix/system/executor/builtin/list_dir";
rule require_admin_user {{
    context string user = identity.user_id;
    require user = {json.dumps(admin_id)};
    enforce [deny, report "Only the configured user may list the test workspace"];
}}
''')
PYRULE

"$EXECUTOR_BIN" \
  --atlas "$ATLAS_ADDR" \
  --listen "$EXECUTOR_ADDR" \
  --sentinel-listen "$SENTINEL_ADDR" \
  --sentinel-rules "$WORK/sentinel-rules.srdl" \
  --require-keystone true \
  --id executor \
  >"$EXECUTOR_LOG" 2>&1 &
EXECUTOR_PID=$!
wait_for_port "$EXECUTOR_ADDR" "$EXECUTOR_PID"
wait_for_port "$SENTINEL_ADDR" "$EXECUTOR_PID"

cat >"$WORK/vlm.py" <<'PY'
import json
import sys
import time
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
                if scenario == "operator":
                    assert "Only the configured user may list the test workspace" in messages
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
        try:
            if body.get("response_format") and scenario == "operator" and Handler.planning_round[scenario] == 1:
                # Let Sentinel reject the node before the model finishes its JSON response.
                prefix = json.dumps({"choices": [{"delta": {"content": content[:-1]}, "finish_reason": None}]})
                self.wfile.write(f"data: {prefix}\n\n".encode())
                self.wfile.flush()
                time.sleep(1)
                payload = json.dumps({"choices": [{"delta": {"content": content[-1:]}, "finish_reason": "stop"}]})
            self.wfile.write(f"data: {payload}\n\ndata: [DONE]\n\n".encode())
            self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass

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
  --pilot-endpoint "$PILOT_ADDR" \
  --require-keystone true \
  --keystone-endpoint "$KEYSTONE_ADDR" \
  >"$LIAISON_LOG" 2>&1 &
LIAISON_PID=$!
wait_for_port "$LIAISON_ADDR" "$LIAISON_PID"

PYTHONPATH="$PROTO_GEN${PYTHONPATH:+:$PYTHONPATH}" "$TEST_PYTHON" - \
  "$KEYSTONE_ADDR" "$SENTINEL_ADDR" "$EXECUTOR_ADDR" "$BOOTSTRAP_FILE" \
  "$OPERATOR_PASSWORD_FILE" "$ADMIN_TOKEN_FILE" "$LIAISON_ADDR" "$PILOT_ADDR" "$ATLAS_ADDR" <<'PY'
import json
import os
import pathlib
import secrets
import sys

import grpc
import executor_pb2
import keystone_pb2
import liaison_pb2
import pilot_pb2
import robonix_contracts_pb2_grpc as contracts
import sentinel_pb2

if not __debug__:
    raise SystemExit("the test requires Python assertions")

keystone_endpoint, sentinel_endpoint, executor_endpoint, bootstrap_file, operator_password_file, admin_token_file, liaison_endpoint, pilot_endpoint, atlas_endpoint = sys.argv[1:]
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
    expect_rpc_error(grpc.StatusCode.FAILED_PRECONDITION,
        lambda: change_password.ChangePassword(keystone_pb2.ChangePassword_Request(
            session_token=token, current_password=password, new_password=password), timeout=5),
        "bootstrap rotation accepted the old password")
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
from concurrent import futures
import time
import sqlite3
import atlas_pb2
import atlas_pb2_grpc
import voiceprint_pb2

class Voiceprints:
    def __init__(self):
        self.samples = {}

    def Enroll(self, request, context):
        if (request.user_id in self.samples and not request.replace_existing) or request.audio_data == rejected:
            return voiceprint_pb2.Enroll_Response(success=False, error="sample rejected")
        self.samples[request.user_id] = request.audio_data
        if request.audio_data == lost_reply:
            context.abort(grpc.StatusCode.UNAVAILABLE, "enrollment reply lost")
        return voiceprint_pb2.Enroll_Response(success=True)

    def DeleteEnrolled(self, request, context):
        self.samples.pop(request.user_id, None)
        return voiceprint_pb2.DeleteEnrolled_Response(success=True)

voice = Voiceprints()
original, rejected, lost_reply = (bytes([value]) * 3200 for value in range(3))
server = grpc.server(futures.ThreadPoolExecutor(max_workers=2))
contracts.add_RobonixServiceVoiceprintEnrollServicer_to_server(voice, server)
contracts.add_RobonixServiceVoiceprintDeleteServicer_to_server(voice, server)
ports = {operation: server.add_insecure_port("127.0.0.1:0") for operation in ("enroll", "delete")}
server.start()
try:
    with grpc.insecure_channel(atlas_endpoint) as channel, grpc.insecure_channel(keystone_endpoint) as accounts:
        atlas = atlas_pb2_grpc.AtlasStub(channel)
        atlas.RegisterService(atlas_pb2.RegisterRequest(id="test-voice", namespace="robonix/service/voiceprint"))
        for operation, port in ports.items():
            atlas.DeclareCapability(atlas_pb2.DeclareCapabilityRequest(provider_id="test-voice",
                contract_id=f"robonix/service/voiceprint/{operation}", transport=atlas_pb2.TRANSPORT_GRPC,
                endpoint=f"127.0.0.1:{port}", params=atlas_pb2.TransportParams(grpc=atlas_pb2.GrpcParams(
                    service_name=f"RobonixServiceVoiceprint{operation.title()}", method="Enroll" if operation == "enroll" else "DeleteEnrolled", proto_file="robonix_contracts.proto"))))
        replace = contracts.RobonixSystemKeystoneReplaceVoiceprintStub(accounts).ReplaceVoiceprint
        def enroll(audio):
            return replace(keystone_pb2.ReplaceVoiceprint_Request(session_token=token, audio_data=audio), timeout=8)
        admin_id = enroll(original).user.user_id
        expect_rpc_error(grpc.StatusCode.FAILED_PRECONDITION, lambda: enroll(rejected), "bad replacement accepted")
        expect_rpc_error(grpc.StatusCode.UNAVAILABLE, lambda: enroll(lost_reply), "lost enrollment reply ignored")
        deadline = time.monotonic() + 15
        while voice.samples != {admin_id: original} and time.monotonic() < deadline:
            time.sleep(0.05)
        assert voice.samples == {admin_id: original}
        delete = contracts.RobonixSystemKeystoneAdminDeleteUserStub(accounts).AdminDeleteUser
        expect_rpc_error(grpc.StatusCode.PERMISSION_DENIED,
            lambda: delete(keystone_pb2.AdminDeleteUser_Request(session_token=token, target_user_id=admin_id), timeout=5),
            "last enabled administrator was deleted")
        assert voice.samples == {admin_id: original}
        with sqlite3.connect(bootstrap_path.parent / "keystone.db") as db:
            db.execute("UPDATE credentials SET provider_id = '' WHERE user_id = ? AND kind = 'voiceprint'", (admin_id,))
        unbind = contracts.RobonixSystemKeystoneUnbindVoiceprintStub(accounts).UnbindVoiceprint
        expect_rpc_error(grpc.StatusCode.FAILED_PRECONDITION,
            lambda: unbind(keystone_pb2.UnbindVoiceprint_Request(session_token=token), timeout=5),
            "Keystone modified an enrollment without a recorded provider")
        assert voice.samples == {admin_id: original}
        atlas.Unregister(atlas_pb2.UnregisterRequest(id="test-voice"))
finally:
    server.stop(0).wait()
print("PASS Keystone retained the original voiceprint after rejected replacement and account deletion")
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

with grpc.insecure_channel(sentinel_endpoint) as channel:
    list_rules = contracts.RobonixSystemSentinelListRulesStub(channel)
    replace_rules = contracts.RobonixSystemSentinelReplaceRulesStub(channel)
    for operation in (
        lambda: list_rules.ListRules(sentinel_pb2.ListRules_Request(session_token=token), timeout=5),
        lambda: replace_rules.ReplaceRules(sentinel_pb2.ReplaceRules_Request(session_token=token, rules_json="invalid"), timeout=5),
    ):
        expect_rpc_error(grpc.StatusCode.UNIMPLEMENTED, operation,
                         "SRDL rule management unexpectedly accepted a runtime operation")
print("PASS Sentinel retained its management interfaces for future SRDL loading")

with grpc.insecure_channel(executor_endpoint) as channel:
    execute = contracts.RobonixSystemExecutorExecuteStub(channel)
    execute_stream = contracts.RobonixSystemExecutorExecuteStreamStub(channel)

    admin_events = run_plan(execute, "user-policy-admin", token)
    admin_terminal = terminal_state(admin_events, 2)
    assert admin_terminal.leaf_result.success, admin_terminal.leaf_result

    user_events = run_plan(execute, "user-policy-user", user_token)
    user_terminal = terminal_state(user_events, 3)
    assert not user_terminal.leaf_result.success, user_terminal.leaf_result
    assert "require_admin_user" in user_terminal.leaf_result.error, (
        user_terminal.leaf_result
    )
    assert any(
        event.HasField("plan_complete") and event.plan_complete.any_failed
        for event in user_events
    ), user_events
    streamed_admin = run_streamed_plan(execute_stream, "user-policy-stream-admin", token)
    assert terminal_state(streamed_admin, 2).leaf_result.success, streamed_admin
    streamed_user = run_streamed_plan(execute_stream, "user-policy-stream-user", user_token)
    streamed_terminal = terminal_state(streamed_user, 3)
    assert not streamed_terminal.leaf_result.success, streamed_terminal
    assert "require_admin_user" in streamed_terminal.leaf_result.error, streamed_terminal

print("PASS SRDL matched the configured user ID on complete and streamed execution paths")
PY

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
        and (allowed or "require_admin_user" in result["error"])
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

restart_executor() {
  kill "$EXECUTOR_PID"
  wait "$EXECUTOR_PID" 2>/dev/null || true
  ROBONIX_WORKSPACE="$WORK" "$EXECUTOR_BIN" \
    --atlas "$ATLAS_ADDR" --listen "$EXECUTOR_ADDR" \
    --sentinel-listen "$SENTINEL_ADDR" --sentinel-rules "$1" \
    --require-keystone false --id executor >"$EXECUTOR_LOG" 2>&1 &
  EXECUTOR_PID=$!
  wait_for_port "$EXECUTOR_ADDR" "$EXECUTOR_PID"
}

restart_executor "$ROOT/examples/webots/sentinel-rules.v1.srdl"
PYTHONPATH="$PROTO_GEN${PYTHONPATH:+:$PYTHONPATH}" "$TEST_PYTHON" - "$EXECUTOR_ADDR" "$WORK" <<'PYDEMO'
import json
import pathlib
import sys
import grpc
import pilot_pb2
import robonix_contracts_pb2_grpc as contracts

with grpc.insecure_channel(sys.argv[1]) as channel:
    execute = contracts.RobonixSystemExecutorExecuteStub(channel)
    for path, allowed in (("protected.txt", False), ("notes.txt", True)):
        plan = pilot_pb2.Plan(plan_id=f"seed-{path}", nodes=[pilot_pb2.RtdlNode(
            node_kind=2, op_id="write", description="test the shipped SRDL seed",
            call=pilot_pb2.CapabilityCall(call_id=f"write-{path}", provider_id="executor",
                contract_id="robonix/system/executor/builtin/write_file",
                args_json=json.dumps({"path":path,"content":"demo"})))])
        events = list(execute.Execute(plan, timeout=10))
        results = [event.node_state.leaf_result for event in events
                   if event.HasField("node_state") and event.node_state.HasField("leaf_result")]
        assert results and results[-1].success == allowed, results
        assert (pathlib.Path(sys.argv[2]) / path).exists() == allowed
        if not allowed:
            assert "protect_demo_file" in results[-1].error, results[-1]
print("PASS shipped Webots SRDL seed allowed and blocked real write_file calls")
PYDEMO

echo "PASS Keystone, Liaison, Pilot, Sentinel, and Executor are connected"

# After checks report violations while successful writes and dependent work continue.
cat >"$WORK/after.srdl" <<'RULES'
trigger [write_before, additional_write_check] before "robonix/system/executor/builtin/write_file";
trigger [write_after, additional_write_check] after "robonix/system/executor/builtin/write_file";
rule write_before {
    context boolean permitted = arguments.permitted;
    require permitted;
    enforce [deny, report "Write was not permitted"];
}
rule write_after {
    context boolean accepted = arguments.accepted;
    require accepted;
    enforce [allow, report "Write postcondition was not satisfied"];
}
rule additional_write_check {
    require true;
    enforce allow;
}
RULES
restart_executor "$WORK/after.srdl"
PYTHONPATH="$PROTO_GEN${PYTHONPATH:+:$PYTHONPATH}" "$TEST_PYTHON" - "$EXECUTOR_ADDR" "$WORK" <<'PYAFTER'
import json
import pathlib
import sys
import grpc
import executor_pb2
import pilot_pb2
import robonix_contracts_pb2_grpc as contracts

with grpc.insecure_channel(sys.argv[1]) as channel:
    execute = contracts.RobonixSystemExecutorExecuteStub(channel)
    streamed = contracts.RobonixSystemExecutorExecuteStreamStub(channel)
    for use_stream in (False, True):
        for permitted, accepted in ((False, True), (True, False), (True, True)):
            name = f"after-{use_stream}-{permitted}-{accepted}"
            paths = [f"{name}-first.txt", f"{name}-next.txt"]
            leaves = [pilot_pb2.RtdlNode(
                node_kind=2, op_id=f"write-{index}", description="write test evidence",
                call=pilot_pb2.CapabilityCall(call_id=f"{name}:{index}", provider_id="executor",
                    contract_id="robonix/system/executor/builtin/write_file",
                    args_json=json.dumps({"path":path,"content":"executed",
                        "permitted":permitted if index == 0 else True,
                        "accepted":accepted if index == 0 else True})))
                for index, path in enumerate(paths)]
            root = pilot_pb2.RtdlNode(node_kind=0, op_id="sequence", description="check dependent execution")
            if use_stream:
                requests = [executor_pb2.ExecuteStreamInput(message_kind=0, plan_id=name),
                    executor_pb2.ExecuteStreamInput(message_kind=1, node_index=0, node=root)]
                requests.extend(executor_pb2.ExecuteStreamInput(message_kind=1, node_index=index,
                    has_parent=True, parent_index=0, node=node) for index, node in enumerate(leaves, 1))
                requests.extend([executor_pb2.ExecuteStreamInput(message_kind=2, node_index=0),
                    executor_pb2.ExecuteStreamInput(message_kind=3)])
                events = list(streamed.ExecuteStream(iter(requests), timeout=10))
            else:
                root.children.extend([1, 2])
                events = list(execute.Execute(pilot_pb2.Plan(plan_id=name, nodes=[root, *leaves]), timeout=10))
            assert (pathlib.Path(sys.argv[2]) / paths[0]).exists() == permitted
            assert (pathlib.Path(sys.argv[2]) / paths[1]).exists() == permitted
            nodes = [event.node_state for event in events if event.HasField("node_state")]
            first = next(node for node in nodes if node.op_id == "write-0" and node.HasField("leaf_result"))
            assert first.leaf_result.success == permitted, first
            if permitted and not accepted:
                assert first.leaf_result.success and not first.leaf_result.error
                detail = json.loads(first.operator_detail)
                reports = detail["reports"]
                assert len(reports) == 2 and all(report["timing"] == "after" for report in reports)
                assert detail["messages"] == ["Write postcondition was not satisfied"]
                assert reports[0]["enforcement"] == "allow"
                assert reports[1]["enforcement"] is None
            final = next(event.plan_complete for event in events if event.HasField("plan_complete"))
            assert final.any_failed == (not permitted)
print("PASS before checks gated writes and after checks reported without blocking dependent execution")
PYAFTER

# Capability hooks run through Executor before admission and after successful writes.
cat >"$WORK/hooks.srdl" <<'RULES'
trigger [deny_write, call_before, fail_hook, allow_write] before "robonix/system/executor/builtin/write_file";
trigger call_after after "robonix/system/executor/builtin/write_file";
rule deny_write {
    context boolean permitted = arguments.permitted;
    require permitted;
    enforce [deny, report "write denied"];
}
rule call_before {
    require false;
    enforce [call "robonix/system/executor/builtin/get_all_plans", report "before call"];
}
rule fail_hook {
    context boolean fail = arguments.fail_hook;
    require !fail;
    enforce [call "missing/capability", report "failed call"];
}
rule allow_write {
    require false;
    enforce [allow, report "allow retains denial"];
}
rule call_after {
    require false;
    enforce [call "robonix/system/executor/builtin/get_all_plans", report "after call"];
}
trigger halt while "robonix/system/executor/builtin/run_command";
rule halt {
    require false;
    enforce [stop, call "robonix/system/executor/builtin/get_all_plans"];
}
RULES
restart_executor "$WORK/hooks.srdl"
PYTHONPATH="$PROTO_GEN${PYTHONPATH:+:$PYTHONPATH}" "$TEST_PYTHON" - "$EXECUTOR_ADDR" "$WORK" <<'PYHOOKS'
import json
import pathlib
import sys
import grpc
import executor_pb2
import pilot_pb2
import robonix_contracts_pb2_grpc as contracts

with grpc.insecure_channel(sys.argv[1]) as channel:
    execute = contracts.RobonixSystemExecutorExecuteStub(channel)
    streamed = contracts.RobonixSystemExecutorExecuteStreamStub(channel)
    for use_stream in (False, True):
        for permitted, fail_hook in ((True, False), (False, False), (True, True)):
            name = f"hooks-{use_stream}-{permitted}-{fail_hook}"
            path = f"{name}.txt"
            node = pilot_pb2.RtdlNode(node_kind=2, op_id="write", description="test inherent hooks",
                call=pilot_pb2.CapabilityCall(call_id=name, provider_id="executor",
                    contract_id="robonix/system/executor/builtin/write_file",
                    args_json=json.dumps({"path":path,"content":"executed",
                        "permitted":permitted,"fail_hook":fail_hook})))
            if use_stream:
                requests = [executor_pb2.ExecuteStreamInput(message_kind=0, plan_id=name),
                    executor_pb2.ExecuteStreamInput(message_kind=1, node_index=0, node=node),
                    executor_pb2.ExecuteStreamInput(message_kind=3)]
                events = list(streamed.ExecuteStream(iter(requests), timeout=10))
            else:
                events = list(execute.Execute(pilot_pb2.Plan(plan_id=name, nodes=[node]), timeout=10))
            allowed = permitted and not fail_hook
            assert (pathlib.Path(sys.argv[2]) / path).exists() == allowed
            nodes = [event.node_state for event in events if event.HasField("node_state")]
            terminal = next(node for node in nodes if node.HasField("leaf_result"))
            assert terminal.leaf_result.success == allowed, terminal
            details = [json.loads(node.operator_detail) for node in nodes if node.operator_detail]
            before = details[0]
            assert before["calls"][0]["success"] is True, before
            assert before["messages"][-1] == "allow retains denial", before
            assert before["effect"] == ("allow" if allowed else "deny"), before
            if fail_hook:
                assert before["calls"][1]["success"] is False, before
                assert "found 0" in before["calls"][1]["error"], before
            if allowed:
                after = details[-1]
                assert after["messages"] == ["after call"], after
                assert after["calls"][0]["success"] is True, after
    node = pilot_pb2.RtdlNode(node_kind=2, op_id="wait", description="stop the command and inspect plans", call=pilot_pb2.CapabilityCall(
        call_id="stop-with-call", provider_id="executor", contract_id="robonix/system/executor/builtin/run_command",
        args_json=json.dumps({"command": "sleep 20"})))
    for attempt in range(3):
        events = list(execute.Execute(pilot_pb2.Plan(plan_id=f"stop-with-call-{attempt}", nodes=[node]), timeout=10))
        terminal = next(event.node_state for event in events if event.HasField("node_state") and event.node_state.HasField("leaf_result"))
        assert not terminal.leaf_result.success, terminal
        assert json.loads(terminal.operator_detail)["calls"][0]["success"] is True, terminal
print("PASS hook builders retained denial, executed recorded calls, and reported dispatch failures")
PYHOOKS

# Exclusions span real execution and are released on successful or failed completion.
cat >"$WORK/exclude.srdl" <<'RULES'
exclude mutual "robonix/system/executor/builtin/run_command" "robonix/system/executor/builtin/write_file";
RULES
restart_executor "$WORK/exclude.srdl"
PYTHONPATH="$PROTO_GEN${PYTHONPATH:+:$PYTHONPATH}" "$TEST_PYTHON" - "$EXECUTOR_ADDR" "$WORK" <<'PYEXCLUDE'
import concurrent.futures
import json
import pathlib
import shlex
import sys
import time
import grpc
import pilot_pb2
import robonix_contracts_pb2_grpc as contracts

workspace = pathlib.Path(sys.argv[2])
with grpc.insecure_channel(sys.argv[1]) as channel:
    execute = contracts.RobonixSystemExecutorExecuteStub(channel)
    def run(plan_id, capability, args):
        plan = pilot_pb2.Plan(plan_id=plan_id, nodes=[pilot_pb2.RtdlNode(
            node_kind=2, op_id="call", description="test exclusions",
            call=pilot_pb2.CapabilityCall(call_id=plan_id, provider_id="executor",
                contract_id=f"robonix/system/executor/builtin/{capability}", args_json=json.dumps(args)))])
        events = list(execute.Execute(plan, timeout=10))
        return next(event.node_state.leaf_result for event in events
            if event.HasField("node_state") and event.node_state.HasField("leaf_result"))
    with concurrent.futures.ThreadPoolExecutor(max_workers=1) as workers:
        marker = workspace / "exclude-started"
        release = workspace / "exclude-release"
        running = workers.submit(run, "hold", "run_command",
            {"command":f"touch {shlex.quote(str(marker))}; while ! test -e {shlex.quote(str(release))}; do sleep 0.05; done"})
        path = "exclude-write.txt"
        try:
            deadline = time.monotonic() + 5
            while not marker.exists():
                assert time.monotonic() < deadline, "command did not start"
                time.sleep(0.01)
            denied = run("blocked", "write_file", {"path":path,"content":"blocked"})
            assert not denied.success and "replan required" in denied.error, denied
            assert not (workspace / path).exists()
        finally:
            release.touch()
        assert running.result().success
        allowed = run("released", "write_file", {"path":path,"content":"allowed"})
        assert allowed.success and (workspace / path).exists(), allowed
        failed = run("failed", "run_command", {})
        assert not failed.success
        after_failure = run("after-failure", "write_file", {"path":path,"content":"after failure"})
        assert after_failure.success, after_failure
print("PASS exclusions blocked concurrent plans without rules and released after success/failure")
PYEXCLUDE
