# robonix-executor

Executes Pilot's RTDL plans: validates input, schedules `sequence` / `parallel`
nodes, evaluates `if` / `repeat` / `while`, and runs each `do` capability call.
External plan calls use MCP through Atlas `connect_channel`. Builtin
capabilities run in-process.

## Build and run

From the repository root, with Atlas running:

```sh
cargo build -p robonix-executor
./target/debug/robonix-executor --atlas 127.0.0.1:50051 --listen 127.0.0.1:50061
```

| Flag | Environment variable | Default / purpose |
|---|---|---|
| `--atlas` | `ROBONIX_ATLAS_ENDPOINT` | Atlas at `127.0.0.1:50051` |
| `--listen` | `ROBONIX_EXECUTOR_LISTEN` | gRPC on `127.0.0.1:50061` |
| `--sentinel-listen` | `ROBONIX_SENTINEL_LISTEN` | Sentinel rule management must bind to `127.0.0.1`. The default port is the Executor port plus one (normally `50062`). |
| `--sentinel-rules` | `ROBONIX_SENTINEL_RULES` | `$ROBONIX_DATA_DIR/sentinel-rules.json`, or `rbnx-boot/data/sentinel-rules.json` when the data directory is unset |
| `--sentinel-rules-seed` | `ROBONIX_SENTINEL_RULES_SEED` | Optional seed file. Executor validates and copies it only when the active rules file is absent. |
| `--require-keystone` | `ROBONIX_EXECUTOR_REQUIRE_KEYSTONE` | Require a live Keystone session for plan execution and control. Defaults to `false`. |
| `--id` | `ROBONIX_EXECUTOR_PROVIDER_ID` | Provider id `executor` |
| `--config` | `ROBONIX_CONFIG_PATH` | Optional YAML file for connection, Sentinel, Keystone, and verification settings |
| `--config-json` | — | `system.executor` manifest block passed by `rbnx` |
| — | `ROBONIX_WORKSPACE` | Root for file operations and working directory for `run_command`. Defaults to Executor's current directory. |
| — | `ROBONIX_EXECUTOR_PYTHON` | Absolute path to the interpreter for `run_python`. Unset or empty disables this builtin. |
| — | `ROBONIX_EXECUTOR_COMMAND_TIMEOUT_SECS` | Timeout per `run_command` or `run_python` in positive whole seconds, read once at startup. Unset, zero or invalid values use 120 seconds. |
| — | `ROBONIX_OUTPUT_INLINE_BYTES` | Inline text limit in bytes, default 32768. See [Large capability outputs](#large-capability-outputs). |

Connection settings use CLI > flag environment variable > YAML > default.
`ROBONIX_ATLAS` is an additional fallback before YAML. Manifest verification
settings override YAML verification settings.

Executor sets `require_keystone` independently of Liaison and Pilot. For this
setting and the three Sentinel settings, Executor uses the first value supplied
by the CLI flag, its environment variable, the manifest, or the YAML file.

Logging uses Scribe: `system.executor.log` (via `--config-json`) overrides
`SCRIBE_FILE_LEVEL` (default `info`); `SCRIBE_CONSOLE_LEVEL` defaults to `warn`.
The standalone `--log` flag is accepted but currently not applied.

Executor exposes the shared `robonix/lifecycle/driver` and becomes `ACTIVE`
only after its gRPC server accepts `INIT` then `ACTIVATE`; a failed handshake
fails startup. Only `ACTIVE` accepts new plans. `INIT`, `DEACTIVATE`, and
`SHUTDOWN` are rejected while plans are active; use `ControlPlan` to cancel
them and wait for local plan completion before retrying. Once idle,
`SHUTDOWN` publishes `TERMINATED` and gracefully stops the server.
Closing admission also rejects `ExecuteStream` requests waiting for `START`.
The health report's `state` is `active` while accepting plans and `inactive`
otherwise; an idle, deactivated server can still report healthy.
Connections have five seconds to drain after `SHUTDOWN`; a stalled client causes
the process to exit with a shutdown-timeout error.

`ControlPlan.completed` reports local plan completion. Asynchronous providers
can still be cleaning up after accepting cancellation. Check their terminal
status and device-stop confirmation before treating hardware as stopped.

## Execution and control

Execution, control, and health gRPC contracts are under `robonix/system/executor/`:

| Contract | Purpose |
|---|---|
| `execute` | Submit a complete `Plan`; receive an event stream |
| `execute_stream` | Submit a plan incrementally; receive the same events |
| `control_plan` | `cancel` one `plan_id` or `cancel_all`; `wait_ms=0` uses 5000 ms |
| `list_active_plans` | Query active plans and node states |
| `cancel_all_plans` | Compatibility interface for canceling all plans |
| `get_health` | Report Executor health |

Both execution RPCs share one scheduler:

- `sequence` runs children in order and skips later children after a failure;
  `parallel` runs branches concurrently without canceling siblings on failure.
- A completed `if` / `repeat` / `while` subtree executes under one control task.
  Its body may run more than once; the next outer sequence child waits for the
  control task and its descendant verification to finish.
- Input requires a nonempty plan ID, unique op/call IDs, nonempty node
  descriptions, object-valued call arguments, at most 256 nodes and 32 levels.
  Complete plans must form one tree; active plan IDs cannot be reused.
- Events are `plan_started`, `node_state`, and `plan_complete`. Node events
  retain node identity; leaf results carry the capability output. Parallel
  results arrive in completion order. Failures and cancellation set `any_failed`.
- Cancellation stops new work and requests cancellation of async calls.
  Synchronous calls may finish naturally. Active state is in memory and is
  removed after running work and verification finish.

Incremental input follows `START → NODE / CLOSE → END`. Execution can begin
before `END`; operators close innermost first. Invalid input returns
`invalid_argument`; capability failures use node events. Input loss before
`END` or response disconnection triggers cancellation and cleanup.
Control subtrees begin after their `CLOSE`, so a condition, branch, or loop body
cannot execute from an incomplete model response. Earlier complete siblings
can run while the rest of the response arrives.
See the [stream protocol](../../capabilities/lib/executor/msg/ExecuteStreamInput.msg),
[event IDL](../../capabilities/lib/executor/msg/RtdlEvent.msg), and
[contracts](../../capabilities/system/executor/) for field definitions.

## Async calls and verification

Async MCP capabilities register both `<contract_id>/status` and
`<contract_id>/cancel`; registering only one is an error. Executor polls status
every 2 seconds until `SUCCEEDED`, `FAILED`, `CANCELED`, or `TIMEOUT`.
Status responses provide `state` and optional `detail`. The initial response's `run_id`
identifies subsequent status/cancel requests; without it, the provider must
resolve the current or latest run. Calls without either sub-contract complete
when their initial response returns.

MCP sessions, companion discovery, and execution ownership are handled by the
Atlas client library. The main channel stays allocated until termination is
confirmed. Cancellation waits for terminal status; a timeout or status error
reports the channel ID and retains the execution independently of the RTDL
plan. `control_plan.completed` does not claim that a retained execution stopped.
Verifier deadlines also retain calls whose termination is unconfirmed.

Verification is optional. Configure it in the deployment manifest:

```yaml
system:
  executor:
    verification:
      overlap: false
      rules:
        - target_contract_id: robonix/service/navigation/navigate
          target_provider_id: simple_nav  # optional
          verifier_provider_id: scene_verifier
          verifier_args:
            scene_provider_id: scene
```

Provider-specific rules override contract-only rules; duplicate rules are
rejected. `verifier_args` must be an object and is forwarded unchanged.
Only successful calls with a matching rule invoke `robonix/service/verifier/verify`.
A failed verdict, unavailable verifier, malformed response, or 60-second timeout
makes the node fail. The leaf result preserves the original provider output and
its error records that the provider reported success before verification failed
or became unavailable. Failed before-image capture reports that the capability
was not dispatched.

- `overlap: false` (default): wait for verification before completing the node.
- `overlap: true`: emit `VERIFYING` and continue execution; wait for verification
  before final node/operator states and `plan_complete`. Verification failures
  do not stop later siblings. Canceling a plan does not cancel a leaf already
  in `VERIFYING` or overwrite its verification result.

## Sentinel policy

Executor validates each supplied session token with the Atlas provider named by
`ROBONIX_KEYSTONE_PROVIDER_ID` (default `keystone`) and clears the token from
the plan before execution. With `require_keystone` enabled, a missing token on
`execute`, `execute_stream`, `control_plan`, or `cancel_all_plans` returns
`UNAUTHENTICATED`. With `require_keystone` disabled, these RPCs accept requests
without a session token. The read-only `list_active_plans` query accepts
anonymous requests in either mode.

A user can cancel their own plans through `control_plan` or the `cancel_plan`
builtin. Administrators can cancel any plan or all plans. Anonymous callers
can cancel anonymous plans, including a global cancellation when all active
plans are anonymous.

Before dispatching each `do` call, Executor checks
its evaluated arguments against the active Sentinel rules using the plan's
identity, local time, and any required state from Soma, Vitals, or Scene.
A denied or indeterminate decision fails the node before its provider is called.

Executor loads the active rules file at startup. If both the file and a seed
are absent, it starts with an empty rule set. On the separate Sentinel endpoint,
Keystone administrators can list the rules with `robonix/system/sentinel/list_rules`
or atomically replace them with `robonix/system/sentinel/replace_rules`.
Replacement rules persist across restarts.

## Builtin capabilities

Under `robonix/system/executor/builtin/`:

- `read_file`, `write_file`, `patch_file` and `list_dir` resolve paths within the
  workspace. `read_file` recognizes PNG, JPEG and WebP by their file signatures
  regardless of extension. It returns the base64-encoded bytes in a top-level
  `image_base64` field so Pilot can attach the image to a user message.
  Images over 2 MiB before base64 encoding return an error asking the model
  to save a smaller image.
- `patch_file` replaces exact text. It writes nothing when `old` is missing, or when
  `old` matches more than once and `replace_all` is false.
- `run_command` starts `bash -c` in the workspace. For example, after
  `write_file` writes `step.py`, run `python3 step.py` from the same directory.
- `read_capability_doc`: read a registered provider's documentation so Pilot can
  inspect the abstract interface before use. Args: `provider_id` (required).
  Returns the provider's `CAPABILITY.md` when it registered one, preceded by the
  manual's directory if it exists on this host, and followed by the
  full description of each capability it offers. The planning catalog prints
  only the opening paragraph of a description, so this is where the rest of a
  long one is read; serving descriptions as well as the manual means providers
  that never wrote a `CAPABILITY.md` still answer.
- `cancel_plan`: best-effort cancellation for an in-flight RTDL plan. Args:
  `plan_id` (required) and `wait_ms` (optional, default 5000). Async capability
  calls receive cancel requests through `<contract_id>/cancel`; synchronous
  calls already in progress are allowed to return naturally.
- `get_all_plans`: list every in-flight RTDL plan (no args). Returns each
  `plan_id` with a short `description` of the task (the root node's description,
  which carries the model's `rtdl_description`), `op_count`, and `cancelled`.
  Discover running plans here, then drill in with `get_plan_status`.
- `get_plan_status`: inspect an in-flight RTDL plan. Args: `plan_id` (required).
  Returns each op as JSON with `op_id`, `kind`, `description`, current `state`
  (`pending`/`running`/`verifying`/`succeeded`/`failed`/`canceled`/`timeout`/`paused`).
  Use it to inspect progress before issuing `cancel_plan`. Errors if the plan is not active (stale/wrong id or already finished) —
  it is a query, so "not found" is an error; use `get_all_plans` to check which
  plans are still running.


## RTDL conditions and loops

RTDL supports `if` (`condition`, `then`, optional `else`), `repeat` (`count`, `body`), and bounded `while` (`condition`, `max_iterations`, `body`). A `do.bind` stores successful, verified output in the plan's execution context. Reference it with `{"var":"name","path":["field",0]}` in arguments or conditions. Conditions accept booleans and `{"op":"eq|ne|lt|le|gt|ge|and|or|not","args":[...]}` expressions. Missing values and non-boolean conditions fail explicitly.

Variables are isolated per plan; loops update the same binding each iteration. Bound calls wait for verification even under overlap mode. A sequence inside a control node follows the same overlap rules as any other sequence. A control node waits for its selected branch or current loop iteration to finish verification before it completes or starts another iteration. Parallel siblings must be independent; their results may be consumed after the join. Repeat counts are 0–10000 and while requires a 1–10000 iteration limit. A while condition still true at the limit fails. See [Pilot's RTDL conditions and loops](../pilot/README.md#rtdl-conditions-and-loops) for expression syntax and control node fields.

Control execution writes `[executor/rtdl]` info records for its limit, condition result, selected branch, and iteration start/completion. Binding records report the stored name and output byte size. Condition evaluation errors and exhausted while limits produce warning records. Read these with `rbnx logs -t executor`; execution-context values are not dumped.

## Source map

| File | Responsibility |
|---|---|
| [main.rs](src/main.rs), [config.rs](src/config.rs) | Startup, registration, configuration |
| [grpc_server.rs](src/grpc_server.rs) | Execution, control, query, and health RPCs |
| [plan_input.rs](src/plan_input.rs) | Plan validation and incremental construction |
| [plan_scheduler.rs](src/plan_scheduler.rs) | Scheduling and cleanup |
| [capability_execution.rs](src/capability_execution.rs) | One `do` call's execution and verification flow |
| [active_plans.rs](src/active_plans.rs) | Active state, queries, and cancellation |
| [rtdl_events.rs](src/rtdl_events.rs), [pb.rs](src/pb.rs) | Event helpers and generated protobuf modules |
| [verification.rs](src/verification.rs), [dispatch/](src/dispatch/) | Result verification and capability dispatch |

## Validation

```sh
cargo test -p robonix-executor --all-targets
cargo build -p robonix-atlas -p robonix-executor -p robonix-pilot
python3 scripts/test_execute_stream.py
PYTHONPATH=pylib/robonix-api python3 -m unittest discover -s pylib/robonix-api/tests -p test_channel.py
```

The cross-process test uses a local fake VLM, requires `grpcio` and
`grpcio-tools`, and retains logs under `/tmp`.
The channel tests also require the Python MCP SDK and a built `robonix-codegen`;
they cover real provider calls, cancellation during startup, and invalid status retention.

## Large capability outputs

A leaf result longer than `ROBONIX_OUTPUT_INLINE_BYTES` (UTF-8 bytes, default
32 KiB, read from the environment Executor starts with) is saved whole in a private directory under the system temporary
directory (`TMPDIR`, usually `/tmp`). Pilot then receives a JSON reference with
the file path, size, line count, completion time and a 512-character preview, and
searches the file through `run_command` with `rg`, or `grep` and `sed` where `rg`
is not installed. Verification and logs use the original result. Images are never
saved.

`run_command` copies the command's stdout and stderr to files in that directory,
retaining only a bounded tail in memory. Files are deleted when the total fits the inline limit and each stream fits 8 KiB. `read_file` returns a reference for
text files over the inline limit. Images use the separate 2 MiB limit above.

Executor sets no size limit and never deletes saved files: available space is
whatever the temporary directory has, and the operating system clears it. If a
write fails, for example because the directory is full, the command still runs to
completion, Executor logs a warning, and the result carries `storage_error` so the
model tells the user. A failed save does not change the call's success.

The inline limit is per result. Pilot's history budget comes from the model's
context window, and history compaction cuts any single kept message to 20% of the
history room. Keep the inline limit at or below that cut (32 KiB is about 8,192
estimated tokens, so a room of at least 40,960 tokens) or compaction will drop
the tail of results that were never saved. Without a declared context window
Pilot does not compact at all.

## Persistent Python steps

A camera step can leave a depth array in memory for the next step to segment and annotate. Like [MAESTRO](https://github.com/penn-pal-lab/maestro/blob/e60d326233a238ddc496bf7a08acb7a278e9e66d/maestro/runner.py#L370-L414), `run_python` uses one globals dictionary. Imports, loaded models, open Atlas channels and arrays survive across steps. Use `display(image)` to send an observation to Pilot. While a model loads, Pilot can read new output with `get_plan_status`. Canceling a step interrupts its synchronous capability calls.

Use `run_python` with `{"code":"x = 41"}` for a short step. For a longer script, use `write_file` and then `run_python` with `{"path":"step.py"}` in the same namespace. Use `run_command` for process isolation, installs, downloads and CLI tools. Each command starts a fresh shell in the workspace.

The namespace starts with only `display`. Executor imports no skill package and preloads no helper. A skill that ships Python modules installs them into an environment of its own, and the deployment points `ROBONIX_EXECUTOR_PYTHON` at that interpreter before boot. The skill's manual lists the imports, and Pilot reads it with `read_capability_doc`. Client modules from other packages go on `PYTHONPATH`. `run_command` puts the interpreter's directory first on `PATH` when `ROBONIX_EXECUTOR_PYTHON` is an absolute path, so `python3 script.py` finds the same packages.

**Public deployments must disable both execution modes.** Both run arbitrary code as the Executor account. Unsetting `ROBONIX_EXECUTOR_PYTHON` disables only Python. Keep the shell builtin inaccessible to public callers. A workspace or a separate namespace provides no security boundary.

A worker serializes Python leaves for one caller and Pilot session across plans. Other leaves and sessions can run concurrently. Up to 16 workers are retained, with inactive sessions checked every 30 minutes. Executor shutdown discards them. Each step accepts up to 256 KiB of source and returns up to 8 KiB of unread text per stream, the last displayed PIL image (PNG up to 2 MiB) and a short traceback on failure. Call `print(value)` or `display(image)` explicitly.

Cancellation and the command timeout interrupt the worker process group. A cooperative interrupt unwinds SDK calls and preserves earlier assignments. Executor reports the stop reason for the expected `KeyboardInterrupt` and the traceback if cleanup raises another exception. After five seconds without a reply Executor kills the group and reports a reset. Confirm device state before continuing. Arbitrary background work started by user code is outside the synchronous call lifetime.

Both `run_command` and `run_python` accept `wait_seconds` (1–120, default 15). After that window, Executor can send one running node event with stdout and stderr. Work, cancellation and the command timeout continue while the event queue is full. If the receiver disconnects or the step finishes before the event can be queued, the terminal result carries the unread output. After a yield, `get_plan_status` returns unread output under each running op's `output` for the same user and Pilot session. Each read and the terminal result consume only new text, keeping the last 8 KiB per stream and collapsing carriage-return updates. Large shell outputs also retain searchable files.
