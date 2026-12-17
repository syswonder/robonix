# robonix-executor

Executes Pilot's RTDL plans: validates input, schedules `sequence` / `parallel` nodes, evaluates `if` / `repeat` / `while`, and runs each `do` capability call. External plan calls use MCP through Atlas `connect_channel`. Builtin capabilities run in-process.

## Build and run

From the repository root, with Atlas running:

```sh
cargo build -p robonix-executor
./target/debug/robonix-executor --atlas 127.0.0.1:50051 --listen 127.0.0.1:50061
```

| Flag                    | Environment variable                    | Default / purpose                                                                                                     |
| ----------------------- | --------------------------------------- | --------------------------------------------------------------------------------------------------------------------- |
| `--atlas`               | `ROBONIX_ATLAS_ENDPOINT`                | Atlas at `127.0.0.1:50051`                                                                                            |
| `--listen`              | `ROBONIX_EXECUTOR_LISTEN`               | gRPC on `127.0.0.1:50061`                                                                                             |
| `--sentinel-listen`     | `ROBONIX_SENTINEL_LISTEN`               | Sentinel rule management must bind to `127.0.0.1`. The default port is the Executor port plus one (normally `50062`). |
| `--sentinel-rules`      | `ROBONIX_SENTINEL_RULES`                | `$ROBONIX_DATA_DIR/sentinel-rules.json`, or `rbnx-boot/data/sentinel-rules.json` when the data directory is unset     |
| `--sentinel-rules-seed` | `ROBONIX_SENTINEL_RULES_SEED`           | Optional seed file. Executor validates and copies it only when the active rules file is absent.                       |
| `--require-keystone`    | `ROBONIX_EXECUTOR_REQUIRE_KEYSTONE`     | Require a live Keystone session for plan execution and control. Defaults to `false`.                                  |
| `--id`                  | `ROBONIX_EXECUTOR_PROVIDER_ID`          | Provider id `executor`                                                                                                |
| `--config`              | `ROBONIX_CONFIG_PATH`                   | Optional YAML file for connection, Sentinel, Keystone, and verification settings                                      |
| `--config-json`         | —                                       | `system.executor` manifest block passed by `rbnx`                                                                     |
| —                       | `ROBONIX_WORKSPACE`                     | Root for file operations and working directory for code steps. Defaults to Executor's current directory.              |
| —                       | `ROBONIX_EXECUTOR_PYTHON`               | Interpreter for `run_python`. Defaults to `python3` on `PATH`.                                                        |
| —                       | `ROBONIX_EXECUTOR_COMMAND_TIMEOUT_SECS` | Timeout of one `run_command` or `run_python` call in whole seconds. Defaults to 120.                                  |

Connection settings use CLI > flag environment variable > YAML > default. `ROBONIX_ATLAS` is an additional fallback before YAML. Manifest verification settings override YAML verification settings.

Executor sets `require_keystone` independently of Liaison and Pilot. For this setting and the three Sentinel settings, Executor uses the first value supplied by the CLI flag, its environment variable, the manifest, or the YAML file.

Logging uses Scribe: `system.executor.log` (via `--config-json`) overrides `SCRIBE_FILE_LEVEL` (default `info`); `SCRIBE_CONSOLE_LEVEL` defaults to `warn`. The standalone `--log` flag is accepted but currently not applied.

Executor exposes the shared `robonix/lifecycle/driver` and becomes `ACTIVE` only after its gRPC server accepts `INIT` then `ACTIVATE`; a failed handshake fails startup. Only `ACTIVE` accepts new plans. `INIT`, `DEACTIVATE`, and `SHUTDOWN` are rejected while plans are active; use `ControlPlan` to cancel them and wait for local plan completion before retrying. Once idle, `SHUTDOWN` publishes `TERMINATED` and gracefully stops the server. Closing admission also rejects `ExecuteStream` requests waiting for `START`. The health report's `state` is `active` while accepting plans and `inactive` otherwise; an idle, deactivated server can still report healthy. Connections have five seconds to drain after `SHUTDOWN`; a stalled client causes the process to exit with a shutdown-timeout error.

`ControlPlan.completed` reports local plan completion. Asynchronous providers can still be cleaning up after accepting cancellation. Check their terminal status and device-stop confirmation before treating hardware as stopped.

## Execution and control

Execution, control, and health gRPC contracts are under `robonix/system/executor/`:

| Contract            | Purpose                                                          |
| ------------------- | ---------------------------------------------------------------- |
| `execute`           | Submit a complete `Plan`; receive an event stream                |
| `execute_stream`    | Submit a plan incrementally; receive the same events             |
| `control_plan`      | `cancel` one `plan_id` or `cancel_all`; `wait_ms=0` uses 5000 ms |
| `list_active_plans` | Query active plans and node states                               |
| `cancel_all_plans`  | Compatibility interface for canceling all plans                  |
| `get_health`        | Report Executor health                                           |

Both execution RPCs share one scheduler:

- `sequence` runs children in order and skips later children after a failure; `parallel` runs branches concurrently without canceling siblings on failure.
- A completed `if` / `repeat` / `while` subtree executes under one control task. Its body may run more than once; the next outer sequence child waits for the control task and its descendant verification to finish.
- Input requires a nonempty plan ID, unique op/call IDs, nonempty node descriptions, object-valued call arguments, at most 256 nodes and 32 levels. Complete plans must form one tree; active plan IDs cannot be reused.
- Events are `plan_started`, `node_state`, and `plan_complete`. Node events retain node identity; leaf results carry the capability output. Parallel results arrive in completion order. Failures and cancellation set `any_failed`.
- Cancellation stops new work and requests cancellation of async calls. Synchronous calls may finish naturally. Active state is in memory and is removed after running work and verification finish.

Incremental input follows `START → NODE / CLOSE → END`. Execution can begin before `END`; operators close innermost first. Invalid input returns `invalid_argument`; capability failures use node events. Input loss before `END` or response disconnection triggers cancellation and cleanup. Control subtrees begin after their `CLOSE`, so a condition, branch, or loop body cannot execute from an incomplete model response. Earlier complete siblings can run while the rest of the response arrives. See the [stream protocol](../../capabilities/lib/executor/msg/ExecuteStreamInput.msg), [event IDL](../../capabilities/lib/executor/msg/RtdlEvent.msg), and [contracts](../../capabilities/system/executor/) for field definitions.

## Async calls and verification

Async MCP capabilities register both `<contract_id>/status` and `<contract_id>/cancel`; registering only one is an error. Executor polls status every 2 seconds until `SUCCEEDED`, `FAILED`, `CANCELED`, or `TIMEOUT`. Status responses provide `state` and optional `detail`. The initial response's `run_id` identifies subsequent status/cancel requests; without it, the provider must resolve the current or latest run. Calls without either sub-contract complete when their initial response returns.

MCP sessions, companion discovery, and execution ownership are handled by the Atlas client library. The main channel stays allocated until termination is confirmed. Cancellation waits for terminal status; a timeout or status error reports the channel ID and retains the execution independently of the RTDL plan. `control_plan.completed` does not claim that a retained execution stopped. Verifier deadlines also retain calls whose termination is unconfirmed.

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

Provider-specific rules override contract-only rules; duplicate rules are rejected. `verifier_args` must be an object and is forwarded unchanged. Only successful calls with a matching rule invoke `robonix/service/verifier/verify`. A failed verdict, unavailable verifier, malformed response, or 60-second timeout makes the node fail. The leaf result preserves the original provider output and its error records that the provider reported success before verification failed or became unavailable. Failed before-image capture reports that the capability was not dispatched.

- `overlap: false` (default): wait for verification before completing the node.
- `overlap: true`: emit `VERIFYING` and continue execution; wait for verification before final node/operator states and `plan_complete`. Verification failures do not stop later siblings. Canceling a plan does not cancel a leaf already in `VERIFYING` or overwrite its verification result.

## Exclusive resources

Calls that drive the same hardware must not run concurrently. Declare the
resources a provider's calls occupy in the deployment manifest:

```yaml
system:
  executor:
    resources:
      queue_timeout_ms: 120000   # optional; absent or 0 waits indefinitely
      rules:
        - target_provider_id: simple_nav
          keys: [base]
```

Every call to a declared provider occupies all its keys until the node reaches
a final state, including verification. Calls sharing any key — across plans and
sessions — queue in arrival order; multi-key claims are acquired atomically.
A queued node stays `pending`, its event says which plan holds the resource,
and `get_plan_status` / `list_active_plans` report the holder as `waiting_for`.
Canceling a plan dequeues its waiting calls without dispatching them. When
`queue_timeout_ms` elapses the waiting node fails with `timeout` and the plan's
normal failure handling applies. Providers without a declaration are never
arbitrated. Duplicate rules for one provider, empty keys, and wrong types stop
Executor at startup.

## Sentinel policy

Executor validates each supplied session token with the Atlas provider named by `ROBONIX_KEYSTONE_PROVIDER_ID` (default `keystone`) and clears the token from the plan before execution. With `require_keystone` enabled, a missing token on `execute`, `execute_stream`, `control_plan`, or `cancel_all_plans` returns `UNAUTHENTICATED`. With `require_keystone` disabled, these RPCs accept requests without a session token. The read-only `list_active_plans` query accepts anonymous requests in either mode.

A user can cancel their own plans through `control_plan` or the `cancel_plan` builtin. Administrators can cancel any plan or all plans. Anonymous callers can cancel anonymous plans, including a global cancellation when all active plans are anonymous.

Before dispatching each `do` call, Executor checks its evaluated arguments against the active Sentinel rules using the plan's identity, local time, and any required state from Soma, Vitals, or Scene. A denied or indeterminate decision fails the node before its provider is called.

Executor loads the active rules file at startup. If both the file and a seed are absent, it starts with an empty rule set. On the separate Sentinel endpoint, Keystone administrators can list the rules with `robonix/system/sentinel/list_rules` or atomically replace them with `robonix/system/sentinel/replace_rules`. Replacement rules persist across restarts.

## Builtin capabilities

Under `robonix/system/executor/builtin/`:

- `read_file`, `write_file`, `patch_file`, `list_dir`, `run_command`: workspace file and shell helpers. Each command starts a new shell in the workspace.
- `run_python`: run Python with state kept between steps. See [Persistent Python steps](#persistent-python-steps).
- `read_capability_doc`: read a registered provider's documentation so Pilot can inspect the abstract interface before use. Args: `provider_id` (required). Returns the provider's `CAPABILITY.md` or `SKILL.md` when it registered one, with the manual's directory if it exists on this host, followed by the full description of each capability it offers. The planning catalog prints only the opening paragraph of a description, so this is where the rest of a long one is read; serving descriptions as well as the manual means providers that never wrote a `CAPABILITY.md` still answer.
- `cancel_plan`: best-effort cancellation for an in-flight RTDL plan. Args: `plan_id` (required) and `wait_ms` (optional, default 5000). Async capability calls receive cancel requests through `<contract_id>/cancel`; synchronous calls already in progress are allowed to return naturally.
- `get_all_plans`: list every in-flight RTDL plan (no args). Returns each `plan_id` with a short `description` of the task (the root node's description, which carries the model's `rtdl_description`), `op_count`, and `cancelled`. Discover running plans here, then drill in with `get_plan_status`.
- `get_plan_status`: inspect an in-flight RTDL plan. Args: `plan_id` (required). Returns each op as JSON with `op_id`, `kind`, `description`, current `state` (`pending`/`running`/`verifying`/`succeeded`/`failed`/`canceled`/`timeout`/`paused`). Use it to inspect progress before issuing `cancel_plan`. Errors if the plan is not active (stale/wrong id or already finished) — it is a query, so "not found" is an error; use `get_all_plans` to check which plans are still running.

## RTDL conditions and loops

RTDL supports `if` (`condition`, `then`, optional `else`), `repeat` (`count`, `body`), and bounded `while` (`condition`, `max_iterations`, `body`). A `do.bind` stores successful, verified output in the plan's execution context. Reference it with `{"var":"name","path":["field",0]}` in arguments or conditions. Conditions accept booleans and `{"op":"eq|ne|lt|le|gt|ge|and|or|not","args":[...]}` expressions. Missing values and non-boolean conditions fail explicitly.

Variables are isolated per plan; loops update the same binding each iteration. Bound calls wait for verification even under overlap mode. A sequence inside a control node follows the same overlap rules as any other sequence. A control node waits for its selected branch or current loop iteration to finish verification before it completes or starts another iteration. Parallel siblings must be independent; their results may be consumed after the join. Repeat counts are 0–10000 and while requires a 1–10000 iteration limit. A while condition still true at the limit fails. See [Pilot's RTDL conditions and loops](../pilot/README.md#rtdl-conditions-and-loops) for expression syntax and control node fields.

Control execution writes `[executor/rtdl]` info records for its limit, condition result, selected branch, and iteration start/completion. Binding records report the stored name and output byte size. Condition evaluation errors and exhausted while limits produce warning records. Read these with `rbnx logs -t executor`; execution-context values are not dumped.

## Source map

| File                                                               | Responsibility                                  |
| ------------------------------------------------------------------ | ----------------------------------------------- |
| [main.rs](src/main.rs), [config.rs](src/config.rs)                 | Startup, registration, configuration            |
| [grpc_server.rs](src/grpc_server.rs)                               | Execution, control, query, and health RPCs      |
| [plan_input.rs](src/plan_input.rs)                                 | Plan validation and incremental construction    |
| [plan_scheduler.rs](src/plan_scheduler.rs)                         | Scheduling and cleanup                          |
| [capability_execution.rs](src/capability_execution.rs)             | One `do` call's execution and verification flow |
| [active_plans.rs](src/active_plans.rs)                             | Active state, queries, and cancellation         |
| [resource_arbiter.rs](src/resource_arbiter.rs)                     | Exclusive-resource queueing across plans        |
| [rtdl_events.rs](src/rtdl_events.rs), [pb.rs](src/pb.rs)           | Event helpers and generated protobuf modules    |
| [verification.rs](src/verification.rs), [dispatch/](src/dispatch/) | Result verification and capability dispatch     |

## Validation

```sh
cargo test -p robonix-executor --all-targets
cargo build -p robonix-atlas -p robonix-executor -p robonix-pilot
python3 scripts/test_execute_stream.py
PYTHONPATH=pylib/robonix-api python3 -m unittest discover -s pylib/robonix-api/tests -p test_channel.py
```

The cross-process test uses a local fake VLM, requires `grpcio` and `grpcio-tools`, and retains logs under `/tmp`. The channel tests also require the Python MCP SDK and a built `robonix-codegen`; they cover real provider calls, cancellation during startup, and invalid status retention.

## Large capability outputs

A leaf result longer than `ROBONIX_OUTPUT_INLINE_BYTES` (UTF-8 bytes, default 32 KiB, read from the environment Executor starts with) is saved whole in a private directory under the system temporary directory (`TMPDIR`, usually `/tmp`). Pilot then receives a JSON reference with the file path, size, line count, completion time and a 512-character preview, and searches the file through `run_command` with `rg`, or `grep` and `sed` where `rg` is not installed. Verification and logs use the original result. Images are never saved.

`run_command` and `run_python` write stdout and stderr to files in that directory, so Executor holds almost none of it in memory. Output that fits the inline limit is read back and the files are deleted. `read_file` returns a reference to a large file instead of its contents.

Executor sets no size limit and never deletes saved files: available space is whatever the temporary directory has, and the operating system clears it. If a write fails, for example because the directory is full, the command still runs to completion, Executor logs a warning, and the result carries `storage_error` so the model tells the user. A failed save does not change the call's success.

The inline limit is per result. Pilot's history budget comes from the model's context window, and history compaction cuts any single kept message to 20% of the history room. Keep the inline limit at or below that cut (32 KiB is about 8,192 estimated tokens, so a room of at least 40,960 tokens) or compaction will drop the tail of results that were never saved. Without a declared context window Pilot does not compact at all.

## Persistent Python steps

`run_python` keeps one Python process per user and Pilot session, as in [MAESTRO](https://github.com/penn-pal-lab/maestro). Variables, imports and loaded models stay available to later steps and plans:

```json
{"code": "depth = camera.read()"}
{"path": "segment.py"}
```

The second call runs a workspace file that can use `depth`. `print()` returns text and `display(image)` returns a PIL image. Output of subprocesses and native libraries is not collected: capture it in the step, or use `run_command`. Only `display` is defined at the start. Packages come from the interpreter's environment. If a skill has its own environment, set `ROBONIX_EXECUTOR_PYTHON` to that interpreter. When it is an absolute path, its directory comes first in the `PATH` of `run_command`.

- **Order:** steps of one session run one at a time. Other sessions and other plan nodes run in parallel.
- **Long steps:** `run_python` and `run_command` accept `wait_seconds` (1–120, default 15). A step still running after that sends one progress event and continues. The event and `get_plan_status` give the output files, their sizes and last 512 bytes. Only callers in the same session see them.
- **Cancellation and timeout:** the step receives `KeyboardInterrupt` and the variables are kept. If it does not stop within five seconds, Executor kills the process and the session state is lost. A subprocess that ignores the interrupt keeps running with the session, so stop it in the step's own cleanup. Check the device state before continuing.
- **Limits:** one image of up to 2 MiB per result. Long text follows [Large capability outputs](#large-capability-outputs). A session unused for 30 minutes loses its process when another session runs a step.

`run_python` and `run_command` execute arbitrary code as the Executor account. Public deployments must deny access to both.
