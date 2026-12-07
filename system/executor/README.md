# robonix-executor

Executes Pilot's RTDL plans: validates input, schedules `sequence` / `parallel`
nodes, evaluates `if` / `repeat` / `while`, and runs each `do` capability call. External calls resolve through Atlas
and use MCP; builtin capabilities run in-process.

## Build and run

From the repository root, with Atlas running and `rules.srdl` prepared:

```sh
cargo build -p robonix-executor
./target/debug/robonix-executor --atlas 127.0.0.1:50051 --listen 127.0.0.1:50061
```

| Flag | Environment variable | Default / purpose |
|---|---|---|
| `--atlas` | `ROBONIX_ATLAS_ENDPOINT` | Atlas at `127.0.0.1:50051` |
| `--listen` | `ROBONIX_EXECUTOR_LISTEN` | gRPC on `127.0.0.1:50061` |
| `--sentinel-listen` | `ROBONIX_SENTINEL_LISTEN` | Loopback-only Sentinel management gRPC; port defaults to Executor's port plus one |
| `--sentinel-rules` | `ROBONIX_SENTINEL_RULES` | SRDL file that enables Sentinel |
| — | `SENTINEL_SUMMARIZE_API_KEY` | Credential for an enabled Sentinel Summarize strategy |
| `--require-keystone` | `ROBONIX_EXECUTOR_REQUIRE_KEYSTONE` | Require a live Keystone session for execution and plan control |
| `--id` | `ROBONIX_EXECUTOR_PROVIDER_ID` | Provider id `executor` |
| `--config` | `ROBONIX_CONFIG_PATH` | Optional YAML file for connection, Sentinel, Keystone, and verification settings |
| `--config-json` | — | `system.executor` manifest block passed by `rbnx` |

Connection settings use CLI > flag environment variable > YAML > default.
Sentinel settings also accept manifest values, which override YAML. `ROBONIX_ATLAS` is an additional fallback before YAML. Manifest
verification and `sentinel_strategies` settings override their YAML settings.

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

## SRDL configuration

Omit `sentinel_rules` to run Executor without Sentinel. Setting it enables
policy checks and the loopback Sentinel management service. Executor reads
and type-checks the file at startup. An empty file allows all calls. Any
policy load error stops startup.

Executor also refuses to start if it finds a legacy `sentinel-rules.json` in
the data directory (`$ROBONIX_DATA_DIR`, default `rbnx-boot/data`), in the old
Webots demo directory (`~/.robonix/data`), or beside the configured policy.
Migrate the rules to SRDL and move the old JSON file out of those locations.
Deployments that previously relied on a seed must set `sentinel_rules` explicitly.
SRDL triggers match an exact capability ID or `always`. Prefix matching and
membership tests on the identity’s roles array are unavailable. Check policies
that relied on either feature before upgrading.
For rule syntax, see the [Sentinel README](../sentinel/README.md).

Configure strategies in the deployment manifest:

```yaml
system:
  executor:
    sentinel_rules: rules.srdl
    sentinel_strategies:
      Summarize:
        api_base: ${SENTINEL_SUMMARIZE_BASE_URL}
        model: ${SENTINEL_SUMMARIZE_MODEL}
        api_key: ${SENTINEL_SUMMARIZE_API_KEY}
```

`api_base` includes the version prefix, for example `https://api.openai.com/v1`.
`rbnx` expands the variables and passes the key in Executor's environment. For a
direct launch, set `SENTINEL_SUMMARIZE_API_KEY`. The deprecated
`--summarize-api-key` argument exposes its value in the process list.
Remote model endpoints require HTTPS. Loopback endpoints also accept HTTP. Direct YAML takes resolved values. An empty
manifest mapping disables strategies configured in YAML.

A `before` rule can deny dispatch. Executor starts a monitor only for calls
that match a `while` trigger, including `while always`.
The first check is due when the call starts. The trigger's `interval` is a period
in seconds (default 5). For example, `interval 0.2` schedules checks every 200 ms.
If a rule’s check or its hooks run past a scheduled tick, that rule skips the tick.
Other matching rules can check, call corrective capabilities, or stop the plan
while the first rule is still running. Each rule dispatches its corrective calls
in declaration order, once per continuous violation. Use SRDL `exclude mutual` for corrective
capabilities that must not overlap.
Each fresh MCP observation opens and closes a session with the provider. Shorter
intervals and concurrent monitored calls increase the provider’s connection and
request load.
When migrating a policy that used a multiplier, choose a period for each rule.
A `stop`, an unavailable while check, or a failed while hook cancels the plan.
Executor requests cancellation of in-flight async MCP calls through `cancel`
and checks `status` for confirmation. A synchronous MCP call already in progress
can run to completion after `stop`.
When a rule combines `stop` and `call`, the plan stops first. Its corrective
call has five seconds to finish and a later cancellation interrupts it.
An `after` rule runs only on success and reports violations in node feedback.

The `call` hook takes empty arguments and requires one matching MCP provider.
Nested corrective calls inherit the plan identity and checks, up to eight
levels. Node feedback in `operator_detail` includes rule results, report messages
and corrective call outcomes. A failed corrective call identifies the rule, the
called capability and the cause Executor could confirm. Exclusion failures name
both conflicting capabilities. Provider diagnostic text is omitted from corrective
call feedback, including nested calls. SRDL `report` messages appear as written.

Exclusions apply across plans. If a dispatched call loses status or outlives its
corrective deadline, Executor denies conflicting calls until the provider confirms
termination. An async call that owns an exclusion needs a nonempty run ID for
status and cancellation. An explicit `accepted: false` releases the exclusion.
A tool error can arrive after the provider started work. If the start outcome
is unknown or the provider omits the run ID, the exclusion stays in force.
A task panic cancels its plan and preserves exclusions for active calls. A
before rule can use measured speed to require standstill before manipulation.

`robonix/system/sentinel/list_rules` and `replace_rules` are retained for
SRDL rule reading and dynamic loading. Their handlers are not yet implemented.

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
A failed status read or a 30-second status timeout ends the local call with a
failure. Sentinel ends its `while` checks at that point. If the call holds an
exclusion, conflicting calls stay blocked until provider termination is confirmed.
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

## Authentication and plan control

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

## Builtin capabilities

Under `robonix/system/executor/builtin/`:

- `read_file`, `write_file`, `patch_file`, `list_dir`, `run_command`: workspace
  file and shell helpers.
- `read_capability_doc`: read a registered provider's documentation so Pilot can
  inspect the abstract interface before use. Args: `provider_id` (required).
  Returns the provider's `CAPABILITY.md` when it registered one, followed by the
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
so Executor holds almost none of it in memory. Output that fits the inline limit
is read back and the files are deleted. `read_file` returns a reference to a large
file instead of its contents.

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
