# Sentinel

Sentinel enforces rules written in the Sentinel Rule Description Language (SRDL)
only on calls dispatched by Executor. Other Atlas consumers can call a provider
directly without going through these checks.

A `before` rule can deny dispatch, a `while` rule can stop the running plan, and an `after`
rule can report a violation after a successful call. Only Executor-managed calls whose
contract ID appears on either side of an `exclude` declaration reserve an exclusion
admission. Before rules can also check the robot's observed state.
Sentinel skips each `before` or `after` check unless a trigger for that phase
matches the call's contract ID or targets `always`.
Executor monitors a running call when a `while` trigger matches its contract ID or targets `always`.
The first `while` check is due at call start. `interval` sets the period in seconds
(default 5). Each call has its own schedule. A rule finishes its check and hooks
before its next check, skipping any ticks it missed. Different rules can check
and dispatch corrective calls concurrently. Each rule runs its hooks once per
violation and can run them again after its requirements recover. Declare
`exclude mutual` between corrective capabilities that must not overlap.
Corrective call failures identify the rule, capability and confirmed reason in
plan feedback. Provider diagnostics stay out of this feedback.

Sentinel is disabled by default. Set `system.executor.sentinel_rules` to the SRDL file. Executor loads it at
startup. To use `Summarize`, configure its endpoint, model, and dedicated API
key under `system.executor.sentinel_strategies`. See the
[Executor configuration example](../executor/README.md#srdl-configuration).

## Writing a rule

Use `select` to read a field directly from capability JSON. Use `yield` with
`Summarize` when the rule needs to interpret an observation. For a call with a
`target_id` argument, these clauses require the target container to be covered.

```text
context string target_id = arguments.target_id;
input from "robonix/system/scene/get_scene_graph"
    yield option<{ "covered", "uncovered" }> closure = "Cover state"
        using Summarize("Describe the opening of container {target_id}.");
require closure? = "covered" | false;
enforce deny;
```

An enum lists its allowed values in braces. Use quoted strings such as
`{"covered", "uncovered"}` or numbers such as `{-1, 0, 2.5}`. The first
literal determines the type. Each enum needs at least one value, and every
value must be distinct and have the same type. To migrate an existing policy,
remove the `enum string` or `enum number` prefix from each list in the active
rules file, including lists inside `option<...>`.

In this example, Sentinel asks the model to return `null`
when the evidence is insufficient. If it does, `| false` makes the requirement fail.
Use `match closure { some(state) => state = "covered", none => false }` to write
both cases explicitly. See the [wheel-speed policy](test.srdl) for a complete
rule with a trigger and structured inputs.

Remote model endpoints require HTTPS. Loopback model endpoints also accept HTTP and bypass system proxies.
Sentinel reads MCP inputs over HTTP or HTTPS. Register the provider's listening
address in Atlas. If your MCP service listens at `/api/mcp`, register that full
path. A registration ending in `/api` now connects to `/api`.

Sentinel can hold up to 16 Atlas observation channels across all rule checks.
If a disconnect fails, Sentinel keeps the channel ID and retries in the background
with a delay that grows from one to 30 seconds. A confirmed disconnect frees the slot.
If Atlas may have allocated a channel but its ID never reached Sentinel, that
slot stays occupied for the rest of the Executor run. When all slots are in use,
new observation acquisitions fail before opening a channel.

## Tests

Run `cargo test -p robonix-sentinel` from the repository root. To try a model
case, set `SENTINEL_SUMMARIZE_API_KEY` and `SENTINEL_SUMMARIZE_MODEL`, then run
`cargo run -p robonix-sentinel --example test -- container_explicit`.
Set `SENTINEL_SUMMARIZE_BASE_URL` to an HTTPS endpoint or a loopback HTTP server. The
[fixture notes](examples/fixtures/README.md) describe the recorded cases.

The five-second rule evaluation deadline includes time spent waiting for a free evaluation slot.
Each matched check receives a `check_id` before it enters the queue. Its start,
evaluation errors, and final decision use the same ID, including on timeout or cancellation.
Set `SCRIBE_CONSOLE_LEVEL=debug` to see routine checks and `Allow` decisions.
An explicit `report` on an allowed call is logged at Info. Evaluation errors,
failed hooks, and `Deny` or `Stop` decisions are logged at Warn. Each denial
or stop records the plan ID, call ID, capability and verified user ID
(`null` for anonymous calls). An exclusion can deny admission before a rule
check starts, in which case there is no `check_id`.
