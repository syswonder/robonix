# robonix-pilot

`robonix-pilot` is the VLM-driven reasoning and planning service for Robonix. It receives `SystemPilot` tasks, builds the model prompt from the current Atlas capability catalog, asks the VLM for an RTDL plan, expands that RTDL into a `Plan`, and sends the plan to `robonix-executor`.

Pilot reports provider HTTP failures as gRPC statuses. The response body stays out of the task stream.

When a verification error says the capability reported success, Pilot can use the original output and a fresh observation to decide whether to continue, retry, or report uncertainty. With overlapping verification, later steps may already have run.

## Build

Transcript timestamps use the in-process Chronos wall clock and keep real dates during simulation pauses and resets. Clock errors propagate to the turn caller; queued records remain available for retry. Cancellation uses the session forest's normal bookkeeping, and a final archive failure is logged even when the turn already failed for another reason. File write failures keep their existing retry behavior. No running Chronos service is required.

From the repo root:

```sh
cargo build -p robonix-pilot
```

The crate is part of the top-level Cargo workspace and is built / installed by `make build` and `make install` respectively.

Run Pilot's tests with `cargo test -p robonix-pilot`. RTDL parser tests exercise the incremental parser used at runtime.

On Linux with `cc`, `cargo test -p robonix-pilot archival_clock_failure` injects a transcript clock failure in an isolated child process and checks that the Executor control endpoint receives cancellation before the turn returns an error.

## Run

Manual launch:

```sh
robonix-pilot \
  --vlm-upstream https://api.openai.com/v1 \
  --vlm-api-key sk-... \
  --vlm-model gpt-5.5
```

Common configuration:

- `--atlas` / `ROBONIX_ATLAS_ENDPOINT`: Atlas endpoint. Defaults to `127.0.0.1:50051`.
- `--listen` / `ROBONIX_PILOT_LISTEN`: Pilot gRPC listen address. Defaults to `127.0.0.1:50071`.
- `--id` / `ROBONIX_PILOT_PROVIDER_ID`: Pilot provider id registered with Atlas. Defaults to `pilot`.
- `--require-keystone` / `ROBONIX_PILOT_REQUIRE_KEYSTONE` requires a Keystone token on every `SubmitTask` when enabled. Pilot validates every supplied token with the provider named by `ROBONIX_KEYSTONE_PROVIDER_ID` (default `keystone`). Pilot uses the CLI flag, environment variable, `system.pilot.require_keystone` in the manifest, or `require_keystone` in the YAML config, in that order. It defaults to `false` independently of Liaison and Executor.
- `ROBONIX_EXECUTOR_PROVIDER_ID` selects the Executor that receives signed-in plans and control requests. Defaults to `executor`.
- `--vlm-upstream` / `ROBONIX_VLM_UPSTREAM`: OpenAI-compatible API base URL.
- `--vlm-api-key` / `ROBONIX_VLM_API_KEY`: VLM API key.
- `--vlm-model` / `ROBONIX_VLM_MODEL`: VLM model name.
- `--vlm-reasoning-effort` / `ROBONIX_VLM_REASONING_EFFORT`: optional reasoning effort sent to the model API.
- `--vlm-context-window-tokens` / `ROBONIX_VLM_CONTEXT_WINDOW_TOKENS`: optional operator override for the deployed model's total context capacity.
- `--vlm-format` / `ROBONIX_VLM_FORMAT`: API dialect. Only `openai` is currently supported.
- `--config` / `ROBONIX_CONFIG_PATH`: optional YAML config file.
- `ROBONIX_LLM_CATALOG`: optional model-catalog path. A complete `vlm` block always wins; if `vlm.model` names a catalog id, the endpoint and key come from that entry; with no `vlm` block Pilot resolves by `ROBONIX_LLM_FEATURES`.
- `ROBONIX_LLM_FEATURES`: required model features when Pilot resolves from the catalog; defaults to `vision,tools,stream`. All listed features must be supported; schema refusal is handled by the request client.
- `ROBONIX_LLM_INPUT_TOKENS` / `ROBONIX_LLM_MAX_OUTPUT_TOKENS`: optional token estimate used to reject catalog entries whose `context` is too small; default `0`.

The crate exposes `config` so `rbnx` preflight uses Pilot's own CLI, environment and file precedence, including explicit key overrides and protocol validation.

- `log`: Scribe log-file level (`debug`/`info`/`warn`/`error`), read from the `log` key of `--config-json`, which `rbnx` fills from the manifest. Falls back to `SCRIBE_FILE_LEVEL`, then `info`. A standalone `--log` flag is accepted but not applied.
- `ROBONIX_PILOT_SOUL`: optional path to a SOUL markdown file. If unset, Pilot tries `~/.robonix/SOUL.md`.
- `ROBONIX_PILOT_MAX_TOOL_ROUNDS`: maximum RTDL execution rounds per turn. Defaults to `64`.
- `ROBONIX_PILOT_VLM_IDLE_TIMEOUT_SECS`: maximum time without a VLM stream event before Pilot cancels any submitted plan (see the retry limits below). Defaults to `30` seconds and is clamped to `5..=300`. Non-empty `reasoning_content` deltas refresh this timer but are not appended to the assistant JSON.
- `ROBONIX_SESSION_DIR`: where session transcripts are kept (see Session transcripts). `rbnx boot` sets it; defaults to `./sessions`.

With a model catalog configured, `rbnx boot` restricts Pilot's inherited environment to the shared [runtime settings](../../pylib/robonix-api/robonix_api/llm/runtime_env.txt) and catalog key names; a `VLM_API_KEY`/`MEMGRAPH_LLM_API_KEY` travels only with its own endpoint. An explicit `ROBONIX_VLM_API_KEY` is retained when Pilot selects it. CLI and file configuration keep their precedence.

## Context capacity: automatic, visible, and overrideable

Pilot compacts history before the next request would exceed the model's total context capacity. This is not the same thing as `max_tokens`: it is the full input + output budget.

History's room is the context window minus this round's non-history context (the system prefix and the current runtime sections) and a fixed 6,144-token reserve for the next reply and estimation error. When history outgrows its room, one compaction leaves behind at most:

| Kept                                                        | Share of the room             | Form                                             |
| ----------------------------------------------------------- | ----------------------------- | ------------------------------------------------ |
| The most recent messages                                    | 50%                           | verbatim; no single message over 20% of the room |
| The current task's own words, if they fell out of that tail | 10%                           | verbatim                                         |
| Everything older, including the previous summary            | 15%, and at most 6,000 tokens | one rolling summary written by the model         |

Together that is at most 75% of the room, so every compaction frees at least a quarter of it and the next one cannot follow immediately. If the summarizer fails, the older messages are still dropped behind a note saying so, and the previous summary is kept; compaction never leaves history as large as it found it. After a compaction the next round re-sends the full capability catalog, Soma body, and doc index, because the summary may have absorbed the earlier copies. Each compaction writes a `[pilot/compaction]` record with the room, the caps, and the history size before and after.

Pilot resolves the capacity in this order:

1. A manual deployment value (`vlm.context_window_tokens`, the environment variable, or the CLI flag). This is authoritative.
2. Provider metadata from `GET /models/{id}`.
3. Provider metadata from `GET /models`: first the exact id, then a unique canonical terminal name. This handles a gateway advertising `anthropic/claude-opus-5.5` when the deployment configured `claude-opus-5.5`. Two different providers with the same terminal name are intentionally treated as ambiguous, never guessed.
4. Otherwise Pilot starts without pre-emptive history compaction. A manual declaration enables predictable compaction for an unknown/private model.

The startup `[pilot/context_budget]` JSON record includes the configured model, the selected provider id when a canonical match was used, capacity, and source. Canonical matches emit a warning asking the operator to verify the gateway route. At `rbnx boot`, `context=... (manual)` means an operator override; otherwise `context=auto` means Pilot will resolve and log the real source after startup.

Set a manual value only when the route is private, metadata is missing or ambiguous, or the gateway has a smaller server cap:

```yaml
system:
  pilot:
    vlm:
      upstream: https://provider.example/v1
      api_key: ${VLM_API_KEY}
      model: local-vision-planner
      context_window_tokens: 32768 # manual: inspect the model card/server
```

Use the smaller effective limit when a model card and an inference-server setting (such as `max_model_len` or `max_seq_len`) disagree.

## Prompt assets

On every planning round the model sees, in this order:

- the standing system prompt, built by `build_system_prompt` in `src/planner.rs`;
- `RTDL_PROTOCOL_REMINDER` in `src/planner.rs`, the same text on every round so the prompt prefix stays cacheable;
- the session history, which only grows (see Tasks below);
- the live sections of the round (catalog changes, in-flight trees, Executor snapshot, embodiment and environment);
- the task status board, the request's tail, rebuilt every round and never written into history;
- correction hints, when a rule in `corrections_dir` matches (see Correction rules below), after the status board and likewise never written into history;
- the response JSON schema, built by `rtdl_envelope_schema` in `src/vlm.rs`, sent as the request's `response_format`.

`assemble_planning_messages` in `src/prompt.rs` puts them in order; `src/prompt.rs` also does usage accounting, and each round's section list supplies both context-budget estimates and request rendering. There is no other prompt text: no protocol file is sent.

## Correction rules

A correction rule is a short hint that Pilot adds to a planning request only while a condition on the conversation holds. Use it for a known mistake a model keeps making, so the advice costs tokens only in the rounds where it applies instead of sitting in the standing prompt.

Set `system.pilot.corrections_dir` in the manifest (or `--corrections-dir` / `ROBONIX_PILOT_CORRECTIONS_DIR`). Pilot reads every `*.yaml` / `*.yml` in that directory once at startup; restart Pilot to pick up a change. With the option unset nothing changes: no rule is loaded and every request is sent exactly as before. A missing directory or a repeated rule `id` stops Pilot at startup; a file that cannot be parsed is skipped with a warning.

```yaml
apiVersion: robonix.pilot/correction/v1
id: goal_near_unreachable          # [a-z0-9_], unique in the directory
enabled: true                      # optional, default true
scope: current_message             # current_message (default) | turn | session
when:
  any:                             # or `all`
    - leaf:                        # a capability result Pilot has recorded
        contract: robonix/system/scene/goal_near
        success: false             # optional
        error:                     # optional; a string means "contains"
          regex: 'no free cell within [\d.]+ m of (?P<object_id>[\w.]+)'
window:
  max_rounds: null                 # rounds, from the first match; null = while the condition holds
actions:
  - kind: inject_message
    template: |
      goal_near found no free spot near {{object_id}}; do not navigate for it.
```

- `scope` limits which history the leaf condition reads: `current_message` is everything after the latest user message, so a new message ends the rule; `turn` is what this turn added; `session` is everything.
- `when.latest_user_request` can be used alone or as an additional AND gate, e.g. `{regex: 'how many|count'}`. It matches only the latest labelled user's multiline body, excluding its label and the generated response-mode suffix. No labelled request means no match. It provides no template variables.
- Existing rules without the gate behave unchanged. An older Pilot without this field rejects gated files; rebuild this Pilot and restart before using them. `enabled: false` preserves a candidate file without loading or injecting it.
- Named groups in a leaf `regex` become variables for the template. A placeholder that not every alternative of `when` can fill is rejected when the rule loads.
- The hint is sent as a final user message headed `Pilot corrections for this step:`, after the task status board. Several matching rules are joined under one header in file-name order. It is never stored in the session history, so it leaves the request as soon as the condition stops holding.
- A rule's text is limited to 1200 bytes. Actions of a kind this version does not know are skipped with a warning, so a rule written for a later version still loads.
- Named captures are limited to 256 UTF-8 bytes each and marked as provider data. The rendered correction message is limited to 4096 bytes. The `[pilot/correction]` record includes rule IDs, window rounds and capture names, never capture values.
- A request-only rule can add `- kind: require_user_coordinates` alongside `inject_message`. Its template must describe the destination and restriction. Before dispatch, a model checks the request of the task named by `rtdl_parent_task_id`; a timeout or invalid reply keeps the restriction. When it applies, Pilot rejects navigation unless the goal matches `x=<number>, y=<number>` supplied for that same task. A reply containing only coordinates can supplement the task's prior destination request. Other tasks do not consume its `max_rounds` window. A `turn` rule only applies to a task with input in that turn. Classification is not guaranteed for every paraphrase, and user coordinates still need to be reachable.

`corrections/examples/` holds an example rule.

## Correction learning (user feedback, phase 1)

Pilot can draft correction rules from feedback and clear standing instructions. Off by default; turn it on with `--correction-learning` (`ROBONIX_PILOT_CORRECTION_LEARNING`) plus a root directory `--correction-learning-dir` (`ROBONIX_PILOT_CORRECTION_LEARNING_DIR`), e.g. `<deploy>/rbnx-boot/correction-learning/`. The directory must be separate from `corrections_dir` and is created at startup; `--correction-learning-model` optionally picks a stronger reflection model (default: the planning model).

In a deployment manifest, set `system.pilot.correction_learning: true` and `system.pilot.correction_learning_dir`. `correction_learning_model` is optional.

Correction drafting and rule applicability can use a separate OpenAI-compatible endpoint with `correction_learning_upstream`, `correction_learning_model`, and `correction_learning_api_key`. The corresponding flags are `--correction-learning-upstream`, `--correction-learning-model`, and `--correction-learning-api-key`; their environment variables are `ROBONIX_PILOT_CORRECTION_LEARNING_UPSTREAM`, `ROBONIX_PILOT_CORRECTION_LEARNING_MODEL`, and `ROBONIX_PILOT_CORRECTION_LEARNING_API_KEY`. Unset values fall back to the planning model settings. A different endpoint requires an explicit correction API key so the planning key is not sent to it. Supply keys through environment variables rather than command-line arguments. Coordinate-rule applicability calls have a 15-second request deadline and a 256-token output budget. An unavailable classifier or invalid reply leaves the rule in force; a low-latency correction endpoint helps avoid unnecessary restrictions on unrelated requests.

For each user message, a detached model call decides whether it contains feedback or a standing instruction. This adds model calls and their cost. The task does not wait for the result:

1. The evidence between the original request and the correction (dispatch records and executor feedback, bounded) is snapshotted.
2. A side-channel model call — no tools, no RTDL admission, no Executor access — classifies the mistake and drafts a rule in the format above, or answers `no_rule` / `needs_clarification` / `unsupported`.
3. The draft is strictly validated (`validate_rule_text` in `src/corrections.rs` checks every field even though the draft is disabled), its id is sanitized and de-duplicated, and it is written with `enabled: false` directly into `corrections_dir`. The learning directory retains a copy under `candidates/<proposal_id>/rule.yaml`, plus `metadata.json`, `tests.json` and an `audit.jsonl` line. An identical draft with a retained matching candidate is recorded as `duplicate`. If `corrections_dir` is not configured or already contains 256 YAML files, the draft is kept only in the learning directory; existing rule files are never evicted.

Nothing is auto-enabled: review the rule in `corrections_dir`, set `enabled: true` and restart Pilot. Pilot reports the exact file and restart requirement in the final reply if the draft is ready; otherwise it reports them on a later turn in the same session. Updated `rbnx ask` and text `rbnx chat` acknowledge a notice after output. If a client disconnects before acknowledging, or does not support acknowledgements, the notice remains pending and may be shown again. To revoke a rule, remove it or set `enabled: false` in that directory and restart. Ambiguous feedback needs clarification; ordinary messages produce no candidate. At most two diagnoses run at once, up to 32 messages can be pending, and each invalid draft gets one revision attempt.

The learning directory keeps up to 128 automatically managed proposal records (including non-draft outcomes). New records are limited to 128 KiB of YAML and JSON combined; saving another record evicts the oldest managed record. Each `audit.jsonl` segment rotates at 1 MiB; Pilot keeps the live file and two archives. Use a separate learning directory per deployment. Retention does not delete rules from `corrections_dir` or truncate ordinary Pilot session transcripts.

## Tasks

The user's messages arrive one at a time. A task is one piece of work the user asked for: the user's messages about it (the request, then every correction, addition or answer), the goal and success criterion the model has drawn from them, its status (`in_progress`, `done`, `failed`, `superseded`), and the RTDL trees dispatched for it. Several tasks can be open at once; every tree belongs to exactly one task. `src/tasks.rs` keeps them per session, and the transcript keeps them across a restart. A failed node can trigger recovery while its tree is still running. When the task’s last tree finishes with a failure, Pilot can close the task or plan another action.

Pilot owns identity and facts: message ids (`m1`, `m2`, …), task ids (`T1`, `T2`, …), the user's words, which task each message and tree is filed under, and how each tree ended. A message enters history once, as `User message m7 (filed under T2): …`, and a `Pilot task record` line is appended when a task changes. Compaction keeps the open tasks' messages before anything else, newest first when they do not all fit. The model owns the judgement, through three reply fields:

| Field                 | Meaning                                                                                                                                                                                                                                                                                                                                                                                                                                   |
| --------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `message_updates`     | Refiles new messages: `[{"message_id":"m7","parent_task_id":"new"}]` starts a task, `[{"message_id":"m7","parent_task_id":"T1"}]` moves the message to another open task. Without it a new message stays under the newest open task. Only messages that arrived since the model's last reply can be refiled.                                                                                                                              |
| `rtdl_parent_task_id` | The task the reply's tree belongs to: an open task id, `"new"` for the task the reply creates, or `null` when it dispatches no tree. A tree with no usable `rtdl_parent_task_id` is filed under the newest open task and the model is told so. A tree holds one task's steps only: when several tasks need steps at once, the model dispatches one task's tree, and Pilot asks again at once while another open task has no tree running. |
| `task_updates`        | `[{"task_id":"T1","goal":"…","success_criterion":"…","status":"…","status_reason":"…"}]`, each field but `task_id` optional. A task cannot close while one of its trees runs, or in the reply that dispatches its tree; an item naming an unknown or closed task is rejected. Rejected items are fed back to the model and the others still apply.                                                                                        |

Every `"new"` in one reply names the same task: the one its `message_updates` start, which Pilot creates and gives the next id. A reply therefore creates at most one task, and `rtdl_parent_task_id` or `task_updates` naming `"new"` without a message filed under it is rejected.

A reply gives its fields in the order `content`, `message_updates`, `rtdl_parent_task_id`, `rtdl_description`, `rtdl`, `task_updates`: what dispatch needs comes before `rtdl`, so a streaming planner knows a tree's task when the tree starts, and what needs to know what was dispatched comes after it. Pilot applies them in that order. Pilot's `serde_json` has `preserve_order` so that the schema's properties reach the provider in that order.

Streaming waits for complete `message_updates` and `rtdl_parent_task_id` before releasing nodes. Pilot files those messages and attaches the submitted tree once, then applies the trailing `task_updates`; `"new"` still refers to the same task. Canceled or invalid response prefixes stay in the session's forest so their results and task ownership survive the turn.

A turn waits while a tree of an open task runs and replans when a tree ends; it ends when every task is closed, or when an open task waits for the user. Trees belong to the session, not to the turn: a tree still running when a turn ends keeps reporting, the next turn takes in what it reported, and a stop with no active turn cancels it.

Pilot preserves each `do.bind` name when expanding RTDL into a Plan. Executor stores the successful result in that tree's execution context; later arguments and conditions can reference it with `{"var":"name","path":["field"]}`.

Pilot rejects identical capability calls while their earlier nodes are unfinished, including during verification. A terminal node releases its call for recovery before its parent tree completes; identical unfinished siblings remain protected.

Pilot's standing prompt is deployment-independent. It does not hard-code Scene, memory, chassis, or another provider family's semantics; those come from the current Atlas capability catalog and the provider documentation loaded through `read_capability_doc` when needed. A provider appearing, disappearing, or reconnecting therefore does not rewrite the standing system prefix.

The standing prompt has one fixed section on writing and running code. It names no skill package: each Executor builtin explains its own arguments, and a skill's imports belong in its manual. A code step that runs longer than its `wait_seconds` wakes the planner once with its output so far and again when it finishes.

Atlas discovery still runs before every planning round. Pilot omits contracts whose `[contract]` metadata sets `llm_callable = false` from the model-facing catalog and target map, while leaving them available to Executor and other Atlas consumers. An omitted field, including metadata from an older Atlas, defaults to visible. When the remaining provider, contract, description, and schema fields are unchanged, Pilot reuses the rendered capability catalog. The startup-cached Soma YAML is serialized as compact JSON while the authoritative URDF remains unchanged.

A plan names a capability by the exact catalog entry `<provider_id>.<llm_name>`. Contract ids remain runtime identifiers for Atlas, contracts, and internal configuration; they are not a second model-facing spelling. Pilot omits a capability from both the catalog and target map when its contract metadata sets `llm_callable = false`.

A planning request is split so that its prefix is cacheable. The system message carries only what never changes, Pilot rules and the RTDL contract, before the ordered conversation history. Everything that can change lives in history. Memory and an explicit response mode are appended once for each submitted task; every task records either voice or text mode, so a later text request supersedes voice-only constraints without rewriting history. The callable capability catalog, the Soma body data, and the provider-doc index are re-read before every planning round. The first round of each task, and the first round after history compaction, appends each of them in full; later rounds append only what changed, and for the catalog that is a list of the capabilities added, changed, or removed. A snapshot counts as shown only once its round is written to history, so a round dropped for a steer or a stale plan does not leave the model without it. A provider registering or leaving therefore never invalidates the cached prefix. Live embodiment health, in-flight trees, Executor state, and environment state are appended on every round, followed by the assistant reply and any task-state/result records. The next request therefore extends rather than reorders the prior message sequence. Prompt logs include both the cacheable-prefix byte length and fingerprint, making accidental prefix churn observable.

Both Soma blocks are projected onto what a planner acts on. From the body description that drops the `urdf` file reference — a path in the provider's own filesystem namespace, pointing at the kinematics this crate already declines to inject — the `footprint` collision polygon that navigation rather than the planner consumes, and the description of each exported capability, which the capability catalog in the same prompt already carries verbatim; the component-to-capability mapping stays, since the catalog does not say which part of the body offers a capability. From the live health snapshot it drops fields at an absent value, which the prompt's own "missing means unknown" rule already covers. `dimensions`, sensor `placement`, `can_do` / `cannot_do`, and the deployment notes are body facts and remain.

The catalog prints each capability's name, the opening paragraph of its description, and its argument schema. A description longer than that paragraph — a provider that wrote its request/response manual into the description field rather than a `CAPABILITY.md` — is summarized, and the entry carries a `more:` line naming the `provider_id` to pass to the Executor's `read_capability_doc` builtin for the full text. The catalog stays in history, with later rounds appending only changes. A manual is fetched when the model requests it.

Every request writes a `[pilot/prompt]` JSON log with text bytes and four-byte token estimates for standing context, RTDL protocol, current runtime-context sections (including the capability catalog record, when there is one), and full ordered history. Pilot supplies one opaque `prompt_cache_key` for the **lifetime of the running Pilot deployment**, rather than one key per task: the unchanged system prefix and completed histories can route to the same cache across independent tasks without using a user/session identifier. The message-ordering test asserts that a later normal planning request is an exact extension of the prior wire-message sequence; this is the code-level reusable-prefix invariant. Compatible providers also report exact input, output, total, cached-input, and uncached-input tokens through streaming usage. Pilot logs those values per request together with `cache_hit` and `cache_hit_ratio`, plus cumulative token totals, cache-hit request counts, and the cumulative cache-hit ratio for the interaction. Provider-reported cache ratio remains a runtime measurement: routing, TTL expiry, provider cache granularity, and a newly appended suffix make it distinct from code-level prefix reuse. Pricing is not hard-coded because an OpenAI-compatible proxy may route the same model name to differently priced backends; the logged totals can be priced against the operator's actual provider contract. Each call to the provider also appends one usage record (consumer `pilot`, operation `plan`, `summary`, or `correction` for non-streaming correction calls) whose `attempts` counts the requests it sent, retries included. Each new stream after an interrupted reply has its own record. Records are written through `robonix-llm-metrics` when `ROBONIX_LLM_METRICS_DIR` is set; startup logs whether it is. A planning request that opens or idles past `ROBONIX_PILOT_VLM_IDLE_TIMEOUT_SECS` is recorded as `timeout`, and a reply that ends without `[DONE]` or a finish reason as `transport_error`. The fake VLM's reported usage is explicitly a deterministic four-byte estimate, not a production tokenizer result. For HTTP 400 or 422 that reject optional cache or usage fields, Pilot drops the named fields. If the provider rejects the response format, Pilot can step down from a schema to a JSON object and then to plain text. These compatibility changes allow at most two extra attempts per stream.

The `info` records above carry sizes and token counts, never prompt text. To see exactly what the model receives and returns, raise Pilot's log level to `debug`: set `log: debug` on the Pilot component in the deployment manifest, or `SCRIBE_FILE_LEVEL=debug` for the log file and `SCRIBE_CONSOLE_LEVEL=debug` for the terminal. Each planning request then also writes `[pilot/prompt/messages]`, the full ordered message sequence sent to the provider with inline images reduced to their byte size, and each reply writes `[pilot/rtdl/raw]`, the model output as received before parsing. These records contain user tasks and scene contents verbatim, so enable them only while debugging.

## Session transcripts

On Unix, Pilot creates each session directory with mode `0700` and its transcript and ownership files with mode `0600`. At startup it applies these permissions to existing sessions.

Pilot records the opening account’s Keystone user id in `owner.json` beside the transcript. Pilot must be able to create or read this file before accepting input. Only the opening account can continue, steer, or stop the session, including after a restart or a new login. Anonymous sessions and transcripts created before ownership was recorded can be resumed anonymously when Pilot allows it. Use a new session id when signing in to a deployment that previously ran anonymously.

Pilot keeps every session's conversation in an append-only JSON-lines file, `<session dir>/<session_id>/transcript.jsonl`. The session dir is `$ROBONIX_SESSION_DIR`, which `rbnx boot` sets to `<deploy>/rbnx-boot/sessions`, or `./sessions` when unset; each session has its own directory so records about it can live beside the transcript. Session state is not a log: boot clears old logs but never this directory, and `rbnx clean` keeps it unless given `--sessions`. History compaction removes old messages from what the model sees; the transcript keeps all of them, so no interaction is lost. Each line has `ts` and `kind`: `session` (the first line, with the session id and Pilot version), `message` (one history message; an image is recorded by size only, as `image_bytes`), `task_state` (the task state after it changed), and `compaction` (the full history that replaced the old one, with how many messages were evicted and pinned).

When Pilot receives a task for a session it has no history for, such as after a restart, it rebuilds that session from the transcript: the last `compaction` record's history, or an empty one, followed by every later `message`, plus the last `task_state`. Images are not restored. A line that does not parse, such as one cut short by a crash, is skipped with a warning. A failed write is logged, its records stay queued for the next write, and it never stops the turn. There is no retention policy yet; delete old sessions by hand or with `rbnx clean --sessions`.

## RTDL Planning Flow

Before dispatch, connection failures, HTTP 429, HTTP 5xx and interrupted replies share three retries per planning step. Delays are 1, 2 and 4 seconds unless the server supplies a numeric Retry-After (clamped to 1–10 seconds). Session status events report the reason, retry count and wait time. A stop request interrupts these waits. Before dispatch, Pilot also asks the model to correct an empty or malformed plan at most twice. Authentication errors and unrelated client errors end the request immediately. `ROBONIX_PILOT_VLM_IDLE_TIMEOUT_SECS` bounds each opening attempt and the gap between events (default 30 seconds, clamped to 5–300). After dispatch, a dropped or stalled stream ends the turn. Pilot requests cancellation and retains observed results. Check for completed or still-running actions before asking Pilot to continue.

Pilot no longer sends OpenAI `tools` / function schemas as the primary planning path. Instead, it writes the RTDL grammar and available capability list into the prompt. The model must return a single JSON object: `content` (text shown to the user), `message_updates`, `rtdl_parent_task_id`, `rtdl_description` (a short label for the tree), `rtdl` (the tree) and `task_updates`; the task fields are described under Tasks above:

```json
{
  "content": "I will inspect the current scene.",
  "message_updates": [],
  "rtdl_parent_task_id": "T1",
  "rtdl_description": "inspect the scene",
  "rtdl": {
    "op": "sequence",
    "children": [
      {
        "op": "do",
        "cap": "tiago_camera.camera_snapshot",
        "args": {}
      }
    ]
  },
  "task_updates": []
}
```

MVP RTDL supports only:

- `sequence`: ordered children.
- `parallel`: concurrent children. Executor waits for every child and does not cancel sibling branches when one fails.
- `do`: one capability call, where `cap` is the `capability_name` shown in the prompt, `<provider_id>.<area>_<name>` (for example `tiago_camera.camera_snapshot` for `robonix/primitive/camera/snapshot`), and `args` is a JSON object.

Pilot parses RTDL incrementally and submits complete nodes to Executor through `execute_stream`, so execution can begin before the model finishes its response. User-visible text waits for the complete response to validate. Invalid model output, including malformed or truncated JSON, unknown capabilities, and invalid RTDL, triggers up to two correction requests per planning round. Pilot first cancels this attempt's submitted plan and records observed execution results, then sends the error and a short cancellation notice back to the model through the existing planning loop. Each correction refreshes runtime context and counts toward `ROBONIX_PILOT_MAX_TOOL_ROUNDS`.

Executor node failures during generation, including Sentinel denials, cancel the unfinished plan and return through normal execution feedback before replanning.

Pilot sends the opening task's `auth_session_token` on the first message of each Executor plan stream, including streams opened after a steer. Client-facing plan events omit the token.

Pilot forwards `VERIFYING` node states for live visibility but does not put them in LLM history or `BatchResult`. Once verification finishes, the final leaf result is written to history exactly once; a final failure triggers replanning immediately. `BatchResult` contains only the latest final state for each node.

The dispatch record in planning history lists RTDL node definitions, including `do` nodes under a `repeat` whose count is zero. It is not evidence that those capabilities ran. Pilot records each successful `repeat` operator's completed iteration count separately; use leaf feedback to identify calls that ran.

A failed leaf requests recovery once: its parent failures and the tree's completion do not request the same recovery again. If a leaf fails while the model is still generating or submitting nodes, Pilot cancels that unfinished attempt, retains its execution results, and replans from the failure feedback. A later successful sibling still requests a planning round at completion, and requested cancellation completion still triggers its follow-up.

Parallel example:

```json
{
  "content": "I will inspect both signals.",
  "message_updates": [],
  "rtdl_parent_task_id": "T1",
  "rtdl_description": "inspect camera and health",
  "rtdl": {
    "op": "parallel",
    "children": [
      { "op": "do", "cap": "tiago_camera.camera_snapshot", "args": {} },
      { "op": "do", "cap": "tiago_health.health_state", "args": {} }
    ]
  },
  "task_updates": []
}
```

An empty sequence means the model is dispatching no new tree this round:

```json
{ "content": "Done.", "message_updates": [], "rtdl_parent_task_id": null, "rtdl_description": "", "rtdl": { "op": "sequence", "children": [] }, "task_updates": [] }
```

Pilot accepts it only when it does not contradict the task state. When a task update keeps a task `in_progress` and nothing runs — neither this session's trees nor any plan in Executor's active-plan snapshot — the model claims the task is advancing while nothing will run, so the reply is rejected and the model gets a corrective round; if it repeats, the turn ends with what the model said. The per-round reminder states the pairing rule: return an empty sequence with `"task_updates": []` if no task changes, such as while waiting for a running tree. To close a task, include its ID and status, for example `"task_updates": [{"task_id":"T1","status":"done"}]`.

Pilot uses the specific node error as model feedback when RTDL argument or condition evaluation fails or a while loop reaches its limit with the condition still true. It can start recovery while another branch is running.

### Inspecting retained outputs

Executor replaces long results with a reference to a saved file (see the Executor README). Pilot does not cut results again; the standing prompt tells the model to search the file with `run_command` instead of repeating the call.

## RTDL conditions and loops

RTDL supports `if` (`condition`, `then`, optional `else`), `repeat` (`count`, `body`), and bounded `while` (`condition`, `max_iterations`, `body`). A `do.bind` stores successful, verified output in the plan's execution context. Reference it with `{"var":"name","path":["field",0]}` in arguments or conditions. Conditions accept booleans and `{"op":"eq|ne|lt|le|gt|ge|and|or|not","args":[...]}` expressions. Missing values and non-boolean conditions fail explicitly.

Variables are isolated per plan; loops update the same binding each iteration. Bound calls wait for verification even under overlap mode, and loop iterations wait for all descendant verification. Parallel siblings must be independent; their results may be consumed after the join. Repeat counts are 0–10000 and while requires a 1–10000 iteration limit. A while condition still true at the limit fails. See [RTDL Planning Flow](#rtdl-planning-flow) for the response format and examples. During streamed generation, Pilot submits completed ordinary nodes as soon as they are safe to dispatch. It submits an `if`, `repeat`, or `while` subtree after its full JSON object closes; Executor can then evaluate its condition or repeat its body without relying on later model output. The `[pilot/rtdl]` plan tree logs include repeat counts, while limits, condition expressions and do binding names. Expressions and binding names use bounded previews. `[pilot/forest]` logs every Executor node-state event at info level and summarizes the completed plan. Compare the planned fields and forest events with Executor's `[executor/rtdl]` records to check what actually ran.
