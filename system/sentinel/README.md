# Sentinel - capability-call policy

`robonix-sentinel` runs as a separate service. It checks JSON rules before Executor dispatches each RTDL `do` call.

Rules can match a contract wildcard, exact Keystone users or roles, local-time windows, typed call arguments, and typed robot context. The highest-priority matching rule wins. Calls are allowed when no rule applies, while a candidate rule with unavailable or wrongly typed trusted data fails closed.

See [the Webots demo](../../robots/pal-tiago/deploy/webots/SENTINEL_DEMO.md) for policy setup.

`list_rules` and `replace_rules` require a Keystone administrator (`ROBONIX_KEYSTONE_PROVIDER_ID`, default `keystone`). Sentinel validates and saves replacements before applying them.

## Running the JSON service

For `rbnx boot`, declare [`system.sentinel`](config.spec) to start the service. To use it for checks, set `system.executor.sentinel_provider_id` to the service's Atlas ID (default `sentinel`).

With Atlas running, you can also start both processes manually.

```sh
cargo build -p robonix-sentinel -p robonix-executor
target/debug/robonix-sentinel &
target/debug/robonix-executor --sentinel-provider-id sentinel
```

| Flag            | Environment variable                        | Purpose                                                                   |
| --------------- | ------------------------------------------- | ------------------------------------------------------------------------- |
| `--atlas`       | `ROBONIX_ATLAS_ENDPOINT` or `ROBONIX_ATLAS` | Atlas at `127.0.0.1:50051`                                                |
| `--id`          |                                             | Atlas ID, default `sentinel`                                              |
| `--listen`      | `ROBONIX_SENTINEL_LISTEN`                   | Checks and rule management on `127.0.0.1`, default port `50062`           |
| `--rules`       | `ROBONIX_SENTINEL_RULES`                    | Active `sentinel-rules.json` under `ROBONIX_DATA_DIR` or `rbnx-boot/data` |
| `--rules-seed`  | `ROBONIX_SENTINEL_RULES_SEED`               | Validate and copy initial rules when the active file is absent            |
| `--config-json` |                                             | Manifest settings from `rbnx boot`                                        |

Without an active file or seed, Sentinel starts with no rules. Unreadable or invalid rules prevent startup.

Deactivation and shutdown immediately block new checks and rule management, even if Atlas fails to acknowledge the transition. Only a confirmed activation reopens the service.

## Implementing check_call

[check_call](../../capabilities/system/sentinel/check_call.v1.toml) is a bidirectional gRPC stream. The JSON service answers `BEFORE` with `ALLOW` or `DENY` and closes the stream. It trusts the caller's user ID and roles, so run it only on a trusted host.

Other implementations can request `AFTER` alone or `WHILE` with `AFTER`. Match [decisions](../../capabilities/lib/sentinel/msg/CheckCallDecision.msg) to [inputs](../../capabilities/lib/sentinel/msg/CheckCallInput.msg) by `execution_id` and `timing`. An `AFTER` can start a new stream or repeat when Executor confirms [termination](../../capabilities/lib/sentinel/msg/DispatchState.msg).

## Tests

Run the policy tests from the repository root:

```bash
cargo test -p robonix-sentinel
```

For the local Keystone-to-Executor test, including Liaison, Pilot, and `rbnx`, build the binaries and run:

```bash
cargo build --workspace
scripts/test_sentinel_keystone.sh
```

The script needs Python with `grpcio` and `grpcio-tools`.
