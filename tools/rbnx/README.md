# rbnx — the Robonix CLI

`rbnx` is the command-line entry point to Robonix. It wraps build, deploy, boot, inspect, codegen, and chat operations into one binary so a user / integrator never has to remember which Rust crate or Python service owns which subcommand.

## Install

From the repo root:

```sh
make install
```

This builds the Cargo workspace and copies `rbnx` (plus the other system binaries) into `~/.cargo/bin`, then runs `rbnx setup` to register this clone as the Robonix source tree (`~/.robonix/config.yaml`). `CARGO_HOME` overrides the Cargo installation root; `ROBONIX_HOME` overrides the Robonix configuration directory.

You can also install just `rbnx`:

```sh
cargo install --force --path tools/rbnx --bin rbnx
```

## Subcommands

| Command                                                              | What it does                                                                                                                                                                              |
| -------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `rbnx build [-f MANIFEST \| -p PKG \| -g NAME]`                      | Build a deploy or a single package (incl. ROS workspaces)                                                                                                                                 |
| `rbnx boot [-f MANIFEST]`                                            | Bring up the full stack from a deploy manifest                                                                                                                                            |
| `rbnx shutdown`                                                      | Tear down what `rbnx boot` brought up                                                                                                                                                     |
| `rbnx start [-p PKG]`                                                | Launch one package directly (used internally by boot)                                                                                                                                     |
| `rbnx caps [-v]`                                                     | List capabilities currently registered with atlas                                                                                                                                         |
| `rbnx contracts`                                                     | List contracts in the loaded registry                                                                                                                                                     |
| `rbnx tools`                                                         | List the MCP capabilities visible to Pilot's model                                                                                                                                        |
| `rbnx channels`                                                      | List open consumer→provider channels                                                                                                                                                      |
| `rbnx inspect`                                                       | Dump atlas state for debugging                                                                                                                                                            |
| `rbnx codegen [--mcp]`                                               | Generate proto + MCP type stubs for a package                                                                                                                                             |
| `rbnx login [USERNAME]`                                              | Log in to Keystone and save the session                                                                                                                                                   |
| `rbnx logout`                                                        | Revoke the session and remove the saved login for this Atlas endpoint                                                                                                                     |
| `rbnx chat`                                                          | Interactive TUI chat with the pilot                                                                                                                                                       |
| `rbnx ask "..."`                                                     | Single-turn task submission; `--session ID` continues or steers a session                                                                                                                 |
| `rbnx path KEY`                                                      | Resolve a registered source path (root / capabilities / interfaces-lib / runtime-proto / robonix-api)                                                                                     |
| `rbnx setup [PATH]`                                                  | Register a robonix source tree at `PATH`                                                                                                                                                  |
| `rbnx clean`                                                         | Remove per-package build artefacts                                                                                                                                                        |
| `rbnx validate [PATH]`                                               | Validate a package manifest without building                                                                                                                                              |
| `rbnx config [-s \| -p PATH]`                                        | Show the CLI configuration, or set the package storage path                                                                                                                               |
| `rbnx docs [--out-dir DIR]`                                          | Regenerate the contract and ROS IDL reference pages from `capabilities/`                                                                                                                  |
| `rbnx describe [--provider ID] [--json]`                             | Show `CAPABILITY.md` for registered providers                                                                                                                                             |
| `rbnx init NAME [--path DIR]`                                        | Create a robot deployment directory with a `robonix_manifest.yaml`                                                                                                                        |
| `rbnx package-new NAME [-t primitive\|service\|skill] [--path DIR]`  | Create a new package                                                                                                                                                                      |
| `rbnx logs [-d DIR] [-t TAG] [-l LEVEL] [-f] [--json] [--list-tags]` | Read Scribe log files, by default from `./rbnx-boot/logs`                                                                                                                                 |
| `rbnx llm-usage [-d DIR] [--boot ID] [--json]`                       | Sum model usage records by consumer, operation, host and model—requests, outcomes, tokens and latency percentiles—by default from `$ROBONIX_LLM_METRICS_DIR` or `./rbnx-boot/llm-metrics` |
| `rbnx update [-y]`                                                   | Fast-forward cloned `url:` packages; asks first unless `-y`, and refuses without a terminal                                                                                               |
| `rbnx update --check [--json]`                                       | Report which `url:` packages have upstream commits; pulls nothing                                                                                                                         |
| `rbnx version [--json]`                                              | Version, git commit, build date, rustc, target; `--json` adds the source root                                                                                                             |

Run `rbnx <cmd> --help` for full flags.

For a deployment, `rbnx build -f robonix_manifest.yaml` and `rbnx validate -f robonix_manifest.yaml` fill missing `package_id` fields on enabled primitive, service and skill entries. The ID comes from the selected package's `package.name` (legacy `package.id`). Multiple instances may share an ID. Give each instance a unique `name`. Validation reads local directories and cached clones only. Run build first to fetch missing Git packages.

Both commands reject a conflicting ID before rewriting the file. Use `--no-fill-pkgid` for a read-only manifest check. Boot never fills IDs.

Each package manifest capability declares `transport: mcp`, `grpc`, or `ros2`, or a non-empty list such as `transport: [grpc, ros2]`. `rbnx validate` rejects invalid or duplicate transports, repeated contracts, and transports incompatible with an available contract TOML's mode. An omitted transport warns and remains accepted while existing packages migrate; `manifestVersion` stays `1`.

When a deployment enables `client_gateway`, `rbnx boot` collects the top-level `panels:` list from its enabled packages, including package-backed `system:` entries. Each panel uses the package name and its declared name as its identity, and follows the deployment provider's Atlas lifecycle. An HTTP panel declares `name`, `title`, `type: http`, and `port`. The upstream defaults to `127.0.0.1` and `/`. A package can use `host_config` and `port_config` to name keys in its deployment configuration. `host_env` and `port_env` name fallback environment variables. A resolved port of zero omits the panel. Gateway's deployment `config` must be a mapping when set, and `fixed_links` must be a list when present. `rbnx boot` rejects an invalid type even when there are no package panels to add. `rbnx validate` checks the package manifest.

`rbnx install [--github REPO \| --path DIR]`, `rbnx list`, and `rbnx info NAME` manage system-installed packages. They are legacy commands, hidden from `rbnx --help`; deployment manifests with `rbnx build` and `rbnx boot` replace them.

Set `ROBONIX_KEYSTONE_PROVIDER_ID` across the deployment if Keystone registers under a custom id. Signed-in `rbnx ask` and `rbnx chat` use the exact Atlas provider id `liaison`. When Atlas lists Keystone, `rbnx login` prompts for a password without echoing it. It saves the session for that Atlas endpoint in `~/.robonix/session.yaml` (mode `0600` on Unix). Set `ROBONIX_HOME` to change the directory. With Keystone registered, `rbnx ask` requires a saved login or `ROBONIX_SESSION_TOKEN`. `rbnx chat` can also prompt for login. When Keystone is absent, both commands use the local OS user. In a deployment with only Pilot and no Liaison or Keystone, `rbnx ask` submits directly to Pilot. For remote connections, use a trusted network or an encrypted tunnel because the gRPC connection carries credentials in plaintext.

`rbnx boot` passes each component its own `require_keystone` setting from `system.liaison`, `system.pilot`, or `system.executor`. Each component gives its CLI flag precedence over its environment variable, then its manifest value.

`rbnx tools` follows contract metadata and omits entries marked `llm_callable = false`; `rbnx contracts` still lists those contracts and marks them `pilot-hidden`, because they remain registered and callable by system consumers.

### Packages in a repository subdirectory

In `robonix_manifest.yaml`, set `pkgpath` on a `primitive`, `service` or `skill` entry to select a package inside a Git repository.

```yaml
service:
  - name: mapping
    url: https://github.com/syswonder/robonix
    branch: dev
    pkgpath: services/mapping
```

Entries with the same URL and branch share one clone. Omit `pkgpath` to use the repository root. The directory must stay inside the checkout and cannot contain `..` components. A `manifest` override is relative to the selected package. For a local package, set `path` directly and omit `pkgpath`.

### What a boot leaves behind

When boot prepares an unbuilt system package, it uses the deployment's `manifest:` selector, including Jetson Native and Docker variants.

During boot, `rbnx` compares package manifest transport declarations with Atlas registrations, including Soma-managed primitives and skills. It warns once per mismatch; missing registrations are reported only while the package is ACTIVE. A manifest without transport declarations gets one warning and skips comparison. These diagnostics do not fail startup.

`rbnx boot` writes `<manifest-dir>/rbnx-boot/deployment.lock` before it spawns anything. Each package records what the manifest asked for and what that resolved to, kept apart the way `flake.lock` keeps them:

```yaml
version: 1
packages:
  - name: mapping
    original:
      url: https://github.com/syswonder/service-map-rbnx
      branch: feat/map-localizer
    locked:
      commit: df2ba718c0de1a5f...
      dirty: true
      dirty_digest: sha256:9c5e5cd...
```

Entries are sorted and nothing is timestamped, so the file changes when the deployment changes rather than every time it runs — a lock that rewrites itself on every boot is one nobody reads a diff of. A dirty checkout gets a digest of its uncommitted changes, not just a flag: a flag cannot tell two different local edits apart.

A manifest pins packages by branch, and a cache is cloned once and then reused untouched, so "the same manifest" is not the same code twice — a deployment was found running three commits behind its branch with hand-applied edits on top, and nothing about the run recorded it. The lockfile is that record. It is written, not enforced: boot still runs whatever the cache holds, and a dirty checkout is warned about rather than refused.

Next to the lock, `rbnx-boot/logs/` holds each component's log and `rbnx-boot/sessions/` holds session state: boot passes it to system components as `ROBONIX_SESSION_DIR` (an existing value wins), and Pilot keeps each session's transcript there so the session survives a restart. Boot clears old log files but never touches `sessions/`. `rbnx-boot/llm-metrics/` holds one JSON line per model request (see `robonix_api.llm`); boot exports it as `ROBONIX_LLM_METRICS_DIR` (an existing value wins), never clears it, and `rbnx llm-usage` sums it. `rbnx clean -f` removes everything under `rbnx-boot/` except `cache/`, `sessions/` and `llm-metrics/`; pass `--cache`, `--sessions` or `--llm-metrics` to remove each of those too.

## Built-in system components

`rbnx boot` starts declared components in dependency order (Atlas, Chronos, Sentinel, Executor, Keystone, Soma, Vitals, Pilot, Liaison). Deployments with primitives or skills also start Soma. Boot passes each manifest block without `status` via `--config-json` and maps selected settings to CLI flags.

Declare `system.sentinel` to start the local [JSON Sentinel](../../system/sentinel/README.md). Set `system.executor.sentinel_provider_id` to enable checks. Executor skips checks when no provider ID is set, even if Sentinel is running.

To start and use the local service with its default Atlas ID, configure both entries.

```yaml
system:
  sentinel: {}
  executor:
    sentinel_provider_id: sentinel
```

For an external Sentinel, omit `system.sentinel` and set the provider ID to its Atlas ID, even if that ID is `sentinel`. You can also run a local Sentinel under a different ID.

Move legacy Executor settings `sentinel_listen`, `sentinel_rules` and `sentinel_rules_seed` to `system.sentinel` as `listen`, `rules` and `rules_seed`. Rule paths are relative to the manifest. Rule environment variables alone never start a service or enable checks.

Liaison discovers Pilot through Atlas when submitting a task.

Chronos registers `robonix/system/chronos/get_wall_time`. Pilot lists it like any other capability, so the model can read the current date and time.

The optional `system.pilot.vlm.reasoning_effort` manifest setting is forwarded to Pilot's OpenAI-compatible request.

For example, this enables Vitals without a separate terminal or global `RUST_LOG` setting:

```yaml
system:
  vitals:
    listen: 127.0.0.1:50093
    log: info
```

## Model catalog

`rbnx boot` resolves the model catalog before spawning anything:

1. `ROBONIX_LLM_CATALOG` when set (absolute path);
2. the deployment manifest's optional `model_catalog:` path, relative to the manifest;
3. `~/.robonix/models.yaml` when that file exists.

It loads and validates the catalog, resolves Pilot's target when Pilot has no explicit `vlm` block, and exports `ROBONIX_LLM_CATALOG` plus `ROBONIX_LLM_KEY_ENVS` (the exact `api_key_env` names the catalog uses). Pilot and the Python catalog consumers receive only the [runtime settings](../../pylib/robonix-api/robonix_api/llm/runtime_env.txt) and those key variables; a `VLM_API_KEY`/`MEMGRAPH_LLM_API_KEY` is forwarded only with its own endpoint. A selected explicit Pilot key is also retained. Python package hooks apply this through the [catalog launcher](../../pylib/robonix-api/robonix_api/llm/README.md#deployment). Other services inherit the deployment environment. Boot passes `ROBONIX_KEYSTONE_BOOTSTRAP_ADMIN_PASSWORD` only to Keystone. The CLI keeps `ROBONIX_SESSION_TOKEN` out of deployment subprocesses, including package build and start scripts. Both restrictions also apply to the manifest's `env` block.

Pilot preflight uses the same configuration parser as the Pilot binary, including environment overrides, explicit keys and protocol validation.

Explicit `system.pilot.vlm` config wins over the catalog. A `vlm` block with only `model` selects that catalog id; omit `vlm` to resolve by `ROBONIX_LLM_FEATURES` (default `vision,tools,stream`). A broken catalog fails boot before any component prints `[ OK ]`. Pilot's boot line includes the request model, redacted endpoint, catalog id when selected, and the configuration source.

## Environment

`rbnx build` and `rbnx boot` apply the deployment's top-level `env` before checking `status`. For example, `env: {FEATURE_STATE: disabled}` disables entries with `status: ${FEATURE_STATE}`.

- `ROBONIX_ATLAS` — atlas endpoint, default `localhost:50051`.
- `ROBONIX_SESSION_TOKEN` — Keystone session token for automation. It takes precedence over the saved login.
- `ROBONIX_LIAISON_REQUIRE_KEYSTONE`, `ROBONIX_PILOT_REQUIRE_KEYSTONE`, and `ROBONIX_EXECUTOR_REQUIRE_KEYSTONE` override the corresponding component's manifest setting.
- `ROBONIX_LLM_CATALOG` — model catalog path; overrides the manifest path and the user-level default.
- `VLM_API_KEY` / `VLM_BASE_URL` / `VLM_MODEL` — legacy values referenced by explicit manifest `vlm` blocks, which take precedence even with a catalog.
- `ROBONIX_DRIVER_INIT_TIMEOUT_S` — seconds `rbnx boot` waits for a package's `Driver(CMD_INIT)` reply. Default 90.
- `RBNX_GH_MIRROR` — prefix tried before `https://github.com/` URLs when cloning `url:` packages. Default `https://ghfast.top/`; set it empty to clone from GitHub directly.
- `ROBONIX_CODEGEN_BIN` — path to the `robonix-codegen` binary that `rbnx codegen` runs. Without it, rbnx looks in `~/.cargo/bin`, the workspace `target/`, and `PATH`, then falls back to `cargo run`.

`rbnx chat` requires Liaison to be registered in Atlas. It also reads:

- `ROBONIX_CHAT_MIC_NODE` / `ROBONIX_CHAT_SPEAKER_NODE` — provider ids of the microphone and speaker to use. They override `~/.robonix/chat.yaml`, which stores the choices made in the chat device picker (Ctrl+A reopens it).
- `ROBONIX_CHAT_ASR_NODE` / `ROBONIX_CHAT_TTS_NODE` — provider ids of the ASR and TTS services. Unset lets Liaison pick from Atlas.
- `ROBONIX_CHAT_VOICE_SECONDS` — recording length per voice turn. Unset or 0 uses Liaison's default.
- `ROBONIX_CHAT_VOICE_LANG` — language hint passed to ASR.
- `ROBONIX_CHAT_VOICE_TTS` — set to `0`, `false`, `no`, or `off` to skip spoken replies.

A skill that is only a manual and scripts needs no process. Put `CAPABILITY.md` beside `package_manifest.yaml`, leave out `start` and keep `capabilities: []`. List the package under `skill` in `robonix_manifest.yaml` as usual. Soma registers the manual during `rbnx boot` and removes it on shutdown. The entry's `name` is the provider id, and the namespace follows `package.name`: `robonix.skill.code_tools` is `robonix/skill/code_tools`. `rbnx start` rejects such a package because it has nothing to run.

An [Agent Skill](https://agentskills.io/specification), the `SKILL.md` format of Claude Code and Codex, installs unchanged. A directory with a `SKILL.md` and no `package_manifest.yaml` is such a package. Point `manifest` at the file when the repository holds several skills:

```yaml
skill:
  - name: motion_planning
    url: https://github.com/google-deepmind/robotics-antigravity-plugin
    manifest: plugins/robotics/skills/motion-planning/SKILL.md
  - name: my_skill
    path: ${HOME}/.claude/skills/my-skill
```

The namespace comes from the skill's `name`, with `-` written as `_`: `motion-planning` is `robonix/skill/motion_planning`. `rbnx build` clones a shared repository once and writes nothing into the skill directory. It does not install the skill's dependencies. Put them in the Python environment that Executor uses. Claude Code extensions such as `allowed-tools`, `$ARGUMENTS`, hooks and `` !`command` `` have no effect.

Package instance settings belong in the deployment manifest's nested `config:` mapping. `rbnx boot` serializes that mapping and sends it to the provider through `Driver(CMD_INIT)`; it does not create a second package configuration file.

Each primitive, service, or skill entry's `name` is its Atlas provider id and must be non-empty, whitespace-normalized, and unique across those package sections. `rbnx boot` passes that identity to the package as `RBNX_INSTANCE_NAME`; the Python SDK uses it for registration, capability declaration, heartbeat, and lifecycle state while preserving the package's source-level id for standalone `rbnx start`. Startup waits up to 60 seconds (override with `ROBONIX_DRIVER_REGISTER_TIMEOUT_S`) for a fresh registration of that exact id, so unrelated providers that register concurrently cannot receive the instance's lifecycle config. If that id is already live in Atlas before spawn, startup fails rather than taking over the existing provider.

Soma's package launcher shares the lifecycle Driver calls used by `rbnx start`, `rbnx boot`, and managed shutdown. These calls use Atlas `connect_channel`.

If `rbnx shutdown` cannot confirm that a component stopped, it logs the component, its PGID and the failed check, keeps `rbnx-boot/state.json` and exits with an error. A process that exits while being inspected counts as stopped.

Package authors normally omit Driver from `capabilities`; rbnx and current codegen automatically select and register `robonix/lifecycle/driver`. Explicit shared selection is accepted, and one explicitly selected namespace Driver remains compatible when it exactly matches `<provider namespace>/driver`. A legacy manifest may use a current shared runtime Driver while it is migrated; the reverse shared-to-legacy substitution is rejected. At runtime every provider must expose exactly one lifecycle Driver; missing, mismatched, unrelated, and dual registrations all fail startup before config is delivered.

The compatibility handshake is fail-closed. For an omitted Driver, rbnx exports `ROBONIX_DRIVER_CONTRACT_ID=robonix/lifecycle/driver` and clears the compatibility marker. For an explicit legacy Driver, rbnx exports that exact ID plus `ROBONIX_DRIVER_ALLOW_OLD_ARTIFACT_FALLBACK=1`; despite its historical name, the marker permits only legacy-manifest to shared-runtime migration. The SDK uses a complete legacy service pair when present, or a complete shared pair when the legacy pair is wholly absent. Partial stubs, zero or multiple runtime Drivers, unrelated IDs, and shared-to-legacy fallback all fail startup, so config is never silently lost and no provider is promoted without a Driver.

## How it finds the source tree

Many subcommands (codegen, build, boot) need to resolve paths inside the Robonix source repo (the IDL tree under `capabilities/lib`, the atlas proto under `system/atlas/proto`, the Python SDK under `pylib/robonix-api`). `rbnx setup` writes the absolute path of the current clone into `~/.robonix/config.yaml`; later calls anywhere on disk resolve those keys via `rbnx path`.

The repo root is identified by the presence of `Cargo.toml`, `capabilities/`, and `capabilities/lib/` (the IDL tree).
