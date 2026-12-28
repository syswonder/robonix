// SPDX-License-Identifier: MulanPSL-2.0
// Command Module
//
// Command definitions and execution for robonix-cli

use anyhow::{Context, Result};
use clap::Subcommand;
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::{Channel, ChannelContract};
use std::path::PathBuf;

use robonix_cli::Config;

mod ask;
mod auth;
pub(crate) mod boot_watchdog;
mod build;
mod chat;
mod check_remotes;
mod clean;
mod codegen;
mod config;
mod deploy;
mod docs;
mod doctor;
mod info;
mod init;
mod inspect;
mod install;
mod list;
mod llm_usage;
mod logs;
mod package_ids;
mod package_new;
mod path;
mod pull_images;
mod run_package;
mod setup;
mod shutdown;
mod teardown;
mod update;
mod user;
mod validate;
mod version;

const DEFAULT_ENDPOINT: &str = "localhost:50051";

async fn with_channel<C: ChannelContract, T, F: Future<Output = Result<T>>>(
    atlas: &AtlasClient,
    consumer_id: &str,
    provider_id: &str,
    call: impl FnOnce(Channel<C>) -> F,
) -> Result<T> {
    let channel = atlas
        .connect_channel::<C>(consumer_id, provider_id, C::ID, C::TRANSPORT)
        .await?;
    let result = call(channel.clone()).await;
    let cleanup = channel
        .close()
        .await
        .with_context(|| format!("close {} channel on {provider_id}", C::ID));
    if result.is_err()
        && let Err(error) = &cleanup
    {
        robonix_scribe::warn!("{error:#}");
    }
    let response = result?;
    cleanup?;
    Ok(response)
}

// gRPC listeners bind IPv4, while localhost may resolve to ::1 first.
fn canonical_endpoint(server: &str) -> String {
    let endpoint = if server.starts_with("http://") || server.starts_with("https://") {
        server.to_string()
    } else {
        format!("http://{server}")
    };
    for scheme in ["http://", "https://"] {
        if let Some(authority) = endpoint.strip_prefix(scheme)
            && let Some(rest) = authority.strip_prefix("localhost")
            && (rest.is_empty() || rest.starts_with(':') || rest.starts_with('/'))
        {
            return format!("{scheme}127.0.0.1{rest}");
        }
    }
    endpoint
}

#[derive(Subcommand)]
pub enum Commands {
    /// Log in to Keystone with a username and password
    Login {
        /// Account username. Prompts when omitted.
        username: Option<String>,
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
    },
    /// Revoke the current Keystone login session
    Logout {
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
    },
    /// Manage Keystone user accounts, passwords, and signup settings
    User {
        #[command(subcommand)]
        action: user::UserAction,
    },
    /// Build a package (local path or system-installed)
    Build {
        /// Deployment manifest to build (builds every declared package)
        #[arg(short = 'f', long, value_name = "FILE", conflicts_with_all = ["path", "global"])]
        file: Option<PathBuf>,
        /// Local package path (relative to $RBNX_INVOCATION_CWD, else process cwd)
        #[arg(short = 'p', long)]
        path: Option<PathBuf>,
        /// Build by system-installed package name
        #[arg(short = 'g', long)]
        global: Option<String>,
        /// Clean build (remove rbnx-build before building). Default: incremental.
        #[arg(long)]
        clean: bool,
        /// Skip the remote-provider freshness check before building cached packages.
        /// Useful when offline or when the deployment cache is intentionally pinned.
        #[arg(long)]
        no_update_check: bool,
        /// Check package IDs without writing missing IDs to the deployment.
        #[arg(long)]
        no_fill_pkgid: bool,
    },
    /// Start one package (runs its `start` block; blocks until it exits)
    ///
    /// Defaults to the package containing the current directory when `-p`
    /// is omitted. The pre-dev-packaging `-n / --node` flag is gone — one
    /// package = one start body now.
    Start {
        /// Package path or installed name; relative paths use $RBNX_INVOCATION_CWD, else process cwd.
        /// If omitted, rbnx walks up from the current directory to find a package manifest.
        #[arg(short = 'p', long)]
        package: Option<String>,
        /// Registry endpoint (default: 127.0.0.1:50051)
        #[arg(long)]
        endpoint: Option<String>,
        /// Per-instance config file (JSON or YAML). Decoded and delivered to
        /// the provider through Driver(CMD_INIT). It has the same shape as a
        /// package's nested `config:` block in `robonix_manifest.yaml`.
        #[arg(short = 'c', long)]
        config: Option<PathBuf>,
        /// Inline config overrides. Repeatable, dotted-path keys, e.g.
        /// `--set sensors.lidar2d=true --set algo=rtabmap`. Layered on
        /// top of `--config` (sets win). Values are JSON-parsed when
        /// possible (so `--set max_speed=0.5` is a number, `--set on=true`
        /// is a bool); fall back to a string when JSON parsing fails.
        #[arg(short = 's', long = "set", value_name = "KEY=VALUE")]
        set: Vec<String>,
        /// Package manifest filename to use instead of the default
        /// `package_manifest.yaml`. Lets a package ship per-deployment-target
        /// variants (e.g. `package_manifest.jetson-native.yaml`). `rbnx boot`
        /// passes this through from a deploy entry's `manifest:` field.
        #[arg(short = 'm', long)]
        manifest: Option<String>,
    },
    /// Boot the whole stack from a `robonix_manifest.yaml` (until Ctrl-C)
    ///
    /// Brings up declared built-in system components
    /// (atlas/chronos/sentinel/executor/keystone/soma/vitals/pilot/liaison), other system packages, and
    /// every package declared under `primitive`/`service`/`skill`.
    /// `rbnx deploy` is kept as an alias for back-compat.
    #[command(alias = "deploy")]
    Boot {
        /// Password captured before the CLI starts deployment subprocesses.
        #[arg(skip)]
        bootstrap_password: Option<std::ffi::OsString>,
        /// Path to the deployment manifest (default: `./robonix_manifest.yaml`).
        #[arg(short = 'f', long, default_value = "robonix_manifest.yaml")]
        file: PathBuf,
        /// Directory for per-component logs (default: `<manifest-dir>/rbnx-boot/logs`).
        #[arg(long)]
        log_dir: Option<PathBuf>,
        /// Skip starting the `system:` block (atlas/pilot/etc). Useful when
        /// those are already running externally.
        #[arg(long)]
        skip_system: bool,
        /// Skip the remote-provider freshness check (the per-package
        /// `git fetch` pass that runs before boot). Use when offline or in a
        /// hurry.
        #[arg(long)]
        no_update_check: bool,
        /// Stream append-only, Scribe-backed component logs during boot.
        /// Disables animated cursor updates so output can be read or piped
        /// like a Linux/FreeBSD kernel boot log or Android logcat.
        #[arg(short, long)]
        verbose: bool,
    },
    /// Internal detached cleanup process for one `rbnx boot` invocation.
    #[command(name = "__watch-boot", hide = true)]
    WatchBoot {
        #[arg(long)]
        state: PathBuf,
        #[arg(long)]
        boot_pid: u32,
        #[arg(long)]
        boot_start_time_ticks: Option<u64>,
        #[arg(long)]
        boot_id: String,
    },
    /// Update remote (`url:`) providers to their latest upstream commit
    ///
    /// In a deploy dir (or with `-f <manifest>`) updates ALL cloned remote
    /// providers; with `-p <dir>` (or inside a package checkout) updates just
    /// that one. Shows an overview and asks for confirmation before pulling;
    /// when stdin is not a terminal it refuses unless `--yes` is given.
    Update {
        /// Update a single package checkout at this path.
        #[arg(short = 'p', long)]
        path: Option<PathBuf>,
        /// Deploy manifest whose remote providers to update
        /// (default: `./robonix_manifest.yaml`).
        #[arg(short = 'f', long)]
        file: Option<PathBuf>,
        /// Pull without asking for confirmation.
        #[arg(short = 'y', long, conflicts_with = "check")]
        yes: bool,
        /// Report which providers of the deploy have updates; pull nothing.
        #[arg(long, conflicts_with = "path")]
        check: bool,
        /// With --check, print the report as one JSON object.
        #[arg(long, requires = "check")]
        json: bool,
    },
    /// Tear down a stack previously brought up by `rbnx boot`
    ///
    /// Reads the per-manifest state file boot writes
    /// (`<manifest-dir>/rbnx-boot/state.json`) to kill the right process
    /// groups + docker containers, so the host doesn't accumulate orphaned
    /// drivers when boot dies on an error path or its shell window is closed.
    Shutdown {
        /// Path to the deployment manifest (default: `./robonix_manifest.yaml`).
        #[arg(short = 'f', long, default_value = "robonix_manifest.yaml")]
        file: PathBuf,
    },
    /// Drop build artifacts (`rbnx-build/`), per-package or per-deploy
    ///
    /// `rbnx clean -p <pkg>` removes `<pkg>/rbnx-build/`. `rbnx clean -f
    /// <manifest>` recurses over every package the manifest references
    /// (path: + url: + system/*), wipes each one's `rbnx-build/`, and clears
    /// the deploy's `rbnx-boot/{logs,state.json}`. `--cache` also wipes
    /// `rbnx-boot/cache/` (forces re-clone of url: packages). Defaults to the
    /// package containing cwd when neither `-p` nor `-f` is given.
    Clean {
        /// Package path (defaults to walking up from cwd).
        #[arg(short = 'p', long)]
        package: Option<PathBuf>,
        /// Deploy manifest path. When set, recurses over the manifest.
        #[arg(short = 'f', long)]
        file: Option<PathBuf>,
        /// With `-f`, also wipe `rbnx-boot/cache/` (force re-clone).
        #[arg(long)]
        cache: bool,
        /// With `-f`, also wipe `rbnx-boot/sessions/` (Pilot session
        /// transcripts, which restore sessions after a restart).
        #[arg(long)]
        sessions: bool,
        /// With `-f`, also wipe `rbnx-boot/llm-metrics/` (per-request model
        /// usage records, which `rbnx llm-usage` sums).
        #[arg(long)]
        llm_metrics: bool,
    },
    /// Install a package from GitHub or local path
    ///
    /// Legacy system-installed-package tooling; superseded by deploy
    /// manifests (`rbnx boot`/`build`). Hidden from the command list but
    /// still functional.
    #[command(hide = true)]
    Install {
        /// Install from GitHub (e.g. user/repo or <https://github.com/user/repo>)
        #[arg(long)]
        github: Option<String>,
        /// Install from local path
        #[arg(long)]
        path: Option<PathBuf>,
    },
    /// List system-installed packages (legacy; hidden)
    #[command(hide = true)]
    List,
    /// Show details of a system-installed package (legacy; hidden)
    #[command(hide = true)]
    Info {
        /// Package name
        name: String,
    },
    /// Validate a package manifest without building
    ///
    /// If no path is given, rbnx walks up from the current directory to find
    /// a package manifest.
    Validate {
        /// Validate a deployment using local and cached packages only.
        #[arg(short = 'f', long, conflicts_with = "path")]
        file: Option<PathBuf>,
        /// Check package IDs without writing missing IDs to the deployment.
        #[arg(long)]
        no_fill_pkgid: bool,
        /// Package directory (relative paths use $RBNX_INVOCATION_CWD, else process cwd)
        path: Option<PathBuf>,
    },
    /// Configure robonix-cli
    Config {
        /// Set package storage path
        #[arg(short = 'p', long)]
        set_storage_path: Option<PathBuf>,
        /// Show current configuration
        #[arg(short, long)]
        show: bool,
    },
    /// Run codegen for a package (proto + gRPC stubs + MCP types)
    ///
    /// Wraps robonix-codegen + Python grpcio-tools: stages system protos under
    /// `<pkg>/rbnx-build/proto-staging/`, then emits generated artifacts under
    /// `<pkg>/rbnx-build/codegen/`. If `-p` is omitted, rbnx walks up from the
    /// current directory to find a package manifest.
    Codegen {
        /// Package path (relative to $RBNX_INVOCATION_CWD, else process cwd)
        #[arg(short = 'p', long)]
        package: Option<PathBuf>,
        /// Also generate robonix_mcp_types/ (for MCP-based packages)
        #[arg(long)]
        mcp: bool,
        /// Also generate ros2_idl/ — the canonical ROS 2 message overlay
        /// (source). Build it with `colcon build` in a ROS 2 environment and
        /// source install/setup.bash so rclpy types are Robonix's.
        #[arg(long)]
        ros2: bool,
        /// Remove previous generated outputs before regenerating (never removes rbnx-build/ws/)
        #[arg(long)]
        clean: bool,
        /// Directory (relative to package root, or absolute) containing generated artifact directories.
        /// Defaults to `<package>/rbnx-build/codegen`.
        #[arg(long)]
        out_dir: Option<PathBuf>,
        /// Python interpreter used for grpcio-tools generation and import validation.
        /// Precedence: this flag, then RBNX_CODEGEN_PYTHON; it must have the pinned
        /// protobuf, grpcio-tools and grpcio. Without either, rbnx uses the toolchain
        /// it manages under the robonix home.
        #[arg(long, value_name = "PATH")]
        python: Option<PathBuf>,
    },
    /// Regenerate the mdBook contract + ROS IDL reference
    ///
    /// Rebuilds `docs/src/reference/{contracts,idl}.md` from `capabilities/`.
    /// Auto-generated + version-stamped — run after changing any contract or
    /// IDL so the browsable reference stays in sync.
    Docs {
        /// Output directory (default: `<root>/docs/src/reference`).
        #[arg(long)]
        out_dir: Option<PathBuf>,
    },
    /// Register this directory as the robonix source tree
    ///
    /// Persists to ~/.robonix/config.yaml. Call once from a cloned robonix
    /// repo so packages anywhere on disk can find capabilities/IDL.
    Setup {
        /// Path to the robonix repo root (default: $RBNX_INVOCATION_CWD or process cwd).
        /// If the given path is a sub-directory, walks up to find the root.
        path: Option<PathBuf>,
    },
    /// Print an absolute path in the robonix source tree (for build scripts)
    ///
    /// Keys: root, rust, capabilities, interfaces-lib, runtime-proto, robonix-api.
    Path {
        /// Path key to resolve (see above).
        key: String,
    },
    /// Diagnose host toolchain, Docker, JetPack/GPU, mirrors, and LLM config
    Doctor {
        /// Output machine-readable JSON report
        #[arg(long)]
        json: bool,
        /// Probe external GitHub, GHCR mirror, Rustup, and PyPI endpoints
        #[arg(long)]
        online: bool,
    },
    /// Pull prebuilt Robonix Docker images via China/GHCR mirrors
    PullImages {
        /// Override remote image tag (default: dev-<arch>, or dev-jetpack-arm64 for Jetson mapping)
        #[arg(long)]
        tag: Option<String>,
        /// Comma-separated subset to pull (e.g. mapping,nav2,explore,scene,scene-dualmap,webots-sim)
        #[arg(long)]
        only: Option<String>,
        /// Comma-separated GHCR registry/mirror list (default: ghcr.nju.edu.cn,ghcr.m.daocloud.io,ghcr.io)
        #[arg(long)]
        mirrors: Option<String>,
        /// Registry namespace/organization (default: robonix-os)
        #[arg(long)]
        namespace: Option<String>,
        /// Re-pull images even if already present locally
        #[arg(long)]
        force: bool,
    },
    /// Print the version and the git commit this binary was built from
    Version {
        /// Print one JSON object, with the source tree `rbnx path root` resolves.
        #[arg(long)]
        json: bool,
    },

    /// List registered capabilities (one row per provider)
    ///
    /// Pass -v to expand the per-provider capability list, lspci -tv style.
    #[command(alias = "nodes")]
    Caps {
        /// robonix-atlas endpoint
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output as JSON (forces full detail regardless of -v)
        #[arg(long)]
        json: bool,
        /// Expand each provider's capability list; without this, only the
        /// summary header line per provider is printed.
        #[arg(short = 'v', long)]
        verbose: bool,
    },
    /// List atlas's loaded contract registry
    ///
    /// Every `<root>/capabilities/**/*.toml` atlas parsed at startup. -v for
    /// field-level schemas + source paths; -p/--prefix filters by namespace.
    Contracts {
        /// robonix-atlas endpoint
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Filter by id prefix (e.g. `robonix/primitive/camera/`)
        #[arg(short = 'p', long)]
        prefix: Option<String>,
        /// Output as JSON (forces full detail)
        #[arg(long)]
        json: bool,
        /// Expand each contract's field schema + source toml path
        #[arg(short = 'v', long)]
        verbose: bool,
    },
    /// Show CAPABILITY.md for registered providers (all, or one with --provider)
    Describe {
        /// robonix-atlas endpoint
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Show full CAPABILITY.md content for a specific provider_id
        #[arg(long, alias = "node")]
        provider: Option<String>,
        /// Output as JSON
        #[arg(long)]
        json: bool,
    },
    /// Print every MCP-callable tool visible to the agent (executor builtins + provider capabilities)
    Tools {
        /// robonix-atlas endpoint
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output as JSON
        #[arg(long)]
        json: bool,
    },
    /// Show active channels (consumer→provider connections opened via ConnectCapability)
    Channels {
        /// robonix-atlas endpoint
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
    },
    /// Dump full runtime state as JSON (providers, capabilities, channels)
    Inspect {
        /// robonix-atlas endpoint
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
    },

    /// Chat with the Robonix agent in an interactive TUI
    Chat {
        /// robonix-atlas endpoint (used to discover agent)
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
    },

    /// Initialize a new robot deployment directory (creates robonix_manifest.yaml)
    Init {
        /// Robot deployment directory name
        name: String,
        /// Parent directory (default: current directory)
        #[arg(long)]
        path: Option<PathBuf>,
    },

    /// Create a new package under the appropriate role directory
    PackageNew {
        /// Package name
        name: String,
        /// Package type: primitive, service, or skill
        #[arg(short = 't', long = "type", default_value = "service")]
        pkg_type: String,
        /// Target package directory to create (when given, --type is ignored)
        #[arg(long)]
        path: Option<PathBuf>,
    },

    /// One-shot non-interactive prompt to the agent (stdout, then exit)
    ///
    /// Same gRPC path as `rbnx chat` (atlas connect → SubmitTask → stream
    /// PilotEvent) but prints events to stdout and exits when the stream
    /// closes. Useful for scripted tests / CI / agent-driven runs.
    Ask {
        /// The user message to send to the pilot.
        prompt: String,
        /// robonix-atlas endpoint
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Emit one JSON object per pilot event on stdout (line-delimited).
        /// Default is human-readable text with tool-call summaries.
        #[arg(long)]
        json: bool,
        /// Continue this Pilot session instead of starting a new one. Sent
        /// while an earlier task of the session runs, the prompt steers it.
        #[arg(long)]
        session: Option<String>,
    },
    /// Read Scribe JSON-lines log files and render them with optional
    /// tag / level filtering.  Point at a log directory or read the
    /// default `<manifest-dir>/rbnx-boot/logs`.
    Logs {
        /// Log directory (default: `./rbnx-boot/logs` or `$SCRIBE_LOG_DIR`).
        #[arg(short = 'd', long)]
        log_dir: Option<PathBuf>,
        /// Filter to one or more tags (OR semantics).
        #[arg(short = 't', long)]
        tag: Vec<String>,
        /// Minimum level to show (debug < info < warn < error).
        #[arg(short = 'l', long)]
        level: Option<String>,
        /// Follow mode — keep reading new lines as they arrive (tail -f).
        #[arg(short = 'f', long)]
        follow: bool,
        /// Output raw JSON lines instead of logcat-style rendering.
        #[arg(long)]
        json: bool,
        /// List the distinct tags present in the logs (with record counts)
        /// instead of printing records — handy for discovering `-t` values.
        #[arg(long)]
        list_tags: bool,
    },
    /// Sum the per-request model usage records by consumer, operation, host
    /// and model: requests, outcomes and reported tokens.
    LlmUsage {
        /// Records directory (default: `$ROBONIX_LLM_METRICS_DIR`, else
        /// `./rbnx-boot/llm-metrics`).
        #[arg(short = 'd', long)]
        dir: Option<PathBuf>,
        /// Only records of this boot (`RBNX_BOOT_ID`, `boot_id` in a record).
        #[arg(long)]
        boot: Option<String>,
        /// Print the totals as JSON lines instead of a table.
        #[arg(long)]
        json: bool,
    },
}

pub async fn execute(command: Commands, config: Config) -> Result<()> {
    match command {
        Commands::Login { username, server } => auth::login(&server, username).await,
        Commands::Logout { server } => auth::logout(&server).await,
        Commands::User { action } => user::execute(action).await,
        Commands::Build {
            file,
            path,
            global,
            clean,
            no_update_check,
            no_fill_pkgid,
        } => {
            run_package::execute_build(
                config,
                file,
                path,
                global,
                clean,
                no_update_check,
                no_fill_pkgid,
            )
            .await
        }
        Commands::Start {
            package,
            endpoint,
            config: cfg_file,
            set,
            manifest,
        } => {
            run_package::execute_start(
                &config,
                package.as_deref(),
                endpoint.as_deref(),
                cfg_file.as_deref(),
                &set,
                manifest.as_deref(),
            )
            .await
        }
        Commands::Boot {
            bootstrap_password,
            file,
            log_dir,
            skip_system,
            no_update_check,
            verbose,
        } => {
            deploy::execute(
                config,
                file,
                log_dir,
                skip_system,
                no_update_check,
                verbose,
                bootstrap_password,
            )
            .await
        }
        Commands::WatchBoot {
            state,
            boot_pid,
            boot_start_time_ticks,
            boot_id,
        } => boot_watchdog::execute(state, boot_pid, boot_start_time_ticks, boot_id).await,
        Commands::Update {
            path,
            file,
            yes,
            check,
            json,
        } => update::execute(config, path, file, yes, check, json).await,
        Commands::Shutdown { file } => shutdown::execute(file).await,
        Commands::Clean {
            package,
            file,
            cache,
            sessions,
            llm_metrics,
        } => clean::execute(config, package, file, cache, sessions, llm_metrics).await,
        Commands::Install { github, path } => install::execute(config, github, path).await,
        Commands::List => list::execute(config).await,
        Commands::Info { name } => info::execute(config, &name).await,
        Commands::Validate {
            path,
            file,
            no_fill_pkgid,
        } => match file {
            Some(file) => package_ids::validate(
                &run_package::resolve_local_path_for_filesystem(&file)?,
                config.robonix_source_path.as_deref(),
                no_fill_pkgid,
            ),
            None => validate::execute(path).await,
        },
        Commands::Config {
            set_storage_path,
            show,
        } => config::execute(config, set_storage_path, show).await,
        Commands::Codegen {
            package,
            mcp,
            ros2,
            clean,
            out_dir,
            python,
        } => codegen::execute(config, package, mcp, ros2, clean, out_dir, python).await,
        Commands::Docs { out_dir } => docs::execute(config, out_dir).await,
        Commands::Setup { path } => setup::execute(config, path).await,
        Commands::Path { key } => path::execute(config, key).await,
        Commands::Doctor { json, online } => doctor::execute(&config, json, online),
        Commands::PullImages {
            tag,
            only,
            mirrors,
            namespace,
            force,
        } => pull_images::execute(tag, only, mirrors, namespace, force),
        Commands::Version { json } => version::execute(&config, json),
        Commands::Caps {
            server,
            json,
            verbose,
        } => inspect::providers(&server, json, verbose).await,
        Commands::Contracts {
            server,
            prefix,
            json,
            verbose,
        } => inspect::contracts(&server, prefix.as_deref(), json, verbose).await,
        Commands::Describe {
            server,
            provider,
            json,
        } => inspect::describe(&server, provider.as_deref(), json).await,
        Commands::Tools { server, json } => inspect::tools(&server, json).await,
        Commands::Channels { server } => inspect::channels(&server).await,
        Commands::Inspect { server } => inspect::inspect(&server).await,
        Commands::Chat { server } => chat::execute(&server).await,
        Commands::Init { name, path } => init::execute(&name, path.as_deref()).await,
        Commands::PackageNew {
            name,
            pkg_type,
            path,
        } => package_new::execute(&name, &pkg_type, path.as_deref()).await,
        Commands::Ask {
            prompt,
            server,
            json,
            session,
        } => ask::execute(&server, &prompt, json, session).await,
        Commands::Logs {
            log_dir,
            tag,
            level,
            follow,
            json,
            list_tags,
        } => logs::execute(log_dir, tag, level, follow, json, list_tags).await,
        Commands::LlmUsage { dir, boot, json } => llm_usage::execute(dir, boot.as_deref(), json),
    }
}
