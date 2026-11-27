// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//
// Pilot config: how a launched pilot process figures out where atlas is,
// what address to bind, and how to reach the LLM upstream.
//
// Three sources, from lowest to highest priority:
//   1. compiled defaults (atlas endpoint, listen address, id, …)
//   2. optional YAML at `$ROBONIX_CONFIG_PATH` or `--config <path>`
//      (used by `rbnx boot` to write a slice of `system.pilot` from
//      `robonix_manifest.yaml`)
//   3. CLI flags / per-field env vars
//
// Higher-priority source overrides lower. Manual launch only needs the
// minimum: an atlas endpoint, a VLM upstream URL, and an API key.

use anyhow::{Context, Result, bail};
use clap::Parser;
use robonix_llm_catalog::{
    ModelSpec, Requirements, api_key_for, catalog_from_env, resolve_from_env,
};
use serde::Deserialize;
use std::path::{Path, PathBuf};

pub const DEFAULT_PILOT_PROVIDER_ID: &str = "pilot";
pub const PILOT_NAMESPACE: &str = "robonix/system/pilot";
pub const DEFAULT_ATLAS_ENDPOINT: &str = "127.0.0.1:50051";
pub const DEFAULT_LISTEN: &str = "127.0.0.1:50071";
pub const DEFAULT_VLM_FORMAT: &str = "openai";

/// Fully-resolved settings the pilot binary runs against.
#[derive(Debug, Clone)]
pub struct PilotConfig {
    pub atlas_endpoint: String,
    pub listen: String,
    pub id: String,
    /// Require a valid Keystone session before accepting a task.
    pub require_keystone: bool,
    pub vlm: VlmConfig,
    /// Directory of correction rules (see `corrections.rs`). `None` turns the
    /// feature off and leaves every request exactly as it was.
    pub corrections_dir: Option<PathBuf>,
    /// User-feedback correction learning (see `correction_learning.rs`).
    /// `None` turns the feature off.
    pub learning: Option<LearningConfig>,
}

/// Settings for user-feedback correction learning. Phase 1 drafts disabled
/// candidates only; nothing is auto-enabled.
#[derive(Debug, Clone)]
pub struct LearningConfig {
    /// Root directory for episodes, candidates and the audit log, e.g.
    /// `<deploy>/rbnx-boot/correction-learning/`.
    pub root_dir: PathBuf,
    /// Optional OpenAI-compatible endpoint for correction learning.
    pub reflection_upstream: Option<String>,
    /// Optional API key for the correction-learning endpoint.
    pub reflection_api_key: Option<String>,
    /// Model for the reflection call; `None` reuses the planning model.
    pub reflection_model: Option<String>,
}

/// Connection settings used by Pilot's model client.
#[derive(Debug, Clone)]
pub struct VlmConfig {
    pub upstream: String,
    pub api_key: String,
    pub model: String,
    /// Optional OpenAI-compatible reasoning effort sent with each request.
    pub reasoning_effort: Option<String>,
    /// Selected catalog id; `None` means an explicit endpoint was configured.
    pub catalog_id: Option<String>,
    /// Context limit declared by the deployment. This wins over provider
    /// metadata and the built-in registry because a proxy may expose a logical
    /// model name while routing to a smaller physical context window.
    pub context_window_tokens: Option<usize>,
    /// Wire dialect. Currently only "openai" is implemented; checked at
    /// `resolve` time, kept on the struct for diagnostics / future routing.
    #[allow(dead_code)]
    pub api_format: String,
}

impl VlmConfig {
    /// The upstream URL without credentials or a query, safe to log.
    pub fn endpoint_for_log(&self) -> String {
        let url = self.upstream.split(['?', '#']).next().unwrap_or("");
        let Some((scheme, rest)) = url.split_once("://") else {
            return url.to_string();
        };
        let (authority, path) = rest.split_once('/').map_or((rest, ""), |(a, p)| (a, p));
        let host = authority
            .rsplit_once('@')
            .map_or(authority, |(_, host)| host);
        if path.is_empty() {
            format!("{scheme}://{host}")
        } else {
            format!("{scheme}://{host}/{path}")
        }
    }
}

/// CLI surface; every field is optional so config-file mode stays usable
/// without spelling out flags. clap also reads the listed env vars.
#[derive(Parser, Debug)]
#[command(name = "robonix-pilot", about = "Robonix Pilot — VLM planner")]
pub struct Args {
    /// Atlas control-plane endpoint. Also reads `ROBONIX_ATLAS` (the var rbnx /
    /// the Python API / liaison use) as an alias; see `env_atlas`.
    #[arg(long, env = "ROBONIX_ATLAS_ENDPOINT")]
    pub atlas: Option<String>,

    /// Address pilot's SystemPilot gRPC binds to.
    #[arg(long, env = "ROBONIX_PILOT_LISTEN")]
    pub listen: Option<String>,

    /// Override pilot's id (singleton, rarely needed).
    #[arg(long, env = "ROBONIX_PILOT_PROVIDER_ID")]
    pub id: Option<String>,

    /// Require a live Keystone session for every submitted task.
    #[arg(long, env = "ROBONIX_PILOT_REQUIRE_KEYSTONE")]
    pub require_keystone: Option<bool>,

    /// LLM API base URL (e.g. <https://api.openai.com/v1>).
    #[arg(long, env = "ROBONIX_VLM_UPSTREAM")]
    pub vlm_upstream: Option<String>,

    /// LLM API key.
    #[arg(long, env = "ROBONIX_VLM_API_KEY")]
    pub vlm_api_key: Option<String>,

    /// LLM model identifier.
    #[arg(long, env = "ROBONIX_VLM_MODEL")]
    pub vlm_model: Option<String>,

    /// Model reasoning effort (low, medium, high, etc.), when supported.
    #[arg(long, env = "ROBONIX_VLM_REASONING_EFFORT")]
    pub vlm_reasoning_effort: Option<String>,

    /// Deployment-specific total context window. Required when Pilot cannot
    /// obtain a capacity from provider metadata.
    #[arg(long, env = "ROBONIX_VLM_CONTEXT_WINDOW_TOKENS")]
    pub vlm_context_window_tokens: Option<usize>,

    /// LLM API dialect ("openai" only for now).
    #[arg(long, env = "ROBONIX_VLM_FORMAT")]
    pub vlm_format: Option<String>,

    /// Directory of correction rules. Each `*.yaml` is one rule; a matching
    /// rule adds a hint to the next planning request. Unset = feature off.
    #[arg(long, env = "ROBONIX_PILOT_CORRECTIONS_DIR")]
    pub corrections_dir: Option<PathBuf>,

    /// Turn on user-feedback correction learning: when the user explicitly
    /// says an execution was wrong, Pilot drafts a disabled correction-rule
    /// candidate. Off by default; drafts are never auto-enabled.
    #[arg(long, env = "ROBONIX_PILOT_CORRECTION_LEARNING")]
    pub correction_learning: bool,

    /// Root directory for correction learning (episodes, candidates,
    /// audit.jsonl). Required when correction learning is on; must be
    /// separate from the corrections dir.
    #[arg(long, env = "ROBONIX_PILOT_CORRECTION_LEARNING_DIR")]
    pub correction_learning_dir: Option<PathBuf>,

    /// OpenAI-compatible endpoint for correction learning; defaults to the planning endpoint.
    #[arg(long, env = "ROBONIX_PILOT_CORRECTION_LEARNING_UPSTREAM")]
    pub correction_learning_upstream: Option<String>,

    /// API key for correction learning; required when its endpoint differs from the planning endpoint.
    #[arg(
        long,
        env = "ROBONIX_PILOT_CORRECTION_LEARNING_API_KEY",
        hide_env_values = true
    )]
    pub correction_learning_api_key: Option<String>,

    /// Model used for the reflection call; defaults to the planning model.
    #[arg(long, env = "ROBONIX_PILOT_CORRECTION_LEARNING_MODEL")]
    pub correction_learning_model: Option<String>,

    /// YAML config file (rbnx writes this; CLI/env still override individual fields).
    #[arg(long, env = "ROBONIX_CONFIG_PATH")]
    pub config: Option<PathBuf>,

    /// Log level for this component (`debug`/`info`/`warn`/`error`). Sets the
    /// scribe log-file floor; falls back to `SCRIBE_FILE_LEVEL` / `info`.
    /// Normally arrives inside `--config-json`, not as a standalone flag.
    #[arg(long)]
    pub log: Option<String>,

    /// The component's `system.pilot` manifest block, serialized to JSON by
    /// rbnx and passed as one arg (`--config-json '{…}'`). Parsed by the
    /// binary itself — see `robonix_scribe::init_from_config`, which reads the
    /// `log` key from it so the manifest's per-component level reaches the log.
    #[arg(long)]
    pub config_json: Option<String>,
}

/// Optional YAML schema. Field names match `PilotConfig` (flat) so a
/// hand-written file looks like the manifest's `system.pilot` block.
#[derive(Default, Deserialize)]
struct FileConfig {
    #[serde(default)]
    atlas_endpoint: Option<String>,
    #[serde(default)]
    listen: Option<String>,
    #[serde(default)]
    id: Option<String>,
    /// Session requirement used when higher-priority settings omit it.
    #[serde(default)]
    require_keystone: Option<bool>,
    #[serde(default)]
    vlm: Option<FileVlmConfig>,
    #[serde(default)]
    corrections_dir: Option<PathBuf>,
    #[serde(default)]
    correction_learning: Option<bool>,
    #[serde(default)]
    correction_learning_dir: Option<PathBuf>,
    #[serde(default)]
    correction_learning_upstream: Option<String>,
    #[serde(default)]
    correction_learning_api_key: Option<String>,
    #[serde(default)]
    correction_learning_model: Option<String>,
}

/// Pilot settings decoded from the `system.pilot` manifest block.
#[derive(Default, Deserialize)]
struct ManifestConfig {
    /// Whether Pilot requires Keystone for direct task submissions.
    #[serde(default)]
    require_keystone: Option<bool>,
}

#[derive(Default, Deserialize)]
struct FileVlmConfig {
    #[serde(default)]
    upstream: Option<String>,
    #[serde(default)]
    api_key: Option<String>,
    #[serde(default)]
    model: Option<String>,
    /// Optional API reasoning effort supplied by the configuration file.
    #[serde(default)]
    reasoning_effort: Option<String>,
    #[serde(default)]
    api_format: Option<String>,
    #[serde(default)]
    context_window_tokens: Option<usize>,
}

impl PilotConfig {
    /// Build the resolved config from CLI args (which already pulled env
    /// vars). Reads optional YAML; CLI/env still override file fields.
    pub fn resolve(args: Args) -> Result<Self> {
        let file_cfg: FileConfig = match &args.config {
            Some(path) => load_yaml(path)?,
            None => FileConfig::default(),
        };
        let manifest_cfg: ManifestConfig = match args.config_json.as_deref() {
            Some(raw) => serde_json::from_str(raw).context("parse Pilot --config-json")?,
            None => ManifestConfig::default(),
        };
        let file_vlm = file_cfg.vlm.unwrap_or_default();

        let atlas_endpoint = args
            .atlas
            .or_else(env_atlas)
            .or(file_cfg.atlas_endpoint)
            .unwrap_or_else(|| DEFAULT_ATLAS_ENDPOINT.to_string());
        let listen = args
            .listen
            .or(file_cfg.listen)
            .unwrap_or_else(|| DEFAULT_LISTEN.to_string());
        let id = args
            .id
            .or(file_cfg.id)
            .unwrap_or_else(|| DEFAULT_PILOT_PROVIDER_ID.to_string());
        let api_format = args
            .vlm_format
            .or(file_vlm.api_format)
            .unwrap_or_else(|| DEFAULT_VLM_FORMAT.to_string());
        if api_format != "openai" {
            bail!("vlm api_format='{api_format}' not supported (only 'openai')");
        }

        let explicit_upstream = args
            .vlm_upstream
            .or(file_vlm.upstream)
            .filter(|value| !value.trim().is_empty());
        let explicit_model = args
            .vlm_model
            .or(file_vlm.model)
            .filter(|value| !value.trim().is_empty());
        let explicit_key = args
            .vlm_api_key
            .or(file_vlm.api_key)
            .filter(|value| !value.trim().is_empty());
        let corrections_dir = args
            .corrections_dir
            .or(file_cfg.corrections_dir)
            .filter(|dir| !dir.as_os_str().is_empty());
        let learning = if args.correction_learning || file_cfg.correction_learning.unwrap_or(false)
        {
            let root_dir = args
                .correction_learning_dir
                .or(file_cfg.correction_learning_dir)
                .filter(|dir| !dir.as_os_str().is_empty())
                .ok_or_else(|| {
                    missing_field(
                        "correction_learning_dir",
                        "ROBONIX_PILOT_CORRECTION_LEARNING_DIR",
                        "--correction-learning-dir",
                    )
                })?;
            if corrections_dir
                .as_ref()
                .is_some_and(|active| *active == root_dir)
            {
                bail!(
                    "correction_learning_dir must be separate from corrections_dir: \
                       candidates are never loaded, and a shared directory blurs the two"
                );
            }
            let reflection_upstream = args
                .correction_learning_upstream
                .filter(|value| !value.trim().is_empty())
                .or(file_cfg
                    .correction_learning_upstream
                    .filter(|value| !value.trim().is_empty()));
            let reflection_api_key = args
                .correction_learning_api_key
                .filter(|value| !value.trim().is_empty())
                .or(file_cfg
                    .correction_learning_api_key
                    .filter(|value| !value.trim().is_empty()));
            Some(LearningConfig {
                root_dir,
                reflection_upstream,
                reflection_api_key,
                reflection_model: args
                    .correction_learning_model
                    .filter(|model| !model.trim().is_empty())
                    .or(file_cfg
                        .correction_learning_model
                        .filter(|model| !model.trim().is_empty())),
            })
        } else {
            None
        };
        let explicit_context = args
            .vlm_context_window_tokens
            .or(file_vlm.context_window_tokens)
            .filter(|tokens| *tokens > 0);
        let reasoning_effort = args
            .vlm_reasoning_effort
            .or(file_vlm.reasoning_effort)
            .filter(|s| !s.trim().is_empty());

        let vlm = if let Some(upstream) = explicit_upstream {
            // A complete vlm block is explicit deployment config: use it as-is
            // and never let a user-level catalog override it.
            let model = explicit_model
                .ok_or_else(|| missing_field("vlm.model", "ROBONIX_VLM_MODEL", "--vlm-model"))?;
            let api_key = explicit_key.ok_or_else(|| {
                missing_field("vlm.api_key", "ROBONIX_VLM_API_KEY", "--vlm-api-key")
            })?;
            VlmConfig {
                upstream,
                api_key,
                model,
                reasoning_effort,
                catalog_id: None,
                context_window_tokens: explicit_context,
                api_format,
            }
        } else {
            // A model name without an upstream selects a catalog entry: the
            // caller picks the model, the catalog supplies endpoint and key.
            // With neither, resolve by requirements.
            let target = match explicit_model {
                Some(model_id) => {
                    let catalog = catalog_from_env()?.ok_or_else(|| {
                        anyhow::anyhow!(
                            "vlm.model {model_id:?} names a catalog id, but ROBONIX_LLM_CATALOG is unset"
                        )
                    })?;
                    catalog
                        .model(&model_id)
                        .with_context(|| format!("vlm.model {model_id:?} is not a catalog id"))?
                        .clone()
                }
                None => {
                    // Pilot handles schema refusal at request time, so it does
                    // not require the json_schema feature here.
                    let requirements = Requirements::from_env("vision,tools,stream");
                    resolve_from_env(&requirements)?.ok_or_else(|| {
                        missing_field("vlm.upstream", "ROBONIX_VLM_UPSTREAM", "--vlm-upstream")
                    })?
                }
            };
            vlm_from_catalog(
                &target,
                explicit_key,
                explicit_context,
                reasoning_effort,
                api_format,
            )?
        };
        if let Some(learning) = &learning
            && learning
                .reflection_upstream
                .as_ref()
                .is_some_and(|value| value.trim_end_matches('/') != vlm.upstream.trim_end_matches('/'))
            && learning.reflection_api_key.is_none()
        {
            bail!(
                "correction_learning_api_key is required when correction_learning_upstream differs from vlm.upstream"
            );
        }
        Ok(Self {
            atlas_endpoint,
            listen,
            id,
            require_keystone: args
                .require_keystone
                .or(manifest_cfg.require_keystone)
                .or(file_cfg.require_keystone)
                .unwrap_or(false),
            vlm,
            corrections_dir,
            learning,
        })
    }
}

/// Build Pilot's VLM config from a catalog entry. The explicit key, when
/// present, wins over the catalog's `api_key_env`; a keyless entry needs none.
fn vlm_from_catalog(
    target: &ModelSpec,
    explicit_key: Option<String>,
    context_override: Option<usize>,
    reasoning_effort: Option<String>,
    api_format: String,
) -> Result<VlmConfig> {
    if target.protocol != "openai-chat" {
        bail!(
            "catalog target {} uses protocol {}; pilot only speaks openai-chat",
            target.id,
            target.protocol
        );
    }
    let api_key = explicit_key.unwrap_or_else(|| api_key_for(target));
    if target.api_key_env.is_some() && api_key.is_empty() {
        bail!(
            "missing {} for catalog target {}",
            target.api_key_env.as_deref().unwrap_or(""),
            target.id
        );
    }
    let context_window_tokens = context_override.or(target.context.map(|tokens| tokens as usize));
    Ok(VlmConfig {
        upstream: target.base_url.clone(),
        api_key,
        model: target.model.clone(),
        reasoning_effort,
        catalog_id: Some(target.id.clone()),
        context_window_tokens,
        api_format,
    })
}

/// Read the `ROBONIX_ATLAS` env var as an atlas-endpoint alias.
///
/// rbnx, the Python API, and liaison all configure the atlas endpoint via
/// `ROBONIX_ATLAS`, while executor/pilot historically only honored
/// `ROBONIX_ATLAS_ENDPOINT` (the clap `env`). Accepting `ROBONIX_ATLAS` here as
/// well means a single env var configures every component. Without it, setting
/// only `ROBONIX_ATLAS` left pilot silently falling back to
/// `DEFAULT_ATLAS_ENDPOINT` (127.0.0.1:50051) — it would then dial the wrong
/// atlas and log 127.0.0.1 even after the operator "changed" the endpoint.
/// Empty values are ignored so an exported-but-blank var doesn't shadow later
/// sources.
fn env_atlas() -> Option<String> {
    std::env::var("ROBONIX_ATLAS")
        .ok()
        .filter(|v| !v.is_empty())
}

fn load_yaml(path: &Path) -> Result<FileConfig> {
    let raw = std::fs::read_to_string(path)
        .with_context(|| format!("read pilot config '{}'", path.display()))?;
    serde_yaml::from_str(&raw).with_context(|| format!("parse pilot config '{}'", path.display()))
}

fn missing_field(yaml_path: &str, env_var: &str, flag: &str) -> anyhow::Error {
    anyhow::anyhow!(
        "missing required field '{yaml_path}': set it in --config YAML, env {env_var}, or pass {flag}"
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Mutex, MutexGuard};

    static ENV_LOCK: Mutex<()> = Mutex::new(());

    struct EnvGuard {
        _lock: MutexGuard<'static, ()>,
        path: Option<PathBuf>,
    }

    impl Drop for EnvGuard {
        fn drop(&mut self) {
            unsafe {
                for name in ["ROBONIX_LLM_CATALOG", "CAT_KEY", "ROBONIX_LLM_FEATURES"] {
                    std::env::remove_var(name);
                }
            }
            if let Some(path) = &self.path {
                let _ = std::fs::remove_file(path);
            }
        }
    }

    fn catalog_env(name: &str, body: &str) -> EnvGuard {
        let lock = ENV_LOCK.lock().expect("env lock");
        let path = std::env::temp_dir().join(format!(
            "robonix-pilot-config-{}-{name}.json",
            std::process::id()
        ));
        std::fs::write(&path, body).expect("write catalog");
        unsafe {
            std::env::set_var("ROBONIX_LLM_CATALOG", &path);
            std::env::set_var("CAT_KEY", "secret");
            std::env::remove_var("ROBONIX_LLM_FEATURES");
        }
        EnvGuard {
            _lock: lock,
            path: Some(path),
        }
    }

    fn base_args() -> Args {
        Args {
            atlas: Some("127.0.0.1:1".into()),
            listen: Some("127.0.0.1:0".into()),
            id: Some("pilot".into()),
            require_keystone: None,
            vlm_upstream: None,
            vlm_api_key: None,
            vlm_model: None,
            vlm_reasoning_effort: None,
            vlm_context_window_tokens: None,
            vlm_format: Some("openai".into()),
            corrections_dir: None,
            correction_learning: false,
            correction_learning_dir: None,
            correction_learning_upstream: None,
            correction_learning_api_key: None,
            correction_learning_model: None,
            config: None,
            log: None,
            config_json: None,
        }
    }

    fn catalog_body(features: &str, key_env: Option<&str>) -> String {
        let key = key_env
            .map(|name| format!(r#""api_key_env": "{name}","#))
            .unwrap_or_default();
        format!(
            r#"{{"models":[{{"id":"catalog/model","provider":"test",
            "base_url":"http://catalog.example/v1","model":"catalog-model",
            {key}"features":{{{features}}},"context":8192}}]}}"#
        )
    }

    #[test]
    fn explicit_vlm_block_does_not_consult_the_catalog() {
        let _env = catalog_env(
            "explicit",
            r#"{"models":[{"id":"text/model","provider":"test",
            "base_url":"http://text.example/v1","model":"text",
            "features":{"tools":true}}]}"#,
        );
        let mut args = base_args();
        args.vlm_upstream = Some("http://explicit.example/v1".into());
        args.vlm_api_key = Some("explicit-key".into());
        args.vlm_model = Some("explicit-model".into());
        args.vlm_context_window_tokens = Some(4096);
        let config = PilotConfig::resolve(args).expect("explicit config");
        assert_eq!(config.vlm.upstream, "http://explicit.example/v1");
        assert_eq!(config.vlm.api_key, "explicit-key");
        assert_eq!(config.vlm.model, "explicit-model");
        assert_eq!(config.vlm.context_window_tokens, Some(4096));
    }

    #[test]
    fn model_id_selects_a_catalog_entry() {
        let _env = catalog_env(
            "model-id",
            &catalog_body(
                r#""vision":true,"tools":true,"stream":true"#,
                Some("CAT_KEY"),
            ),
        );
        let mut args = base_args();
        args.vlm_model = Some("catalog/model".into());
        let config = PilotConfig::resolve(args).expect("catalog id");
        assert_eq!(config.vlm.upstream, "http://catalog.example/v1");
        assert_eq!(config.vlm.api_key, "secret");
        assert_eq!(config.vlm.model, "catalog-model");
        assert_eq!(config.vlm.context_window_tokens, Some(8192));
    }

    #[test]
    fn no_vlm_block_resolves_by_requirements() {
        let _env = catalog_env(
            "default",
            &catalog_body(
                r#""vision":true,"tools":true,"stream":true"#,
                Some("CAT_KEY"),
            ),
        );
        let config = PilotConfig::resolve(base_args()).expect("catalog default");
        assert_eq!(config.vlm.model, "catalog-model");
    }

    #[test]
    fn partial_explicit_block_is_an_error() {
        let _env = catalog_env(
            "partial",
            &catalog_body(
                r#""vision":true,"tools":true,"stream":true"#,
                Some("CAT_KEY"),
            ),
        );
        let mut args = base_args();
        args.vlm_upstream = Some("http://explicit.example/v1".into());
        let error = PilotConfig::resolve(args).expect_err("partial vlm");
        assert!(format!("{error:#}").contains("vlm.model"), "{error:#}");
    }

    #[test]
    fn unknown_catalog_id_is_an_error() {
        let _env = catalog_env(
            "unknown",
            &catalog_body(
                r#""vision":true,"tools":true,"stream":true"#,
                Some("CAT_KEY"),
            ),
        );
        let mut args = base_args();
        args.vlm_model = Some("missing/model".into());
        let error = PilotConfig::resolve(args).expect_err("unknown catalog id");
        assert!(
            format!("{error:#}").contains("not a catalog id"),
            "{error:#}"
        );
    }

    #[test]
    fn keyless_catalog_entry_needs_no_key() {
        let _env = catalog_env(
            "keyless",
            &catalog_body(r#""vision":true,"tools":true,"stream":true"#, None),
        );
        let mut args = base_args();
        args.vlm_model = Some("catalog/model".into());
        let config = PilotConfig::resolve(args).expect("keyless catalog");
        assert_eq!(config.vlm.api_key, "");
    }

    #[test]
    fn explicit_key_wins_over_catalog_key() {
        let _env = catalog_env(
            "explicit-key",
            &catalog_body(
                r#""vision":true,"tools":true,"stream":true"#,
                Some("CAT_KEY"),
            ),
        );
        let mut args = base_args();
        args.vlm_model = Some("catalog/model".into());
        args.vlm_api_key = Some("explicit-key".into());
        let config = PilotConfig::resolve(args).expect("explicit key");
        assert_eq!(config.vlm.api_key, "explicit-key");
    }

    fn keystone_args() -> Args {
        Args {
            vlm_upstream: Some("https://example.invalid/v1".into()),
            vlm_api_key: Some("test-key".into()),
            vlm_model: Some("test-model".into()),
            ..base_args()
        }
    }

    #[test]
    fn require_keystone_defaults_off_and_reads_manifest() {
        let cfg = PilotConfig::resolve(keystone_args()).expect("default config");
        assert!(!cfg.require_keystone);

        let mut args = keystone_args();
        args.config_json = Some(r#"{"require_keystone":true}"#.into());
        let cfg = PilotConfig::resolve(args).expect("manifest config");
        assert!(cfg.require_keystone);
    }

    #[test]
    fn require_keystone_cli_wins_over_manifest() {
        let mut args = keystone_args();
        args.require_keystone = Some(false);
        args.config_json = Some(r#"{"require_keystone":true}"#.into());
        let cfg = PilotConfig::resolve(args).expect("overridden config");
        assert!(!cfg.require_keystone);
    }

    fn learning_base_args() -> Args {
        let mut args = Args::parse_from([
            "robonix-pilot",
            "--vlm-upstream",
            "https://planner.example/v1",
            "--vlm-api-key",
            "planner-test",
            "--vlm-model",
            "planner",
            "--correction-learning",
            "--correction-learning-dir",
            "drafts",
        ]);
        args.correction_learning_upstream = None;
        args.correction_learning_api_key = None;
        args.correction_learning_model = None;
        args.config = None;
        args
    }

    #[test]
    fn correction_model_overrides_are_independent_and_require_key_for_a_new_endpoint() {
        let default = PilotConfig::resolve(learning_base_args()).unwrap();
        let learning = default.learning.unwrap();
        assert!(learning.reflection_upstream.is_none());
        assert!(learning.reflection_api_key.is_none());
        assert!(learning.reflection_model.is_none());

        let mut args = learning_base_args();
        args.correction_learning_upstream = Some("https://review.example/v1".into());
        args.correction_learning_model = Some("reviewer".into());
        assert!(
            PilotConfig::resolve(args)
                .unwrap_err()
                .to_string()
                .contains("correction_learning_api_key")
        );

        let mut args = learning_base_args();
        args.correction_learning_upstream = Some("https://review.example/v1".into());
        args.correction_learning_api_key = Some("review-test".into());
        args.correction_learning_model = Some("reviewer".into());
        let config = PilotConfig::resolve(args).unwrap();
        assert_eq!(config.vlm.model, "planner");
        let learning = config.learning.unwrap();
        assert_eq!(
            learning.reflection_upstream.as_deref(),
            Some("https://review.example/v1")
        );
        assert_eq!(learning.reflection_api_key.as_deref(), Some("review-test"));
        assert_eq!(learning.reflection_model.as_deref(), Some("reviewer"));

        let mut args = learning_base_args();
        args.correction_learning_upstream = Some("https://planner.example/v1/".into());
        assert!(PilotConfig::resolve(args).is_ok());
    }

    #[test]
    fn correction_model_can_be_configured_in_a_yaml_file() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("pilot.yaml");
        std::fs::write(&path, "correction_learning_upstream: https://review.example/v1\ncorrection_learning_api_key: review-test\ncorrection_learning_model: reviewer\n").unwrap();
        let mut args = learning_base_args();
        args.config = Some(path);
        args.correction_learning_model = Some(String::new());
        let learning = PilotConfig::resolve(args).unwrap().learning.unwrap();
        assert_eq!(
            learning.reflection_upstream.as_deref(),
            Some("https://review.example/v1")
        );
        assert_eq!(learning.reflection_api_key.as_deref(), Some("review-test"));
        assert_eq!(learning.reflection_model.as_deref(), Some("reviewer"));
    }
}
