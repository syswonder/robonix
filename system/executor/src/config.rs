// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//
// Executor config — same three-source resolution as pilot:
//   compiled defaults < YAML at $ROBONIX_CONFIG_PATH < CLI flags / env.

use anyhow::{Context, Result, bail};
use clap::Parser;
use serde::Deserialize;
use std::collections::HashSet;
use std::path::{Path, PathBuf};

pub const DEFAULT_EXECUTOR_PROVIDER_ID: &str = "executor";
pub const EXECUTOR_NAMESPACE: &str = "robonix/system/executor";
pub const DEFAULT_ATLAS_ENDPOINT: &str = "127.0.0.1:50051";
pub const DEFAULT_LISTEN: &str = "127.0.0.1:50061";

/// Resolved startup settings for Executor connections, identity, and verification.
#[derive(Debug, Clone)]
pub struct ExecutorConfig {
    /// Atlas endpoint used for registration and capability discovery.
    pub atlas_endpoint: String,
    /// Socket address on which Executor serves its gRPC capabilities.
    pub listen: String,
    /// Atlas ID for call checks. An omitted ID leaves Sentinel checks off.
    pub sentinel_provider_id: Option<String>,
    /// Executor's registered provider ID, also used as its consumer identity.
    pub id: String,
    /// Whether plan execution and control require a live Keystone session.
    pub require_keystone: bool,
    /// Timing and routing rules for verifying successful capability results.
    pub verification: VerificationConfig,
}

/// Executor-wide verification timing plus capability-specific routes.
#[derive(Debug, Clone, Default, Deserialize, PartialEq)]
pub struct VerificationConfig {
    /// Allow capability execution to continue while matched rules verify.
    #[serde(default)]
    pub overlap: bool,
    /// Rules matching completed calls to the verifier that checks their results.
    #[serde(default)]
    pub rules: Vec<VerificationRule>,
}

/// Route one completed capability call to a verifier provider.
#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct VerificationRule {
    /// Contract ID of the capability calls whose results should be verified.
    pub target_contract_id: String,
    /// Optional provider restriction; omission matches any provider of the contract.
    #[serde(default)]
    pub target_provider_id: Option<String>,
    /// Provider implementing the shared verification contract for matched calls.
    pub verifier_provider_id: String,
    /// Extra JSON object passed to the verifier alongside the original call context.
    #[serde(default = "empty_json_object")]
    pub verifier_args: serde_json::Value,
}

fn empty_json_object() -> serde_json::Value {
    serde_json::json!({})
}

/// CLI and environment inputs used to configure Executor startup and logging.
#[derive(Parser, Debug)]
#[command(
    name = "robonix-executor",
    about = "Robonix Executor — tool-call dispatch runtime"
)]
pub struct Args {
    /// Atlas control-plane endpoint. Also reads `ROBONIX_ATLAS` (the var rbnx /
    /// the Python API / liaison use) as an alias; see `env_atlas`.
    #[arg(long, env = "ROBONIX_ATLAS_ENDPOINT")]
    pub atlas: Option<String>,

    /// Address the SystemExecutor gRPC service binds to.
    #[arg(long, env = "ROBONIX_EXECUTOR_LISTEN")]
    pub listen: Option<String>,

    /// Enable call checks with the specified Sentinel registered in Atlas.
    #[arg(long, env = "ROBONIX_SENTINEL_PROVIDER_ID")]
    pub sentinel_provider_id: Option<String>,

    /// Override executor's id (singleton; rarely needed).
    #[arg(long, env = "ROBONIX_EXECUTOR_PROVIDER_ID")]
    pub id: Option<String>,

    /// Require a live Keystone session for plan execution and plan-control requests.
    #[arg(long, env = "ROBONIX_EXECUTOR_REQUIRE_KEYSTONE")]
    pub require_keystone: Option<bool>,

    /// Optional YAML config file (rbnx writes this; CLI/env still override).
    #[arg(long, env = "ROBONIX_CONFIG_PATH")]
    pub config: Option<PathBuf>,

    /// Log level for this component (`debug`/`info`/`warn`/`error`). Sets the
    /// scribe log-file floor; falls back to `SCRIBE_FILE_LEVEL` / `info`.
    /// Normally arrives inside `--config-json`, not as a standalone flag.
    #[arg(long)]
    pub log: Option<String>,

    /// The component's `system.executor` manifest block, serialized to JSON by
    /// rbnx and passed as one arg (`--config-json '{…}'`). Parsed by the binary
    /// itself — see `robonix_scribe::init_from_config`, which reads the `log`
    /// key from it so the manifest's per-component level reaches the log.
    #[arg(long)]
    pub config_json: Option<String>,
}

/// File and manifest settings used when higher-priority inputs are absent.
#[derive(Default, Deserialize)]
struct FileConfig {
    /// Reject the first stale key, even when a deployment supplies several.
    #[serde(
        default,
        rename = "sentinel_rules",
        alias = "sentinel_rules_seed",
        alias = "sentinel_listen",
        deserialize_with = "reject_sentinel_settings"
    )]
    _sentinel_rules: (),
    /// Omission disables checks. Reject explicit null instead of silently disabling them.
    #[serde(default, deserialize_with = "deserialize_provider_id")]
    sentinel_provider_id: Option<String>,
    /// Atlas connection endpoint supplied by the YAML file.
    #[serde(default)]
    atlas_endpoint: Option<String>,
    /// Executor gRPC bind address supplied by the YAML file.
    #[serde(default)]
    listen: Option<String>,
    /// Executor provider ID supplied by the YAML file.
    #[serde(default)]
    id: Option<String>,
    /// Session requirement used when the manifest omits `require_keystone`.
    #[serde(default)]
    require_keystone: Option<bool>,
    /// Verification settings used when the manifest block does not supply them.
    #[serde(default)]
    verification: Option<VerificationConfig>,
}

fn reject_sentinel_settings<'de, D: serde::Deserializer<'de>>(_: D) -> Result<(), D::Error> {
    Err(serde::de::Error::custom(
        "move sentinel_listen, sentinel_rules and sentinel_rules_seed to system.sentinel as listen, rules and rules_seed",
    ))
}

fn deserialize_provider_id<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<Option<String>, D::Error> {
    String::deserialize(deserializer).map(Some)
}

impl ExecutorConfig {
    /// Resolve connection settings from the existing CLI/env/YAML sources and
    /// verification rules from the manifest block, falling back to YAML.
    pub fn resolve(args: Args) -> Result<Self> {
        let file_cfg: FileConfig = match &args.config {
            Some(path) => load_yaml(path)?,
            None => FileConfig::default(),
        };
        let manifest_cfg: FileConfig = match args.config_json.as_deref() {
            Some(raw) => serde_json::from_str(raw).context("parse Executor --config-json")?,
            None => FileConfig::default(),
        };
        let mut verification = manifest_cfg
            .verification
            .or(file_cfg.verification)
            .unwrap_or_default();
        verification.rules = validate_verification_rules(verification.rules)?;
        let listen = args
            .listen
            .or(file_cfg.listen)
            .unwrap_or_else(|| DEFAULT_LISTEN.to_string());
        let sentinel_provider_id = args
            .sentinel_provider_id
            .or(manifest_cfg.sentinel_provider_id)
            .or(file_cfg.sentinel_provider_id)
            .map(|id| id.trim().to_owned());
        if sentinel_provider_id.as_deref() == Some("") {
            bail!("sentinel_provider_id must be nonempty");
        }
        if sentinel_provider_id.is_none()
            && let Some(key) = ["ROBONIX_SENTINEL_RULES", "ROBONIX_SENTINEL_RULES_SEED"]
                .into_iter()
                .find(|key| std::env::var_os(key).is_some())
        {
            bail!(
                "{key} is set but no Sentinel is selected. Start robonix-sentinel with {key} \
                 and pass --sentinel-provider-id sentinel to Executor, or unset {key} to skip checks."
            );
        }
        let require_keystone = args
            .require_keystone
            .or(manifest_cfg.require_keystone)
            .or(file_cfg.require_keystone)
            .unwrap_or(false);
        Ok(Self {
            atlas_endpoint: args
                .atlas
                .or_else(env_atlas)
                .or(file_cfg.atlas_endpoint)
                .unwrap_or_else(|| DEFAULT_ATLAS_ENDPOINT.to_string()),
            listen,
            sentinel_provider_id,
            id: args
                .id
                .or(file_cfg.id)
                .unwrap_or_else(|| DEFAULT_EXECUTOR_PROVIDER_ID.to_string()),
            require_keystone,
            verification,
        })
    }
}

/// Normalize identifiers and reject ambiguous rules before Executor starts.
fn validate_verification_rules(rules: Vec<VerificationRule>) -> Result<Vec<VerificationRule>> {
    let mut seen = HashSet::new();
    let mut normalized = Vec::with_capacity(rules.len());
    for mut rule in rules {
        rule.target_contract_id = rule.target_contract_id.trim().to_string();
        rule.verifier_provider_id = rule.verifier_provider_id.trim().to_string();
        rule.target_provider_id = rule
            .target_provider_id
            .map(|value| value.trim().to_string())
            .filter(|value| !value.is_empty());
        if rule.target_contract_id.is_empty() {
            bail!("verification target_contract_id must not be empty");
        }
        if rule.verifier_provider_id.is_empty() {
            bail!(
                "verification verifier_provider_id must not be empty for '{}'",
                rule.target_contract_id
            );
        }
        if !rule.verifier_args.is_object() {
            bail!(
                "verification verifier_args must be a JSON object for '{}'",
                rule.target_contract_id
            );
        }
        let key = (
            rule.target_contract_id.clone(),
            rule.target_provider_id.clone(),
        );
        if !seen.insert(key) {
            bail!(
                "duplicate verification rule for contract '{}' and provider '{}'",
                rule.target_contract_id,
                rule.target_provider_id.as_deref().unwrap_or("*")
            );
        }
        normalized.push(rule);
    }
    Ok(normalized)
}

/// Read the `ROBONIX_ATLAS` env var as an atlas-endpoint alias.
///
/// rbnx, the Python API, and liaison all configure the atlas endpoint via
/// `ROBONIX_ATLAS`, while executor/pilot historically only honored
/// `ROBONIX_ATLAS_ENDPOINT` (the clap `env`). Accepting `ROBONIX_ATLAS` here as
/// well means a single env var configures every component. Without it, setting
/// only `ROBONIX_ATLAS` left executor silently falling back to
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
        .with_context(|| format!("read executor config '{}'", path.display()))?;
    serde_yaml::from_str(&raw)
        .with_context(|| format!("parse executor config '{}'", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(config_json: Option<&str>) -> Args {
        Args {
            atlas: None,
            listen: None,
            sentinel_provider_id: None,
            id: None,
            require_keystone: None,
            config: None,
            log: None,
            config_json: config_json.map(str::to_string),
        }
    }

    #[test]
    fn sentinel_checks_require_configuration() {
        assert!(
            ExecutorConfig::resolve(args(None))
                .unwrap()
                .sentinel_provider_id
                .is_none()
        );
        let mut input = args(Some(r#"{"sentinel_provider_id":"external"}"#));
        input.listen = Some("127.0.0.1:65535".into());
        assert_eq!(
            ExecutorConfig::resolve(input)
                .unwrap()
                .sentinel_provider_id
                .as_deref(),
            Some("external")
        );
        assert!(ExecutorConfig::resolve(args(Some(r#"{"sentinel_provider_id":" "}"#))).is_err());
        assert!(ExecutorConfig::resolve(args(Some(r#"{"sentinel_provider_id":null}"#))).is_err());
    }

    #[test]
    fn rejects_unmigrated_policy_settings() {
        for raw in [
            r#"{"sentinel_rules":"rules.json"}"#,
            r#"{"sentinel_listen":"127.0.0.1:0","sentinel_rules":"rules.json"}"#,
        ] {
            let error = ExecutorConfig::resolve(args(Some(raw))).unwrap_err();
            assert!(format!("{error:#}").contains("system.sentinel"));
        }
        let path = std::env::temp_dir().join(format!("executor-{}.yaml", uuid::Uuid::new_v4()));
        std::fs::write(&path, "sentinel_rules_seed: seed.json").unwrap();
        let mut input = args(None);
        input.config = Some(path.clone());
        let error = ExecutorConfig::resolve(input).unwrap_err();
        std::fs::remove_file(path).unwrap();
        assert!(format!("{error:#}").contains("system.sentinel"));
    }

    #[test]
    fn require_keystone_defaults_off_and_reads_manifest() {
        let cfg = ExecutorConfig::resolve(args(None)).expect("default config");
        assert!(!cfg.require_keystone);

        let cfg = ExecutorConfig::resolve(args(Some(r#"{"require_keystone":true}"#)))
            .expect("manifest config");
        assert!(cfg.require_keystone);
    }

    #[test]
    fn parses_manifest_verification_rules() {
        let cfg = ExecutorConfig::resolve(args(Some(
            r#"{
                "verification": {
                    "overlap": true,
                    "rules": [{
                        "target_contract_id": "robonix/service/navigation/navigate",
                        "verifier_provider_id": "scene_verifier",
                        "verifier_args": {"scene_provider_id": "scene"}
                    }]
                }
            }"#,
        )))
        .unwrap();
        assert_eq!(cfg.verification.rules.len(), 1);
        assert!(cfg.verification.overlap);
        assert_eq!(
            cfg.verification.rules[0].verifier_args["scene_provider_id"],
            "scene"
        );
    }

    /// Verification configs that omit overlap retain synchronous behavior.
    #[test]
    fn verification_overlap_defaults_to_false() {
        let cfg = ExecutorConfig::resolve(args(Some(
            r#"{
                "verification": {
                    "rules": [{
                        "target_contract_id": "cap/a",
                        "verifier_provider_id": "verifier"
                    }]
                }
            }"#,
        )))
        .unwrap();

        assert!(!cfg.verification.overlap);
    }

    #[test]
    fn explicit_empty_manifest_rules_disable_defaults() {
        let cfg =
            ExecutorConfig::resolve(args(Some(r#"{"verification": {"rules": []}}"#))).unwrap();
        assert!(cfg.verification.rules.is_empty());
    }

    #[test]
    fn rejects_duplicate_rules_at_the_same_specificity() {
        let error = ExecutorConfig::resolve(args(Some(
            r#"{
                "verification": {"rules": [
                    {"target_contract_id":"cap/a","verifier_provider_id":"v1"},
                    {"target_contract_id":"cap/a","verifier_provider_id":"v2"}
                ]}
            }"#,
        )))
        .unwrap_err();
        assert!(error.to_string().contains("duplicate verification rule"));
    }

    #[test]
    fn rejects_non_object_verifier_args() {
        let error = ExecutorConfig::resolve(args(Some(
            r#"{
                "verification": {"rules": [{
                    "target_contract_id":"cap/a",
                    "verifier_provider_id":"v1",
                    "verifier_args": ["bad"]
                }]}
            }"#,
        )))
        .unwrap_err();
        assert!(error.to_string().contains("must be a JSON object"));
    }
}
