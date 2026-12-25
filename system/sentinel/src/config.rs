// SPDX-License-Identifier: MulanPSL-2.0
//! Settings for the standalone JSON Sentinel.

use anyhow::{Context, Result, ensure};
use clap::Parser;
use robonix_sentinel::{Rule, Sentinel};
use serde::Deserialize;
use std::fs;
use std::io::{ErrorKind, Write};
use std::net::SocketAddr;
use std::path::{Path, PathBuf};

/// Command line overrides for the deployment's system.sentinel block.
#[derive(Parser, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Args {
    /// Atlas address for registration and observations.
    #[arg(long, env = "ROBONIX_ATLAS_ENDPOINT")]
    #[serde(alias = "atlas_endpoint")]
    pub atlas: Option<String>,
    /// Local check and rule-management endpoint.
    #[arg(long, env = "ROBONIX_SENTINEL_LISTEN")]
    pub listen: Option<SocketAddr>,
    /// JSON rules updated by replace_rules.
    #[arg(long, env = "ROBONIX_SENTINEL_RULES")]
    pub rules: Option<PathBuf>,
    /// Initial rules copied only if there is no active file.
    #[arg(long, env = "ROBONIX_SENTINEL_RULES_SEED")]
    pub rules_seed: Option<PathBuf>,
    /// Provider ID registered with Atlas.
    #[arg(long)]
    pub id: Option<String>,
    /// Per-component level applied by Scribe before startup.
    #[arg(skip)]
    pub log: Option<String>,
    /// Component settings passed by rbnx boot.
    #[arg(long)]
    #[serde(skip)]
    pub config_json: Option<String>,
}

/// Effective settings after applying CLI and environment overrides.
pub struct Config {
    /// Where to register and discover capabilities.
    pub atlas: String,
    /// Bound to loopback to keep checks local.
    pub listen: SocketAddr,
    /// Active JSON policy file.
    pub rules: PathBuf,
    /// First-boot policy source.
    pub rules_seed: Option<PathBuf>,
    /// Atlas registration and consumer identity.
    pub id: String,
}

impl Config {
    pub fn resolve(args: Args) -> Result<Self> {
        let manifest: Args = serde_json::from_str(args.config_json.as_deref().unwrap_or("{}"))
            .context("parse system.sentinel")?;
        let listen = args
            .listen
            .or(manifest.listen)
            .unwrap_or(([127, 0, 0, 1], 50062).into());
        ensure!(
            listen.ip() == std::net::Ipv4Addr::LOCALHOST,
            "Sentinel must listen on 127.0.0.1"
        );
        let id = args.id.or(manifest.id).unwrap_or_else(|| "sentinel".into());
        ensure!(!id.trim().is_empty(), "Sentinel ID must be nonempty");
        Ok(Self {
            atlas: args
                .atlas
                .or(manifest.atlas)
                .or_else(|| std::env::var("ROBONIX_ATLAS").ok())
                .unwrap_or_else(|| "127.0.0.1:50051".into()),
            listen,
            rules: args.rules.or(manifest.rules).unwrap_or_else(|| {
                std::env::var_os("ROBONIX_DATA_DIR")
                    .map(PathBuf::from)
                    .unwrap_or_else(|| PathBuf::from("rbnx-boot/data"))
                    .join("sentinel-rules.json")
            }),
            rules_seed: args.rules_seed.or(manifest.rules_seed),
            id,
        })
    }
}

fn read_rules(path: &Path) -> Result<(String, Sentinel)> {
    let raw = fs::read_to_string(path)
        .with_context(|| format!("read Sentinel rules '{}'", path.display()))?;
    let rules = serde_json::from_str::<Vec<Rule>>(&raw)
        .with_context(|| format!("parse Sentinel rules '{}'", path.display()))?;
    let policy = Sentinel::new(rules)
        .with_context(|| format!("validate Sentinel rules '{}'", path.display()))?;
    Ok((raw, policy))
}

pub(crate) fn load_rules(path: &Path, seed: Option<&Path>) -> Result<Sentinel> {
    // A dangling symlink is an existing policy that failed to load.
    match fs::symlink_metadata(path) {
        Ok(_) => return read_rules(path).map(|(_, policy)| policy),
        Err(error) if error.kind() == ErrorKind::NotFound => {}
        Err(error) => {
            return Err(error)
                .with_context(|| format!("inspect Sentinel rules '{}'", path.display()));
        }
    }
    let Some(seed) = seed else {
        return Ok(Sentinel::default());
    };
    let (raw, policy) = read_rules(seed)?;

    if let Some(parent) = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
    {
        fs::create_dir_all(parent)
            .with_context(|| format!("create Sentinel rules directory '{}'", parent.display()))?;
    }
    match fs::File::create_new(path) {
        Ok(mut target) => {
            if let Err(error) = target.write_all(raw.as_bytes()) {
                drop(target);
                let _ = fs::remove_file(path);
                return Err(error)
                    .with_context(|| format!("bootstrap Sentinel rules '{}'", path.display()));
            }
            Ok(policy)
        }
        // Another process published a policy after the initial lookup.
        Err(error) if error.kind() == ErrorKind::AlreadyExists => {
            read_rules(path).map(|(_, policy)| policy)
        }
        Err(error) => {
            Err(error).with_context(|| format!("bootstrap Sentinel rules '{}'", path.display()))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_nonlocal_listener() {
        let args = Args {
            config_json: Some(r#"{"listen":"0.0.0.0:50062"}"#.into()),
            ..Default::default()
        };
        assert!(Config::resolve(args).is_err());
    }

    #[cfg(unix)]
    #[test]
    fn dangling_rules_link_never_starts_an_empty_policy() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("active.json");
        let seed = dir.path().join("seed.json");
        std::os::unix::fs::symlink(dir.path().join("missing.json"), &path).unwrap();
        fs::write(&seed, r#"[{"id":"reject","effect":"deny"}]"#).unwrap();
        for source in [None, Some(seed.as_path())] {
            assert!(load_rules(&path, source).is_err());
        }
    }

    #[test]
    fn versioned_seed_bootstraps_fresh_rules_without_overwriting_changes() {
        let dir = tempfile::tempdir().unwrap();
        let seed = dir.path().join("seed.json");
        let target = dir.path().join("data/rules.json");
        let seed_json =
            r#"[{"id":"demo","effect":"deny","conditions":{"contract":"robonix/demo/*"}}]"#;
        fs::write(&seed, seed_json).unwrap();
        let config = Config::resolve(Args {
            config_json: Some(serde_json::json!({"rules":target, "rules_seed":seed}).to_string()),
            ..Default::default()
        })
        .unwrap();
        assert_eq!(config.rules, target);
        assert!(!target.exists());
        let policy = load_rules(&config.rules, config.rules_seed.as_deref()).unwrap();
        assert_eq!(policy.list_rules()[0].id, "demo");
        assert_eq!(fs::read_to_string(&target).unwrap(), seed_json);

        fs::write(&target, "[]\n").unwrap();
        fs::remove_file(seed).unwrap();
        let policy = load_rules(&config.rules, config.rules_seed.as_deref()).unwrap();
        assert!(policy.list_rules().is_empty());
        assert_eq!(fs::read_to_string(&target).unwrap(), "[]\n");
    }

    #[test]
    fn invalid_seed_does_not_create_active_rules() {
        let dir = tempfile::tempdir().unwrap();
        let seed = dir.path().join("seed.json");
        let target = dir.path().join("rules.json");
        fs::write(&seed, r#"[{"id":"","effect":"deny"}]"#).unwrap();
        let error = load_rules(&target, Some(&seed)).unwrap_err();
        assert!(error.to_string().contains("validate Sentinel rules"));
        assert!(!target.exists());
    }

    #[test]
    fn checked_in_webots_seed_is_nonempty_and_valid() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../robots/pal-tiago/deploy/webots/sentinel-rules.v1.json");
        let (_, policy) = read_rules(&path).unwrap();
        assert!(!policy.list_rules().is_empty());
    }
}
