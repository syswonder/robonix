// SPDX-License-Identifier: MulanPSL-2.0
// `rbnx boot` — bring up the whole robonix stack from a top-level
// `robonix_manifest.yaml`. (`rbnx boot` is a back-compat alias.)
//
// Conventions:
//   - `system:` Rust binaries (atlas / pilot / executor) are launched with
//     CLI arguments translated from the manifest block (`--listen`,
//     `--log`, `--vlm-*`, …). No env-var translation, no YAML config files.
//   - Package entries (`primitive` / `service`) are launched serially:
//     spawn → wait for the package to register a provider with a `*/driver`
//     capability on atlas → call Driver(CMD_INIT, config_json) → wait for
//     `ok=true`. Only after every primitive's driver returns ok do we move
//     on to `service:` (which can depend on primitive data being ready).
//     The package's `config:` block is JSON-encoded and delivered ONLY via
//     Driver(CMD_INIT)'s config_json field. Omitting Driver is the canonical
//     way to select the shared lifecycle service. An exact legacy manifest may
//     use a current shared runtime Driver while it is migrated. A provider
//     without exactly one lifecycle Driver fails startup.
//     The provider process never sees a config file or env var.
//   - `skill:` entries are spawned identically to `service:` — they
//     need a long-lived process for their MCP tools to be registered
//     on atlas. The semantic difference (skill = atomic intent
//     invokable by pilot, service = always-on capability) lives in
//     the contract namespace (`robonix/skill/*` vs `robonix/service/*`),
//     not in the lifecycle. The earlier "skill is registered but not
//     spawned" model lied about what was actually running and forced
//     manifest authors to put skills like explore in `service:` as a
//     workaround.
//
// Out of scope: crash-restart, health checks beyond Driver(INIT).

use anyhow::{Context, Result};
use clap::Parser;
use robonix_atlas::client::AtlasClient;
use robonix_atlas::pb as atlas_pb;
use robonix_cli::launch::{
    CapabilityTransportCheck, PackageRuntimeRecord, ProviderRegistrationSnapshot,
    RegistrationOutcome, driver_register_timeout, resolve_runtime_driver_contract,
    snapshot_provider_ids, terminate_process_group,
};
use robonix_cli::manifest::KEYSTONE_BOOTSTRAP_PASSWORD_ENV;
use robonix_cli::output;
use robonix_llm_catalog::ModelCatalog;
use robonix_pilot::config::{Args as PilotArgs, PilotConfig, VlmConfig};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::collections::{HashMap, HashSet};
use std::os::fd::RawFd;
use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::time::{Duration, Instant};
use tokio::io::AsyncBufReadExt;
use tokio::process::{Child, Command};
use tokio::signal::unix::{SignalKind, signal};
use tonic::transport::Endpoint;
use uuid::Uuid;

use robonix_scribe as scribe;

use crate::pb::lifecycle::{DriverRequest, LifecycleDriver};

use super::teardown;

// Driver.srv command discriminators (mirrors lifecycle/srv/Driver.srv).
const CMD_INIT: u32 = 0;
const CMD_ACTIVATE: u32 = 1;
#[allow(dead_code)]
const CMD_DEACTIVATE: u32 = 2;
#[allow(dead_code)]
const CMD_SHUTDOWN: u32 = 3;
// Default Driver(CMD_INIT) deadline. Webots CI can override this with
// ROBONIX_DRIVER_INIT_TIMEOUT_S for real stacks whose lifecycle bringup may
// exceed 90s on a cold self-hosted runner.
const DEFAULT_DRIVER_INIT_TIMEOUT: Duration = Duration::from_secs(90);
const DEPLOY_CONSUMER_ID: &str = "rbnx-cli/deploy";
const DEFAULT_EXECUTOR_LISTEN: &str = "127.0.0.1:50061";

pub(super) use robonix_cli::manifest::is_builtin_system;

fn driver_init_timeout() -> Duration {
    std::env::var("ROBONIX_DRIVER_INIT_TIMEOUT_S")
        .ok()
        .and_then(|s| s.parse::<u64>().ok())
        .filter(|secs| *secs > 0)
        .map(Duration::from_secs)
        .unwrap_or(DEFAULT_DRIVER_INIT_TIMEOUT)
}

// ── Deploy manifest schema (subset used by this orchestrator) ───────────

#[derive(Debug, Clone, Deserialize, Default)]
struct DeployManifest {
    #[serde(default)]
    name: String,
    /// Optional path to the model catalog for this deployment. Overrides the
    /// user-level `~/.robonix/models.yaml`; `ROBONIX_LLM_CATALOG` overrides
    /// both.
    #[serde(default)]
    model_catalog: Option<String>,
    #[serde(default)]
    system: HashMap<String, serde_yaml::Value>,
    #[serde(default)]
    primitive: Vec<PackageEntry>,
    #[serde(default)]
    service: Vec<PackageEntry>,
    #[serde(default)]
    skill: Vec<PackageEntry>,
}

#[derive(Debug, Clone, Deserialize)]
struct PackageEntry {
    /// Package identifier for logs (falls back to the directory basename).
    #[serde(default)]
    name: String,
    /// Local filesystem path (relative to the manifest dir). Mutually
    /// exclusive with `url`.
    #[serde(default)]
    path: Option<String>,
    /// Git URL for remote packages (e.g. the standalone mapping or nav
    /// repos too big to ship inside `examples/`). `rbnx boot` clones
    /// into `<manifest-dir>/rbnx-boot/cache/<name>/` on first run and
    /// reuses that checkout on subsequent runs. Mutually exclusive with
    /// `path`.
    #[serde(default)]
    url: Option<String>,
    /// Git branch / tag / commit to check out. Defaults to the default
    /// branch at clone time. Ignored when `path` is used.
    #[serde(default)]
    branch: Option<String>,
    /// Opaque config block; serialised to JSON and delivered through
    /// Driver(CMD_INIT). Startup fails if the provider does not declare its
    /// selected shared or exact compatible legacy lifecycle Driver.
    #[serde(default)]
    config: serde_yaml::Value,
    /// Optional package-manifest filename override. A package may ship
    /// per-deployment-target manifests (e.g. `package_manifest.yaml` for
    /// x86+docker, `package_manifest.jetson-native.yaml`,
    /// `package_manifest.jetson-docker.yaml`), each with its own build/start.
    /// This selects which one `rbnx build`/`boot` uses for THIS deployment;
    /// the package-manifest schema itself is unchanged. Defaults to
    /// `package_manifest.yaml`.
    #[serde(default)]
    manifest: Option<String>,
}

impl PackageEntry {
    fn instance_name(&self, root: &Path) -> String {
        if self.name.is_empty() {
            root.file_name()
                .and_then(|name| name.to_str())
                .unwrap_or("package")
                .to_string()
        } else {
            self.name.clone()
        }
    }
}

fn system_package_entry(
    root: &Path,
    name: &str,
    config: &serde_yaml::Value,
) -> Result<PackageEntry> {
    let (manifest, config) = robonix_cli::manifest::split_system_package_config(config)
        .with_context(|| format!("parse system/{name} package selector"))?;
    Ok(PackageEntry {
        name: name.to_string(),
        path: Some(
            root.join("system")
                .join(name)
                .to_string_lossy()
                .into_owned(),
        ),
        url: None,
        branch: None,
        config,
        manifest,
    })
}

/// Compute a `PackageEntry`'s expected on-disk path. PURE — no I/O,
/// no logging, no cloning. `path:` entries land at `manifest_dir/path`;
/// `url:` entries land at `cache_root/<name>` (whether or not it's
/// been cloned yet). Use `entry_path_exists_on_disk` to check
/// presence; use the public `cmd::fetch::clone_remote_packages`
/// (called from `rbnx build`) to actually populate the cache.
/// Cache directory name for a url-remote package: the git REPO name (last path
/// segment of the url, minus `.git`), NOT the per-instance provider id.
///
/// A single repo can back several providers/instances in one manifest (each
/// with its own `name`/provider_id); they must share ONE clone. Keying the
/// cache dir by `name` would clone the same repo once per instance — and the
/// directory wouldn't reflect what was actually cloned. Key it by the repo.
///
/// Compatibility forwarding entry for sibling commands. The implementation
/// lives in `robonix_cli::manifest` so Soma and rbnx use one rule.
pub(crate) fn repo_dir_name(url: &str) -> String {
    robonix_cli::manifest::deploy_repo_dir_name(url)
}

fn resolve_entry_path(
    entry: &PackageEntry,
    cache_root: &Path,
    manifest_dir: &Path,
) -> Result<PathBuf> {
    match (&entry.path, &entry.url) {
        (Some(p), None) => Ok(manifest_dir.join(p)),
        (None, Some(url)) => Ok(cache_root.join(repo_dir_name(url))),
        (Some(_), Some(_)) => {
            anyhow::bail!("package entry has both `path` and `url`; pick one")
        }
        (None, None) => {
            anyhow::bail!("package entry has neither `path` nor `url`")
        }
    }
}

fn inject_package_panels(
    deploy: &mut DeployManifest,
    cache_root: &Path,
    manifest_dir: &Path,
    source_root: Option<&Path>,
) -> Result<usize> {
    use serde_yaml::{Mapping, Value};

    let Some(gateway_index) = deploy
        .service
        .iter()
        .position(|entry| entry.name == "client_gateway")
    else {
        return Ok(0);
    };
    let mut config = match &deploy.service[gateway_index].config {
        Value::Null => Mapping::new(),
        Value::Mapping(config) => config.clone(),
        _ => anyhow::bail!("client_gateway.config must be a mapping or null"),
    };
    let media_enabled_key = Value::String("media_enabled".into());
    let media_hosts_key = Value::String("media_advertise_hosts".into());
    if let Some(media_enabled) = config.get(&media_enabled_key)
        && !media_enabled.is_bool()
    {
        anyhow::bail!("client_gateway.config.media_enabled must be a boolean");
    }
    if let Some(media_hosts) = config.get(&media_hosts_key) {
        let Some(hosts) = media_hosts.as_sequence() else {
            anyhow::bail!("client_gateway.config.media_advertise_hosts must be a list");
        };
        if hosts.iter().any(|host| host.as_str().is_none()) {
            anyhow::bail!("client_gateway.config.media_advertise_hosts must contain only strings");
        }
    }
    let fixed_key = Value::String("fixed_links".into());
    let mut merged = match config.remove(&fixed_key) {
        None => Vec::new(),
        Some(Value::Sequence(links)) => links,
        Some(_) => anyhow::bail!("client_gateway.config.fixed_links must be a list"),
    };
    let system_packages = deploy
        .system
        .iter()
        .filter_map(|(name, config)| {
            let root = source_root?;
            (!is_builtin_system(name)).then(|| system_package_entry(root, name, config))
        })
        .collect::<Result<Vec<_>>>()?;
    let packages = deploy
        .primitive
        .iter()
        .chain(deploy.service.iter())
        .chain(deploy.skill.iter())
        .chain(system_packages.iter());
    let mut declarations = Vec::new();
    let mut advertise_hosts = Vec::new();
    let mut seen = HashSet::new();
    for entry in packages {
        let root = resolve_entry_path(entry, cache_root, manifest_dir)?;
        if !root.is_dir() {
            continue;
        }
        let manifest = robonix_cli::manifest::detect_and_load(&root, entry.manifest.as_deref())?;
        let provider_id = entry.instance_name(&root);
        for link in &manifest.manifest.panels {
            let configured_port = link
                .port_config
                .as_ref()
                .and_then(|key| entry.config.get(key))
                .filter(|port| !port.is_null());
            let port_env = link
                .port_env
                .as_deref()
                .and_then(|name| std::env::var(name).ok());
            let port_override = match configured_port {
                Some(Value::String(value))
                    if value.trim().is_empty() && link.port_env.is_some() =>
                {
                    port_env
                }
                Some(Value::String(value)) => Some(value.clone()),
                Some(Value::Number(value)) => Some(value.to_string()),
                Some(_) => {
                    anyhow::bail!("invalid port for package panel {provider_id}/{}", link.name)
                }
                None => port_env,
            };
            let port = match port_override.as_deref().map(str::trim) {
                Some("") => 0,
                Some(value) => value.parse::<u16>().with_context(|| {
                    format!("invalid port for package panel {provider_id}/{}", link.name)
                })?,
                None => link.port.context("package panel requires port")?,
            };
            if port == 0 {
                continue;
            }
            if let Some(host) = link.advertise_host.as_deref()
                && !advertise_hosts.iter().any(|existing| existing == host)
            {
                advertise_hosts.push(host.to_string());
            }
            let identity = (manifest.manifest.package.name.clone(), link.name.clone());
            if !seen.insert(identity) {
                anyhow::bail!(
                    "duplicate package panel {}/{}",
                    manifest.manifest.package.name,
                    link.name
                );
            }
            let protocol = if link.protocol.is_empty() {
                link.kind.as_str()
            } else {
                link.protocol.as_str()
            };
            let path = link.path.as_deref().unwrap_or("/");
            if protocol != "vnc"
                && (!path.starts_with('/') || path.split('/').any(|part| part == ".."))
            {
                anyhow::bail!(
                    "package panel {}/{} has invalid path",
                    manifest.manifest.package.name,
                    link.name
                );
            }
            let configured_host = link
                .host_config
                .as_ref()
                .and_then(|key| entry.config.get(key))
                .and_then(Value::as_str);
            let host_env = link
                .host_env
                .as_deref()
                .and_then(|name| std::env::var(name).ok());
            let host = configured_host
                .or(host_env.as_deref())
                .map(str::trim)
                .filter(|host| !host.is_empty())
                .or(link.host.as_deref())
                .unwrap_or("127.0.0.1");
            let host = match host {
                "0.0.0.0" => "127.0.0.1".to_string(),
                "::" | "[::]" => "[::1]".to_string(),
                host if host.parse::<std::net::Ipv6Addr>().is_ok() => format!("[{host}]"),
                host => host.to_string(),
            };
            let upstream = match protocol {
                "http" | "rtsp" => format!("{protocol}://{host}:{port}{path}"),
                "vnc" => format!("tcp://{host}:{port}"),
                other => anyhow::bail!("unsupported panel protocol '{other}'"),
            };
            let mut item = Mapping::new();
            for (key, value) in [
                ("owner_id", manifest.manifest.package.name.as_str()),
                ("name", link.name.as_str()),
                ("title", link.title.as_str()),
                ("source", "package"),
                (
                    "kind",
                    match protocol {
                        "rtsp" => "video",
                        "vnc" => "desktop",
                        _ => "http",
                    },
                ),
                ("upstream_url", upstream.as_str()),
            ] {
                item.insert(Value::String(key.into()), Value::String(value.into()));
            }
            item.insert(
                Value::String("provider_id".into()),
                Value::String(provider_id.clone()),
            );
            if let Some(url) = link.webrtc_url.as_deref() {
                item.insert(
                    Value::String("webrtc_url".into()),
                    Value::String(url.into()),
                );
            }
            item.insert(
                Value::String("tags".into()),
                Value::Sequence(link.tags.iter().cloned().map(Value::String).collect()),
            );
            declarations.push(Value::Mapping(item));
        }
    }
    if declarations.is_empty() {
        return Ok(0);
    }
    let gateway = &mut deploy.service[gateway_index];
    if declarations.iter().any(|item| item["kind"] == "video") {
        match config.get(&media_enabled_key).and_then(Value::as_bool) {
            Some(false) => anyhow::bail!(
                "client_gateway.config.media_enabled=false conflicts with package video panels"
            ),
            Some(true) => {}
            None => {
                config.insert(media_enabled_key, Value::Bool(true));
            }
        }
    }
    if !advertise_hosts.is_empty() {
        let mut hosts = config
            .get(&media_hosts_key)
            .and_then(Value::as_sequence)
            .cloned()
            .unwrap_or_default();
        for host in advertise_hosts {
            let value = Value::String(host);
            if !hosts.contains(&value) {
                hosts.push(value);
            }
        }
        config.insert(media_hosts_key, Value::Sequence(hosts));
    }
    for existing in &merged {
        if let (Some(owner), Some(name)) =
            (existing["owner_id"].as_str(), existing["name"].as_str())
            && seen.contains(&(owner.to_string(), name.to_string()))
        {
            anyhow::bail!("duplicate package panel {owner}/{name}");
        }
    }
    let link_count = declarations.len();
    merged.extend(declarations);
    config.insert(fixed_key, Value::Sequence(merged));
    gateway.config = Value::Mapping(config);
    Ok(link_count)
}

#[cfg(test)]
mod tests {

    use super::*;
    use std::sync::{Mutex, MutexGuard};

    #[test]
    fn gateway_config_rejects_invalid_shapes_without_package_panels() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        for (config, field) in [
            ("[]", "client_gateway.config"),
            ("{fixed_links: {}}", "client_gateway.config.fixed_links"),
            ("{fixed_links: null}", "client_gateway.config.fixed_links"),
            (
                "{media_advertise_hosts: bad-type}",
                "client_gateway.config.media_advertise_hosts",
            ),
        ] {
            let mut deploy: DeployManifest = serde_yaml::from_str(&format!(
                "service:\n  - name: client_gateway\n    path: gateway\n    config: {config}\n"
            ))
            .unwrap();
            let error = inject_package_panels(&mut deploy, root, root, None).unwrap_err();
            assert!(error.to_string().contains(field), "{error:#}");
        }
    }

    #[test]
    fn video_links_reject_an_explicitly_disabled_media_runtime() {
        let temp = tempfile::tempdir().unwrap();
        let package = temp.path().join("camera");
        std::fs::create_dir_all(&package).unwrap();
        std::fs::write(
            package.join("package_manifest.yaml"),
            r#"
manifestVersion: 1
package:
  name: example.camera
panels:
  - name: stream
    title: Stream
    type: rtsp
    port: 8554
"#,
        )
        .unwrap();
        let mut deploy: DeployManifest = serde_yaml::from_str(
            r#"
service:
  - name: camera
    path: camera
  - name: client_gateway
    path: gateway
    config:
      media_enabled: false
"#,
        )
        .unwrap();

        let error = inject_package_panels(&mut deploy, temp.path(), temp.path(), None).unwrap_err();
        assert!(
            error.to_string().contains("media_enabled=false"),
            "{error:#}"
        );
    }

    #[test]
    fn package_panels_collect_system_and_remote_packages_using_runtime_config() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        let cache = root.join("cache");
        let map = cache.join("service-map-rbnx");
        std::fs::create_dir_all(&map).unwrap();
        std::fs::write(
            map.join("package_manifest.yaml"),
            r#"
manifestVersion: 1
package:
  name: robonix.service.mapping
panels:
  - name: map
    title: Map
    type: http
    port: 8091
    port_config: webui_port
"#,
        )
        .unwrap();
        let source = root.join("source");
        let scene = source.join("system/scene");
        std::fs::create_dir_all(&scene).unwrap();
        std::fs::write(
            scene.join("package_manifest.jetson-native.yaml"),
            r#"
manifestVersion: 1
package:
  name: com.robonix.system.scene
panels:
  - name: scene
    title: Scene
    type: http
    port: 50107
    host_config: web_host
    port_config: web_port
"#,
        )
        .unwrap();
        let mut deploy: DeployManifest = serde_yaml::from_str(
            r#"
system:
  scene:
    manifest: package_manifest.jetson-native.yaml
    config:
      web_host: 0.0.0.0
      web_port: "15107"
service:
  - name: floor_map
    url: https://example.invalid/service-map-rbnx
  - name: client_gateway
    path: gateway
    config:
      port: 17870
      fixed_links:
        - owner_id: operator
          name: manual
"#,
        )
        .unwrap();

        let mut disabled = deploy.clone();
        disabled.service[0].config = serde_yaml::from_str("webui_port: 0").unwrap();
        assert_eq!(
            inject_package_panels(&mut disabled, &cache, root, Some(&source)).unwrap(),
            1
        );
        assert_eq!(
            disabled.service[1].config["fixed_links"]
                .as_sequence()
                .unwrap()
                .len(),
            2
        );

        assert_eq!(
            inject_package_panels(&mut deploy, &cache, root, Some(&source)).unwrap(),
            2
        );
        let config = &deploy.service[1].config;
        assert_eq!(config["port"].as_u64(), Some(17870));
        let links = config["fixed_links"].as_sequence().unwrap();
        assert_eq!(links.len(), 3);
        assert_eq!(links[0]["owner_id"].as_str(), Some("operator"));
        assert_eq!(links[1]["name"].as_str(), Some("map"));
        assert_eq!(links[1]["provider_id"].as_str(), Some("floor_map"));
        assert_eq!(
            links[1]["upstream_url"].as_str(),
            Some("http://127.0.0.1:8091/")
        );
        assert_eq!(
            links[2]["owner_id"].as_str(),
            Some("com.robonix.system.scene")
        );
        assert_eq!(links[2]["name"].as_str(), Some("scene"));
        assert_eq!(links[2]["provider_id"].as_str(), Some("scene"));
        assert_eq!(
            links[2]["upstream_url"].as_str(),
            Some("http://127.0.0.1:15107/")
        );
    }

    fn git(dir: &Path, args: &[&str]) {
        let ok = std::process::Command::new("git")
            .args(args)
            .current_dir(dir)
            .output()
            .expect("git")
            .status
            .success();
        assert!(ok, "git {args:?} failed in {}", dir.display());
    }

    #[test]
    fn the_lockfile_records_the_commit_and_whether_the_tree_was_edited() {
        // A deployment pins packages by branch, so the same manifest is not the
        // same code twice, and a cache cloned once is reused untouched. One was
        // found three commits behind its branch with uncommitted edits on top
        // and nothing about the run said so. The lockfile is what says so.
        let nonce = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .expect("system clock")
            .as_nanos();
        let temp = std::env::temp_dir().join(format!("rbnx-lock-{}-{nonce}", std::process::id()));
        let pkg = temp.join("pkg");
        std::fs::create_dir_all(&pkg).expect("package directory");
        git(&pkg, &["init", "-q"]);
        git(&pkg, &["config", "user.email", "test@example.invalid"]);
        git(&pkg, &["config", "user.name", "test"]);
        std::fs::write(pkg.join("f"), "one").expect("file");
        git(&pkg, &["add", "."]);
        git(&pkg, &["commit", "-qm", "one"]);

        let deploy: DeployManifest =
            serde_yaml::from_str("primitive:\n  - name: sample\n    path: pkg\n    branch: main\n")
                .expect("deployment manifest");
        let cache_root = temp.join("rbnx-boot/cache");
        let lock = temp.join("rbnx-boot/deployment.lock");

        write_lockfile(&deploy, &cache_root, &temp);
        let clean = std::fs::read_to_string(&lock).expect("lockfile");
        assert!(clean.contains("version: 1"), "{clean}");
        assert!(clean.contains("name: sample"), "{clean}");
        // what was asked for and what it resolved to are kept apart
        assert!(clean.contains("original:"), "{clean}");
        assert!(clean.contains("branch: main"), "{clean}");
        assert!(clean.contains("locked:"), "{clean}");
        let head = std::process::Command::new("git")
            .args(["rev-parse", "HEAD"])
            .current_dir(&pkg)
            .output()
            .expect("git rev-parse");
        let head = String::from_utf8_lossy(&head.stdout).trim().to_string();
        assert!(clean.contains(&format!("commit: {head}")), "{clean}");
        assert!(
            !clean.contains("dirty"),
            "a clean checkout must not be flagged: {clean}"
        );

        // Deterministic: running again with nothing changed must not rewrite it.
        let before = std::fs::metadata(&lock)
            .expect("lock metadata")
            .modified()
            .ok();
        write_lockfile(&deploy, &cache_root, &temp);
        assert_eq!(std::fs::read_to_string(&lock).expect("lockfile"), clean);
        assert_eq!(
            std::fs::metadata(&lock)
                .expect("lock metadata")
                .modified()
                .ok(),
            before,
            "an unchanged deployment must not rewrite its lock"
        );

        // An edited checkout is the case the branch name cannot describe. A
        // flag alone cannot tell two different edits apart, so it carries a
        // digest of them.
        std::fs::write(pkg.join("f"), "two").expect("edit");
        write_lockfile(&deploy, &cache_root, &temp);
        let dirty = std::fs::read_to_string(&lock).expect("lockfile");
        assert!(dirty.contains("dirty: true"), "{dirty}");
        assert!(dirty.contains("dirty_digest: sha256:"), "{dirty}");

        let first_digest = dirty
            .lines()
            .find(|l| l.contains("dirty_digest"))
            .expect("digest line")
            .trim()
            .to_string();
        std::fs::write(pkg.join("f"), "three").expect("second edit");
        write_lockfile(&deploy, &cache_root, &temp);
        let dirty2 = std::fs::read_to_string(&lock).expect("lockfile");
        assert!(
            !dirty2.contains(&first_digest),
            "a different edit must not share a digest: {dirty2}"
        );

        std::fs::remove_dir_all(&temp).expect("remove test directory");
    }

    #[test]
    fn boot_prerequisites_build_scene_with_its_selected_manifest() {
        let nonce = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .expect("system clock")
            .as_nanos();
        let temp = std::env::temp_dir().join(format!(
            "rbnx-system-prerequisite-{}-{nonce}",
            std::process::id()
        ));
        let scene = temp.join("system/scene");
        std::fs::create_dir_all(&scene).expect("scene package directory");
        std::fs::create_dir_all(temp.join("system/keystone")).expect("keystone builtin directory");
        std::fs::create_dir_all(temp.join("system/vitals")).expect("vitals builtin directory");
        std::fs::write(
            scene.join("package_manifest.yaml"),
            r#"manifestVersion: 1
package:
  name: com.robonix.system.scene.test
  version: 0.1.0
  description: test system package
  license: MulanPSL-2.0
build: mkdir -p rbnx-build && echo default > rbnx-build/proof
start: "true"
stop: "true"
"#,
        )
        .expect("test package manifest");

        let mut deploy = DeployManifest {
            system: HashMap::from([
                ("scene".to_string(), serde_yaml::Value::Null),
                ("keystone".to_string(), serde_yaml::Value::Null),
                ("vitals".to_string(), serde_yaml::Value::Null),
            ]),
            ..Default::default()
        };
        let manifest_dir = temp.join("deployment");
        let cache_root = manifest_dir.join("rbnx-boot/cache");
        std::fs::create_dir_all(&cache_root).expect("cache directory");

        check_prerequisites(&deploy, &cache_root, &manifest_dir, Some(&temp))
            .expect("system-package prerequisite build");

        assert!(scene.join("rbnx-build/proof").is_file());
        assert!(scene.join("rbnx-build/.rbnx-built").is_file());
        std::fs::remove_dir_all(scene.join("rbnx-build")).expect("reset build state");
        let selected = "package_manifest.jetson-native.yaml";
        let native = std::fs::read_to_string(scene.join("package_manifest.yaml"))
            .expect("default manifest")
            .replace("echo default", "echo native");
        std::fs::write(scene.join(selected), native).expect("native manifest");
        deploy.system.insert(
            "scene".to_string(),
            serde_yaml::from_str(&format!("manifest: {selected}\nconfig: {{}}"))
                .expect("system package selector"),
        );
        check_prerequisites(&deploy, &cache_root, &manifest_dir, Some(&temp))
            .expect("selected system-package prerequisite build");
        assert_eq!(
            std::fs::read_to_string(scene.join("rbnx-build/proof"))
                .expect("selected build proof")
                .trim(),
            "native"
        );
        std::fs::remove_dir_all(temp).expect("remove test directory");
    }

    #[test]
    fn soma_always_receives_the_selected_boot_manifest() {
        use serde_yaml::{Mapping, Value};

        let manifest_dir = PathBuf::from("/tmp/ranger-deploy");
        let selected = manifest_dir.join("robonix_manifest.arm.yaml");
        let mut soma = Mapping::new();
        // A stale local value must not make Soma boot the default profile
        // after `rbnx boot -f <arm-profile>`.
        soma.insert(
            Value::String("deployment_manifest".into()),
            Value::String("robonix_manifest.yaml".into()),
        );
        let mut system = HashMap::from([("soma".to_string(), Value::Mapping(soma))]);

        ensure_soma_defaults(&mut system, &manifest_dir, &selected);
        let args = system_cli_args("soma", system.get("soma"), None);
        let manifest_arg = args
            .windows(2)
            .find(|pair| pair[0] == "--deployment-manifest")
            .map(|pair| pair[1].as_str());

        assert_eq!(manifest_arg, Some(selected.to_string_lossy().as_ref()));
    }

    #[test]
    fn pilot_receives_optional_reasoning_effort() {
        for effort in [None, Some("high")] {
            let cfg: serde_yaml::Value =
                serde_yaml::from_str(&effort.map_or_else(String::new, |value| {
                    format!("vlm:\n  reasoning_effort: {value}\n")
                }))
                .unwrap();
            let args = system_cli_args("pilot", Some(&cfg), None);
            let actual = args
                .windows(2)
                .find(|pair| pair[0] == "--vlm-reasoning-effort")
                .map(|pair| pair[1].as_str());
            assert_eq!(actual, effort);
        }
    }

    /// Chronos rejects unknown config keys, so rbnx's own `status` switch stays out.
    #[test]
    fn chronos_receives_config_without_status_and_default_atlas() {
        let cfg: serde_yaml::Value =
            serde_yaml::from_str("status: enabled\nlisten: 127.0.0.1:50094\n").unwrap();
        let args = system_cli_args("chronos", Some(&cfg), Some("0.0.0.0:50051"));
        assert_eq!(
            args,
            [
                "--config-json",
                r#"{"listen":"127.0.0.1:50094"}"#,
                "--listen",
                "127.0.0.1:50094",
                "--atlas",
                "0.0.0.0:50051"
            ]
        );

        let cfg: serde_yaml::Value =
            serde_yaml::from_str("atlas_endpoint: 10.0.0.2:50051\n").unwrap();
        let args = system_cli_args("chronos", Some(&cfg), Some("0.0.0.0:50051"));
        assert!(!args.iter().any(|arg| arg == "--atlas"), "{args:?}");
    }

    #[test]
    fn vitals_receives_typed_manifest_fields() {
        let cfg: serde_yaml::Value = serde_yaml::from_str(
            r#"
listen: 0.0.0.0:50093
provider_id: vitals
thresholds_path: config/vitals.yaml
soma_endpoint: 127.0.0.1:50091
"#,
        )
        .unwrap();
        let args = system_cli_args("vitals", Some(&cfg), Some("0.0.0.0:50051"));

        for expected in [
            ["--listen", "0.0.0.0:50093"],
            ["--atlas", "0.0.0.0:50051"],
            ["--id", "vitals"],
            ["--thresholds-path", "config/vitals.yaml"],
            ["--soma-endpoint", "127.0.0.1:50091"],
        ] {
            assert!(
                args.windows(2)
                    .any(|pair| pair[0] == expected[0] && pair[1] == expected[1]),
                "missing {:?} in {:?}",
                expected,
                args
            );
        }
    }

    #[test]
    fn liaison_receives_the_keystone_endpoint_from_the_manifest() {
        let cfg: serde_yaml::Value = serde_yaml::from_str(
            r#"
listen: 0.0.0.0:50081
keystone_endpoint: 127.0.0.1:50095
"#,
        )
        .expect("liaison config");

        let args = system_cli_args("liaison", Some(&cfg), Some("0.0.0.0:50051"));
        let endpoint = args
            .windows(2)
            .find(|pair| pair[0] == "--keystone-endpoint")
            .map(|pair| pair[1].as_str());

        assert_eq!(endpoint, Some("127.0.0.1:50095"));
    }

    #[test]
    fn keystone_requirement_is_passed_independently_in_each_config_json() {
        let cfg: serde_yaml::Value =
            serde_yaml::from_str("require_keystone: false").expect("component config");

        for name in ["executor", "pilot", "liaison"] {
            let args = system_cli_args(name, Some(&cfg), Some("127.0.0.1:50051"));
            let json = args
                .windows(2)
                .find(|pair| pair[0] == "--config-json")
                .map(|pair| pair[1].as_str())
                .expect("config-json");
            let config: serde_json::Value = serde_json::from_str(json).expect("JSON config");

            assert_eq!(config["require_keystone"], false);
            assert!(!args.iter().any(|arg| arg == "--require-keystone"));
        }
    }

    #[test]
    fn keystone_inherits_the_atlas_endpoint_from_the_manifest() {
        let cfg: serde_yaml::Value = serde_yaml::from_str(
            r#"
listen: 127.0.0.1:50095
"#,
        )
        .expect("keystone config");

        let args = system_cli_args("keystone", Some(&cfg), Some("127.0.0.1:51051"));

        for expected in [
            ["--listen", "127.0.0.1:50095"],
            ["--atlas", "127.0.0.1:51051"],
        ] {
            assert!(
                args.windows(2)
                    .any(|pair| pair[0] == expected[0] && pair[1] == expected[1]),
                "missing {:?} in {:?}",
                expected,
                args
            );
        }
    }

    #[test]
    fn executor_rule_paths_resolve_from_the_manifest_directory() {
        let manifest_dir = PathBuf::from("/tmp/robonix-deployment");
        let mut system = HashMap::from([(
            "executor".to_string(),
            serde_yaml::from_str(
                r#"
sentinel_rules: data/sentinel-rules.json
sentinel_rules_seed: sentinel-rules.v1.json
"#,
            )
            .expect("executor config"),
        )]);

        resolve_executor_rule_paths(&mut system, &manifest_dir);
        let args = system_cli_args("executor", system.get("executor"), None);
        let config_json = args
            .windows(2)
            .find(|pair| pair[0] == "--config-json")
            .map(|pair| pair[1].as_str())
            .expect("--config-json");
        let forwarded: serde_json::Value =
            serde_json::from_str(config_json).expect("Executor config JSON");

        assert_eq!(
            forwarded["sentinel_rules"].as_str(),
            Some(
                manifest_dir
                    .join("data/sentinel-rules.json")
                    .to_string_lossy()
                    .as_ref()
            )
        );
        assert_eq!(
            forwarded["sentinel_rules_seed"].as_str(),
            Some(
                manifest_dir
                    .join("sentinel-rules.v1.json")
                    .to_string_lossy()
                    .as_ref()
            )
        );
    }

    #[test]
    fn executor_preflight_includes_explicit_sentinel_listen() {
        let cfg: serde_yaml::Value = serde_yaml::from_str(
            r#"
listen: 127.0.0.1:50061
sentinel_listen: 127.0.0.1:50062
"#,
        )
        .expect("executor config");

        let listens = system_listens("executor", Some(&cfg)).expect("Executor listen plan");

        assert_eq!(
            listens
                .into_iter()
                .map(|listen| (listen.field, listen.address))
                .collect::<Vec<_>>(),
            [
                ("listen", "127.0.0.1:50061".to_owned()),
                ("sentinel_listen", "127.0.0.1:50062".to_owned()),
            ]
        );
    }

    #[test]
    fn executor_preflight_rejects_external_sentinel_listen() {
        let cfg: serde_yaml::Value =
            serde_yaml::from_str("sentinel_listen: 0.0.0.0:50062").expect("executor config");

        let error = system_listens("executor", Some(&cfg)).expect_err("external Sentinel listen");

        assert!(error.to_string().contains("must listen on 127.0.0.1"));
    }

    #[test]
    fn executor_preflight_includes_derived_sentinel_listen() {
        let cfg: serde_yaml::Value =
            serde_yaml::from_str("listen: 127.0.0.1:51061").expect("executor config");

        let listens = system_listens("executor", Some(&cfg)).expect("Executor listen plan");

        assert_eq!(listens[0].field, "listen");
        assert_eq!(listens[0].address, "127.0.0.1:51061");
        assert_eq!(listens[1].field, "sentinel_listen (derived)");
        assert_eq!(listens[1].address, "127.0.0.1:51062");
    }

    #[test]
    fn executor_preflight_rejects_adjacent_port_overflow() {
        let cfg: serde_yaml::Value =
            serde_yaml::from_str("listen: 127.0.0.1:65535").expect("executor config");

        let error = system_listens("executor", Some(&cfg)).expect_err("port overflow");
        assert!(error.to_string().contains("port 65535"), "{error:#}");
    }

    #[test]
    fn executor_preflight_rejects_explicit_listen_collision() {
        let executor: serde_yaml::Value = serde_yaml::from_str(
            r#"
listen: 0.0.0.0:50061
sentinel_listen: 127.0.0.1:50061
"#,
        )
        .expect("executor config");
        let deploy = DeployManifest {
            system: HashMap::from([("executor".to_owned(), executor)]),
            ..Default::default()
        };

        let error = validate_system_listen_plan(&deploy).expect_err("explicit collision");
        assert!(error.to_string().contains("sentinel_listen"), "{error:#}");
        assert!(error.to_string().contains("conflicts"), "{error:#}");
    }

    #[test]
    fn executor_preflight_rejects_exact_duplicate_listens() {
        let executor: serde_yaml::Value = serde_yaml::from_str(
            r#"
listen: 127.0.0.1:50061
sentinel_listen: 127.0.0.1:50061
"#,
        )
        .expect("executor config");
        let deploy = DeployManifest {
            system: HashMap::from([("executor".to_owned(), executor)]),
            ..Default::default()
        };

        let error = validate_system_listen_plan(&deploy).expect_err("duplicate listen");
        assert!(error.to_string().contains("sentinel_listen"), "{error:#}");
        assert!(error.to_string().contains("127.0.0.1:50061"), "{error:#}");
    }

    #[test]
    fn executor_preflight_rejects_derived_cross_system_collision() {
        let atlas: serde_yaml::Value =
            serde_yaml::from_str("listen: 0.0.0.0:50062").expect("atlas config");
        let executor: serde_yaml::Value =
            serde_yaml::from_str("listen: 127.0.0.1:50061").expect("executor config");
        let deploy = DeployManifest {
            system: HashMap::from([
                ("atlas".to_owned(), atlas),
                ("executor".to_owned(), executor),
            ]),
            ..Default::default()
        };

        let error = validate_system_listen_plan(&deploy).expect_err("derived collision");
        assert!(
            error.to_string().contains("sentinel_listen (derived)"),
            "{error:#}"
        );
        assert!(
            error.to_string().contains("system/atlas.listen"),
            "{error:#}"
        );
    }

    #[test]
    fn provider_failure_ignores_later_shutdown_noise() {
        let path = std::env::temp_dir().join(format!(
            "rbnx-provider-failure-{}.log",
            uuid::Uuid::new_v4()
        ));
        std::fs::write(
            &path,
            concat!(
                "{\"level\":\"info\",\"msg\":\"ready -- awaiting Driver(CMD_INIT)\"}\n",
                "{\"level\":\"info\",\"msg\":\"[ranger_chassis] state REGISTERED -> ERROR (CAN setup failed: sudo password required)\"}\n",
                "{\"level\":\"info\",\"msg\":\"shutdown hook completed\"}\n",
            ),
        )
        .unwrap();

        assert_eq!(
            read_provider_failure(&path).as_deref(),
            Some("CAN setup failed: sudo password required")
        );
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn provider_failure_accepts_error_level_records() {
        let path = std::env::temp_dir().join(format!(
            "rbnx-provider-error-level-{}.log",
            uuid::Uuid::new_v4()
        ));
        std::fs::write(
            &path,
            "{\"level\":\"error\",\"msg\":\"camera device disconnected\"}\n",
        )
        .unwrap();

        assert_eq!(
            read_provider_failure(&path).as_deref(),
            Some("camera device disconnected")
        );
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn provider_exit_summary_uses_last_structured_message() {
        let path = std::env::temp_dir().join(format!(
            "rbnx-provider-exit-summary-{}.log",
            uuid::Uuid::new_v4()
        ));
        std::fs::write(
            &path,
            concat!(
                "{\"level\":\"info\",\"msg\":\"Traceback (most recent call last):\"}\n",
                "{\"level\":\"info\",\"msg\":\"ImportError: generated contract is missing\"}\n",
                "{\"level\":\"info\",\"msg\":\"Error: scene process exited with status 1\"}\n",
            ),
        )
        .unwrap();

        assert_eq!(
            read_provider_exit_summary(&path).as_deref(),
            Some("Error: scene process exited with status 1")
        );
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn pilot_context_preflight_allows_learning_unknown_and_marks_manual_override() {
        let _env = catalog_env("legacy", PILOT_CATALOG);
        let known = vec![
            "--vlm-upstream".into(),
            "https://api.example/v1".into(),
            "--vlm-api-key".into(),
            "test-key".into(),
            "--vlm-model".into(),
            "gpt-4o".into(),
        ];
        assert!(resolve_pilot_config(&known).is_ok());

        let mut unknown = known.clone();
        unknown[5] = "private-local-planner".into();
        assert!(resolve_pilot_config(&unknown).is_ok());
        unknown.extend(["--vlm-context-window-tokens".into(), "32768".into()]);
        assert!(resolve_pilot_config(&unknown).is_ok());
        assert!(system_boot_detail("pilot", &unknown, None).contains("context=32768 (manual)"));
    }

    #[test]
    fn pilot_preflight_allows_missing_vlm_args_when_catalog_is_enabled() {
        let env = catalog_env("preflight", PILOT_CATALOG);
        let empty: Vec<String> = Vec::new();
        assert!(resolve_pilot_config(&empty).is_err());
        let catalog = validate_model_catalog(&env.path, "manifest", &HashMap::new(), true)
            .expect("valid catalog");
        assert!(
            system_boot_detail("pilot", &empty, Some(&catalog))
                .contains("catalog=catalog/model source=manifest")
        );
    }

    static CATALOG_ENV_LOCK: Mutex<()> = Mutex::new(());
    const PILOT_CATALOG: &str = r#"{"models":[{"id":"catalog/model","provider":"test",
        "base_url":"http://catalog.example/v1","model":"catalog-model",
        "api_key_env":"CAT_KEY","features":{"vision":true,"tools":true,"stream":true}}]}"#;
    const CATALOG_ENV_NAMES: &[&str] = &[
        "ROBONIX_LLM_CATALOG",
        "ROBONIX_LLM_KEY_ENVS",
        "CAT_KEY",
        "ROBONIX_LLM_FEATURES",
        "ROBONIX_VLM_UPSTREAM",
        "ROBONIX_VLM_MODEL",
        "ROBONIX_VLM_API_KEY",
        "ROBONIX_VLM_FORMAT",
        "ROBONIX_VLM_CONTEXT_WINDOW_TOKENS",
        "VLM_BASE_URL",
        "VLM_API_KEY",
        "MEMGRAPH_LLM_BASE_URL",
        "MEMGRAPH_LLM_API_KEY",
        "ROBONIX_CONFIG_PATH",
        "ROBONIX_LLM_METRICS_DIR",
        "RBNX_BOOT_ID",
        "UNUSED_PROVIDER_API_KEY",
        "UNRELATED_CREDENTIAL",
    ];

    /// Restores process settings after a serialized preflight test.
    struct CatalogEnv {
        /// Serializes tests that change model configuration.
        _lock: MutexGuard<'static, ()>,
        /// Catalog file owned by this test.
        path: PathBuf,
        /// Environment values to restore when the test finishes.
        saved: Vec<(&'static str, Option<std::ffi::OsString>)>,
    }

    impl Drop for CatalogEnv {
        fn drop(&mut self) {
            unsafe {
                for (name, value) in &self.saved {
                    if let Some(value) = value {
                        std::env::set_var(name, value);
                    } else {
                        std::env::remove_var(name);
                    }
                }
            }
            let _ = std::fs::remove_file(&self.path);
        }
    }

    fn catalog_env(name: &str, body: &str) -> CatalogEnv {
        let lock = CATALOG_ENV_LOCK.lock().expect("catalog env lock");
        let path =
            std::env::temp_dir().join(format!("rbnx-catalog-{}-{name}.json", std::process::id()));
        std::fs::write(&path, body).expect("write catalog");
        let saved = CATALOG_ENV_NAMES
            .iter()
            .map(|&name| (name, std::env::var_os(name)))
            .collect();
        unsafe {
            for name in CATALOG_ENV_NAMES {
                std::env::remove_var(name);
            }
            std::env::set_var("CAT_KEY", "secret");
        }
        CatalogEnv {
            _lock: lock,
            path,
            saved,
        }
    }

    #[test]
    fn pilot_child_receives_only_catalog_keys_and_selected_overrides() {
        let env = catalog_env("child-env", PILOT_CATALOG);
        unsafe {
            std::env::set_var("UNUSED_PROVIDER_API_KEY", "unused");
            std::env::set_var("UNRELATED_CREDENTIAL", "unused");
            std::env::set_var("RBNX_BOOT_ID", "test-boot");
            std::env::set_var("ROBONIX_LLM_METRICS_DIR", "/tmp/llm-metrics");
        }
        for (explicit_key, config, expected_key) in [
            (None, "{}", ""),
            (Some("override"), "{}", "override"),
            (
                Some("unused"),
                "{vlm: {model: catalog/model, api_key: selected}}",
                "",
            ),
        ] {
            if let Some(key) = explicit_key {
                unsafe { std::env::set_var("ROBONIX_VLM_API_KEY", key) };
            }
            let catalog =
                validate_model_catalog(&env.path, "manifest", &pilot_system(config), true)
                    .expect("valid catalog");
            let mut cmd = Command::new("sh");
            cmd.arg("-c").arg(concat!(
                "test \"$CAT_KEY\" = secret && ",
                "test \"$RBNX_BOOT_ID\" = test-boot && ",
                "test \"$ROBONIX_LLM_METRICS_DIR\" = /tmp/llm-metrics && ",
                "test \"$ROBONIX_LLM_KEY_ENVS\" = CAT_KEY && ",
                "test -n \"$ROBONIX_LLM_CATALOG\" && test -n \"$PATH\" && ",
                "test \"${UNUSED_PROVIDER_API_KEY+x}\" != x && ",
                "test \"${UNRELATED_CREDENTIAL+x}\" != x && ",
                "test \"${ROBONIX_VLM_API_KEY-}\" = \"$1\""
            ));
            cmd.arg("probe").arg(expected_key);
            apply_pilot_catalog_env(&mut cmd, &catalog);
            let output = cmd.as_std_mut().output().expect("run environment probe");
            assert!(output.status.success(), "explicit key: {explicit_key:?}");
        }
    }

    #[tokio::test]
    async fn only_keystone_receives_the_captured_bootstrap_password() {
        let dir = tempfile::tempdir().unwrap();
        for (name, comparison) in [("keystone", "="), ("executor", "!=")] {
            let args = [
                "-c".to_owned(),
                format!(
                    "test \"$ROBONIX_KEYSTONE_BOOTSTRAP_ADMIN_PASSWORD\" {comparison} captured-for-this-test"
                ),
            ];
            let mut process = spawn_system_binary(
                dir.path(),
                dir.path(),
                name,
                "sh",
                &args,
                None,
                Some("captured-for-this-test".as_ref()),
                None,
            )
            .await
            .unwrap();
            assert!(process.child.wait().await.unwrap().success(), "{name}");
        }
    }

    #[test]
    fn a_consumer_key_is_forwarded_only_with_its_own_endpoint() {
        let env = catalog_env("key-endpoint", PILOT_CATALOG);
        let catalog = validate_model_catalog(&env.path, "manifest", &HashMap::new(), true)
            .expect("valid catalog");
        for (endpoint, key, expect_key) in [
            (
                Some(("VLM_BASE_URL", "https://vlm.example/v1")),
                "VLM_API_KEY",
                true,
            ),
            (None, "VLM_API_KEY", false),
            (
                Some(("MEMGRAPH_LLM_BASE_URL", "https://memory.example/v1")),
                "MEMGRAPH_LLM_API_KEY",
                true,
            ),
            (None, "MEMGRAPH_LLM_API_KEY", false),
        ] {
            unsafe {
                std::env::remove_var("VLM_BASE_URL");
                std::env::remove_var("MEMGRAPH_LLM_BASE_URL");
                std::env::set_var("VLM_API_KEY", "vlm-key");
                std::env::set_var("MEMGRAPH_LLM_API_KEY", "memory-key");
                if let Some((name, value)) = endpoint {
                    std::env::set_var(name, value);
                }
            }
            let mut cmd = Command::new("env");
            apply_pilot_catalog_env(&mut cmd, &catalog);
            let output = cmd.as_std_mut().output().expect("run environment probe");
            let text = String::from_utf8_lossy(&output.stdout);
            let prefix = format!("{key}=");
            let present = text.lines().any(|line| line.starts_with(&prefix));
            assert_eq!(present, expect_key, "{key} endpoint={endpoint:?}");
        }
    }

    fn pilot_system(vlm: &str) -> HashMap<String, serde_yaml::Value> {
        let mut system = HashMap::new();
        system.insert(
            "pilot".into(),
            serde_yaml::from_str(vlm).expect("pilot block"),
        );
        system
    }

    #[test]
    fn model_catalog_path_prefers_env_then_manifest() {
        let _env = catalog_env("path", r#"{"models":[]}"#);
        unsafe { std::env::set_var("ROBONIX_LLM_CATALOG", "/tmp/env-catalog.json") };
        let (_, source) = resolve_model_catalog(Some("models.yaml"), Path::new("/tmp/deploy"))
            .expect("env catalog");
        assert_eq!(source, "env");

        unsafe { std::env::remove_var("ROBONIX_LLM_CATALOG") };
        let (path, source) = resolve_model_catalog(Some("models.yaml"), Path::new("/tmp/deploy"))
            .expect("manifest catalog");
        assert_eq!(path, PathBuf::from("/tmp/deploy/models.yaml"));
        assert_eq!(source, "manifest");
    }

    #[test]
    fn catalog_validation_resolves_the_pilot_target() {
        let env = catalog_env("valid", PILOT_CATALOG);
        let catalog = validate_model_catalog(&env.path, "manifest", &HashMap::new(), true)
            .expect("valid catalog");
        assert_eq!(
            catalog.pilot.unwrap().catalog_id.as_deref(),
            Some("catalog/model")
        );
        assert_eq!(
            std::env::var("ROBONIX_LLM_KEY_ENVS").as_deref(),
            Ok("CAT_KEY")
        );
    }

    #[test]
    fn catalog_validation_rejects_an_unresolvable_pilot_catalog() {
        let env = catalog_env(
            "no-match",
            r#"{"models":[{"id":"text/model","provider":"test",
            "base_url":"http://text.example/v1","model":"text",
            "features":{"tools":true}}]}"#,
        );
        let error = validate_model_catalog(&env.path, "manifest", &HashMap::new(), true)
            .expect_err("no pilot target");
        assert!(format!("{error:#}").contains("satisfies"), "{error:#}");
    }

    #[test]
    fn catalog_validation_accepts_keyless_local_targets() {
        let env = catalog_env(
            "keyless",
            r#"{"models":[{"id":"local/keyless","provider":"vllm",
            "base_url":"http://127.0.0.1:8000/v1","model":"local",
            "features":{"vision":true,"tools":true,"stream":true}}]}"#,
        );
        let catalog = validate_model_catalog(&env.path, "manifest", &HashMap::new(), true)
            .expect("keyless catalog");
        assert_eq!(
            catalog.pilot.unwrap().catalog_id.as_deref(),
            Some("local/keyless")
        );
        assert_eq!(std::env::var("ROBONIX_LLM_KEY_ENVS").as_deref(), Ok(""));
    }

    #[test]
    fn catalog_validation_leaves_explicit_pilot_config_alone() {
        let env = catalog_env(
            "explicit",
            r#"{"models":[{"id":"text/model","provider":"test",
            "base_url":"http://text.example/v1","model":"text",
            "features":{"tools":true}}]}"#,
        );
        let system = pilot_system(
            "vlm: {upstream: http://explicit.example/v1, model: explicit-model, api_key: explicit-key}",
        );
        let catalog =
            validate_model_catalog(&env.path, "manifest", &system, true).expect("explicit pilot");
        let pilot = catalog.pilot.expect("explicit model");
        assert!(pilot.catalog_id.is_none());
        assert_eq!(pilot.model, "explicit-model");
    }

    #[test]
    fn catalog_preflight_accepts_an_explicit_key_override() {
        let env = catalog_env("key-override", PILOT_CATALOG);
        unsafe { std::env::remove_var("CAT_KEY") };
        let system = pilot_system("vlm: {model: catalog/model, api_key: explicit-key}");
        let info = validate_model_catalog(&env.path, "manifest", &system, true)
            .expect("explicit key must satisfy preflight");
        assert_eq!(info.pilot.unwrap().api_key, "explicit-key");
    }

    #[test]
    fn catalog_preflight_honors_pilot_environment_settings() {
        let env = catalog_env("env-override", PILOT_CATALOG);
        unsafe {
            std::env::set_var("ROBONIX_VLM_UPSTREAM", "http://explicit.example/v1");
            std::env::set_var("ROBONIX_VLM_MODEL", "env-model");
            std::env::set_var("ROBONIX_VLM_API_KEY", "env-key");
            std::env::remove_var("CAT_KEY");
        }
        let info = validate_model_catalog(&env.path, "manifest", &HashMap::new(), true)
            .expect("explicit env must satisfy preflight");
        let pilot = info.pilot.unwrap();
        assert_eq!(pilot.model, "env-model");
        assert!(pilot.catalog_id.is_none());
    }

    #[test]
    fn catalog_preflight_rejects_unsupported_protocols() {
        let mut data: serde_json::Value = serde_json::from_str(PILOT_CATALOG).unwrap();
        data["models"][0]["protocol"] = "unsupported".into();
        let env = catalog_env("protocol", &data.to_string());
        let error = validate_model_catalog(&env.path, "manifest", &HashMap::new(), true)
            .expect_err("unsupported protocol");
        let message = format!("{error:#}");
        assert!(message.contains("not supported"), "{message}");
        assert!(message.contains("openai-chat"), "{message}");
    }

    #[test]
    fn catalog_boot_detail_shows_the_actual_model_and_redacts_the_endpoint() {
        let mut data: serde_json::Value = serde_json::from_str(PILOT_CATALOG).unwrap();
        data["models"][0]["base_url"] =
            "https://user:password@provider.example/v1?token=private".into();
        let env = catalog_env("boot-detail", &data.to_string());
        let info = validate_model_catalog(&env.path, "manifest", &HashMap::new(), true).unwrap();
        let detail = system_boot_detail("pilot", &[], Some(&info));
        assert!(detail.contains("vlm=catalog-model"));
        assert!(detail.contains("endpoint=https://provider.example/v1"));
        assert!(detail.contains("catalog=catalog/model source=manifest"));
        for value in ["password", "private", "secret"] {
            assert!(!detail.contains(value));
        }
    }

    fn pilot_args(yaml: &str) -> Vec<String> {
        let cfg: serde_yaml::Value = serde_yaml::from_str(yaml).unwrap();
        system_cli_args("pilot", Some(&cfg), None)
    }

    #[test]
    fn pilot_corrections_dir_reaches_the_command_line() {
        let args = pilot_args(
            "listen: 127.0.0.1:50071\nvlm: {upstream: u, api_key: k, model: m}\ncorrections_dir: rules\n",
        );
        let at = args.iter().position(|a| a == "--corrections-dir").unwrap();
        assert_eq!(args[at + 1], "rules");
    }

    #[test]
    fn pilot_without_corrections_dir_gets_no_flag() {
        let args =
            pilot_args("listen: 127.0.0.1:50071\nvlm: {upstream: u, api_key: k, model: m}\n");
        assert!(!args.iter().any(|a| a == "--corrections-dir"));
    }

    #[test]
    fn pilot_correction_learning_manifest_reaches_the_command_line() {
        let args = pilot_args(
            "correction_learning: true\ncorrection_learning_dir: drafts\ncorrection_learning_upstream: http://127.0.0.1:8888/v1\ncorrection_learning_model: reviewer\ncorrection_learning_api_key: local-test-key\n",
        );
        assert!(args.iter().any(|a| a == "--correction-learning"));
        assert!(
            args.windows(2)
                .any(|a| a == ["--correction-learning-dir", "drafts"])
        );
        assert!(
            args.windows(2)
                .any(|a| a == ["--correction-learning-model", "reviewer"])
        );
        assert!(
            args.windows(2)
                .any(|a| a == ["--correction-learning-upstream", "http://127.0.0.1:8888/v1"])
        );
        assert!(args.iter().all(|a| !a.contains("local-test-key")));
        let cfg: serde_yaml::Value =
            serde_yaml::from_str("correction_learning_api_key: local-test-key").unwrap();
        assert_eq!(
            super::correction_learning_api_key(Some(&cfg)),
            Some("local-test-key")
        );
        let blank: serde_yaml::Value = serde_yaml::from_str(
            "correction_learning_upstream: ''\ncorrection_learning_model: ''\ncorrection_learning_api_key: ''\n",
        )
        .unwrap();
        let blank_args = system_cli_args("pilot", Some(&blank), None);
        assert!(
            !blank_args
                .iter()
                .any(|arg| arg == "--correction-learning-upstream"
                    || arg == "--correction-learning-model")
        );
        assert!(super::correction_learning_api_key(Some(&blank)).is_none());
        for yaml in ["{}", "correction_learning: false"] {
            assert!(
                !pilot_args(yaml)
                    .iter()
                    .any(|a| a == "--correction-learning")
            );
        }
    }
}

/// Whether a package lacks its build stamp. A `SKILL.md` has nothing to build.
fn needs_build_first(pkg_path: &Path, manifest_override: Option<&str>) -> bool {
    !super::build::build_stamp_path(pkg_path).exists()
        && !robonix_cli::manifest::detect_manifest_path(pkg_path, manifest_override)
            .is_ok_and(|path| robonix_cli::manifest::is_skill_file(&path))
}

/// Boot-time prerequisites check:
///   - any url-remote package whose cache dir doesn't exist → warn,
///     clone it inline (so the user isn't blocked) and tell them to
///     run `rbnx build` for proper bring-up.
///   - any package whose `rbnx-build/.rbnx-built` sentinel is missing
///     → warn and run its build.sh inline.
///
/// Boot's job is to spawn and atlas-register; fetching and building
/// belong to `rbnx build`. We do the inline remediation here ONLY so
/// the user isn't stuck after a fresh clone with no build done — the
/// warnings are deliberately loud so the right path (build first,
/// then boot) stays visible.
fn check_prerequisites(
    deploy: &DeployManifest,
    cache_root: &Path,
    manifest_dir: &Path,
    robonix_source_path: Option<&Path>,
) -> Result<()> {
    use std::collections::BTreeMap;
    let packages = || {
        let packages = deploy.primitive.iter().chain(&deploy.service);
        packages.chain(&deploy.skill)
    };
    robonix_cli::manifest::ensure_one_source_per_clone(
        packages().filter_map(|e| Some((e.url.as_deref()?, e.branch.as_deref()))),
    )?;
    // value: (url, branch, manifest_override)
    let mut needs_clone: BTreeMap<String, (String, Option<String>, Option<String>)> =
        BTreeMap::new();
    // value: (pkg_path, manifest_override)
    let mut needs_build: BTreeMap<String, (PathBuf, Option<String>)> = BTreeMap::new();
    for entry in packages() {
        let pkg_path = match resolve_entry_path(entry, cache_root, manifest_dir) {
            Ok(p) => p,
            Err(_) => continue, // bad manifest entry; later steps will surface it
        };
        let name = if entry.name.is_empty() {
            pkg_path
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or("(unnamed)")
                .to_string()
        } else {
            entry.name.clone()
        };
        if !pkg_path.exists()
            && let Some(url) = entry.url.as_ref()
        {
            needs_clone.insert(
                name.clone(),
                (url.clone(), entry.branch.clone(), entry.manifest.clone()),
            );
            continue;
        }
        if needs_build_first(&pkg_path, entry.manifest.as_deref()) {
            needs_build.insert(name, (pkg_path, entry.manifest.clone()));
        }
    }

    // Non-builtin `system:` entries are packages too.  They are resolved
    // from the configured Robonix source tree rather than from an explicit
    // deployment `path:`, so the package loop above cannot see them.  Build
    // them during prerequisites just like primitive/service/skill packages;
    // otherwise `rbnx start` performs the build after spawn and the provider
    // registration timeout can kill a legitimate first build (Scene model
    // downloads are a common example).

    if let Some(source_root) = robonix_source_path {
        for (name, value) in &deploy.system {
            if is_builtin_system(name.as_str()) {
                continue;
            }
            let pkg_path = source_root.join("system").join(name);
            if !pkg_path.exists() {
                continue; // the later system-package loop reports optional packages
            }
            let (manifest_override, _) = robonix_cli::manifest::split_system_package_config(value)
                .with_context(|| format!("parse system/{name} package selector"))?;
            if needs_build_first(&pkg_path, manifest_override.as_deref()) {
                needs_build.insert(name.clone(), (pkg_path, manifest_override));
            }
        }
    }
    if needs_clone.is_empty() && needs_build.is_empty() {
        return Ok(());
    }
    output::boot_section("prerequisites");
    for (name, (url, branch, manifest_ov)) in &needs_clone {
        output::warning(&format!(
            "{name}: not in cache — `rbnx build` should run before `rbnx boot`. cloning inline."
        ));
        let dest = cache_root.join(repo_dir_name(url));
        std::fs::create_dir_all(cache_root)?;
        // Several entries may use one repository.
        if !dest.exists() {
            super::run_package::git_clone_with_retry(url, branch.as_deref(), &dest)?;
        }
        // Newly-cloned package needs a build too.
        if needs_build_first(&dest, manifest_ov.as_deref()) {
            needs_build.insert(name.clone(), (dest, manifest_ov.clone()));
        }
    }
    for (name, (pkg_path, manifest_ov)) in &needs_build {
        output::warning(&format!(
            "{name}: not built — `rbnx build` should run before `rbnx boot`. building inline."
        ));
        crate::cmd::build::build_local_package(pkg_path, false, manifest_ov.as_deref())
            .with_context(|| format!("inline build of {name} at {} failed", pkg_path.display()))?;
    }
    Ok(())
}

/// One package as it was actually found on disk when the deployment ran.
struct ResolvedPackage {
    name: String,
    /// What the manifest asked for.
    url: Option<String>,
    path: Option<String>,
    branch: Option<String>,
    /// What that resolved to.
    commit: Option<String>,
    dirty_digest: Option<String>,
}

/// `git rev-parse HEAD`, and a digest of the uncommitted changes if any.
///
/// Both are read from the checkout, not from the manifest: a manifest only ever
/// names a branch, and a branch is not a version. Returns `(None, None)` for
/// anything that is not a git checkout — a `path:` entry into the source tree
/// is versioned by whatever contains it.
///
/// A dirty tree gets a digest rather than a bare flag. `dirty: true` says the
/// commit is not the whole story; a digest says *which* not-the-whole-story,
/// so two machines claiming the same lock can be compared. This is the same
/// device the project's own reproducibility record uses for its overlays.
fn git_state(dir: &Path) -> (Option<String>, Option<String>) {
    let run = |args: &[&str]| -> Option<String> {
        std::process::Command::new("git")
            .args(args)
            .current_dir(dir)
            .output()
            .ok()
            .filter(|o| o.status.success())
            .map(|o| String::from_utf8_lossy(&o.stdout).to_string())
    };
    let head = run(&["rev-parse", "HEAD"])
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());
    if head.is_none() {
        return (None, None);
    }
    // Tracked edits and the list of untracked files, together: either alone
    // misses a way the checkout can differ from its commit.
    let status = run(&["status", "--porcelain"]).unwrap_or_default();
    if status.trim().is_empty() {
        return (head, None);
    }
    let diff = run(&["diff", "HEAD"]).unwrap_or_default();
    let mut hasher = Sha256::new();
    hasher.update(status.as_bytes());
    hasher.update(diff.as_bytes());
    (head, Some(format!("sha256:{:x}", hasher.finalize())))
}

/// Write `rbnx-boot/deployment.lock`: what this run actually used.
///
/// Shaped after the lockfiles that had to solve this already. From
/// `flake.lock`, the split between what was asked for and what it resolved to:
/// a branch is the request, a commit is the answer, and conflating them is the
/// bug this file exists to expose. From `Cargo.lock` and `package-lock.json`, a
/// format version, so the file can change without a reader guessing. From all
/// three, determinism: entries sorted, no timestamp, so the file changes when
/// the deployment changes and not when it merely ran again — a lock that
/// rewrites itself on every boot is one nobody reads a diff of.
///
/// Written, not enforced. A deployment was found three commits behind its
/// branch with uncommitted edits on top and no artifact of the run said so.
/// This is that artifact; refusing to boot on a moved branch is a separate
/// decision that needs a fetch and a policy.
fn write_lockfile(deploy: &DeployManifest, cache_root: &Path, manifest_dir: &Path) {
    let mut rows: Vec<ResolvedPackage> = Vec::new();
    for entry in deploy
        .primitive
        .iter()
        .chain(deploy.service.iter())
        .chain(deploy.skill.iter())
    {
        let Ok(pkg_path) = resolve_entry_path(entry, cache_root, manifest_dir) else {
            continue;
        };
        if !pkg_path.exists() {
            continue;
        }
        let (commit, dirty_digest) = git_state(&pkg_path);
        rows.push(ResolvedPackage {
            name: if entry.name.is_empty() {
                pkg_path
                    .file_name()
                    .and_then(|n| n.to_str())
                    .unwrap_or("(unnamed)")
                    .to_string()
            } else {
                entry.name.clone()
            },
            url: entry.url.clone(),
            path: entry.path.clone(),
            branch: entry.branch.clone(),
            commit,
            dirty_digest,
        });
    }
    // Deterministic order: the file is meant to be diffed.
    rows.sort_by(|a, b| a.name.cmp(&b.name));

    for row in rows.iter().filter(|r| r.dirty_digest.is_some()) {
        output::warning(&format!(
            "{}: the cached checkout has uncommitted changes — this run is not \
             reproducible from its branch alone",
            row.name
        ));
    }

    let mut out = String::from(
        "# Generated by `rbnx boot`. Do not edit.\n\
         #\n\
         # `original` is what the manifest asked for, `locked` is what that\n\
         # resolved to on this machine. A manifest pins packages by branch and a\n\
         # cache is cloned once, so the two are not the same thing and only this\n\
         # file records the second.\n\
         version: 1\n\
         packages:\n",
    );
    for row in &rows {
        out.push_str(&format!("  - name: {}\n    original:\n", row.name));
        if let Some(u) = &row.url {
            out.push_str(&format!("      url: {u}\n"));
        }
        if let Some(p) = &row.path {
            out.push_str(&format!("      path: {p}\n"));
        }
        if let Some(b) = &row.branch {
            out.push_str(&format!("      branch: {b}\n"));
        }
        out.push_str("    locked:\n");
        match &row.commit {
            Some(c) => out.push_str(&format!("      commit: {c}\n")),
            None => out.push_str("      commit: null    # not a git checkout\n"),
        }
        if let Some(d) = &row.dirty_digest {
            out.push_str(&format!("      dirty: true\n      dirty_digest: {d}\n"));
        }
    }

    let path = manifest_dir.join("rbnx-boot").join("deployment.lock");
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    // Only rewrite when something changed, so the file's mtime means something
    // and a boot that changed nothing leaves no diff.
    if std::fs::read_to_string(&path).ok().as_deref() == Some(out.as_str()) {
        return;
    }
    if let Err(e) = std::fs::write(&path, out) {
        output::warning(&format!("could not write {}: {e}", path.display()));
    }
}

/// Apply top-level deployment variables, then expand every scalar in the
/// manifest. Build and boot share this preparation path so package locations,
/// target-manifest selectors, system settings, and package config all resolve
/// against the same environment.
pub(super) fn prepare_manifest(
    root: serde_yaml::Value,
    robonix_source_path: Option<&Path>,
) -> Result<serde_yaml::Value> {
    let (prepared, skipped) =
        robonix_cli::manifest::prepare_deployment_manifest_with_skips(root, robonix_source_path)?;
    for entry in skipped {
        output::boot_skip(&entry, "disabled");
    }
    robonix_cli::manifest::validate_deployment_instance_names(&prepared)?;
    Ok(prepared)
}

/// Make sure `system.soma` exists in the manifest map as a mapping,
/// and resolve any relative file paths inside it against `manifest_dir`.
///
/// v2 soma has four flat config keys — `atlas_endpoint`, `listen`,
/// `provider_id`, `robot_yaml` — and rbnx forwards them via CLI.
///
/// This helper handles the two "soma implied but not spelled out"
/// manifest patterns:
///   * `system.soma:` with no body — a bare tag or null.
///   * no `system.soma:` at all, but `primitive:` / `skill:` present.
///
/// In both cases we promote / insert an empty mapping so the rest of
/// deploy.rs (system_cli_args, the builtin loop, the stage 2 pipe)
/// sees a populated entry. Existing operator-supplied values are
/// NEVER overwritten.
///
/// It also normalises the two path-valued fields inside `system.soma`
/// — `robot_yaml` and `config` — from possibly relative to always
/// absolute. rbnx passes both straight through to `robonix-soma` as
/// CLI flags without chdir-ing, and soma itself only resolves paths
/// relative to its `--config` file's parent dir (not the manifest's
/// dir), so any relative value written by the operator has to be
/// pinned here or soma will try to open it from its own cwd — which
/// on systemd-launched Jetsons is `/`, producing errors like
/// `read Soma config '/soma_config.local.yaml' … No such file`.
///
/// Semantics: if the value is absolute it is left untouched (operator
/// escape hatch for bind-mounts, /opt paths, etc.); if it's relative
/// (including bare filenames like `soma.yaml`) it is joined onto the
/// manifest's own directory. Non-string values are ignored — malformed
/// manifests will surface the type mismatch at soma CLI parse time
/// rather than being silently rewritten here.
///
/// `robot_yaml` auto-injection: soma refuses to boot without a
/// `--robot-yaml` — it needs the robot description before it can
/// spawn any primitive in stage 1. Previously we left this to the
/// operator, but the failure mode ("missing robot_yaml" → soma exits
/// → rbnx sits in `wait_for_soma_stage1` for the full 180s timeout
/// before reporting failure) is disproportionately painful for a
/// missing default. So: if the operator hasn't set `robot_yaml` and
/// a file literally named `soma.yaml` sits next to the manifest, we
/// inject that path. If neither is present, we leave the slot empty
/// — soma will bail on config parse with a clear error, and the
/// stage-1 waiter (see `wait_for_soma_stage1`) will surface soma's
/// early exit instead of waiting for the timeout. Operators who
/// want a different name still just set `robot_yaml:` explicitly.
fn ensure_soma_defaults(
    system: &mut HashMap<String, serde_yaml::Value>,
    manifest_dir: &Path,
    manifest_path: &Path,
) {
    use serde_yaml::{Mapping, Value};
    let entry = system
        .entry("soma".to_string())
        .or_insert_with(|| Value::Mapping(Mapping::new()));
    // Promote a non-mapping value (`soma: ~`, `soma: true`, ...) to an
    // empty mapping so operators who wrote `soma:` with no body get a
    // usable slot rather than a parse-time surprise.
    if !entry.is_mapping() {
        *entry = Value::Mapping(Mapping::new());
    }
    let map = entry
        .as_mapping_mut()
        .expect("promoted to mapping just above");

    // Soma launches primitive and skill packages itself. It therefore must
    // read the exact deployment file selected by `rbnx boot -f`, not infer a
    // sibling default manifest from robot_yaml. This is intentionally owned
    // by the boot command: a stale manifest-local value must not make rbnx
    // build one profile while Soma starts another.
    map.insert(
        Value::String("deployment_manifest".to_string()),
        Value::String(manifest_path.to_string_lossy().into_owned()),
    );

    // Auto-inject `robot_yaml: <manifest_dir>/soma.yaml` when the
    // operator didn't set it AND the file exists. We check for the
    // key's presence-and-non-emptiness rather than presence alone so
    // an unset `${ROBOT_YAML}` (which manifest preparation turns into
    // "") still triggers the sidecar lookup. Missing sidecar → leave
    // absent (soma's own config-resolve error is the right signal;
    // stage-1 waiter surfaces the early exit fast).
    let robot_yaml_key = Value::String("robot_yaml".to_string());
    let robot_yaml_missing = match map.get(&robot_yaml_key) {
        None => true,
        Some(Value::Null) => true,
        Some(Value::String(s)) if s.is_empty() => true,
        _ => false,
    };
    if robot_yaml_missing {
        let sidecar = manifest_dir.join("soma.yaml");
        if sidecar.is_file() {
            map.insert(
                robot_yaml_key,
                Value::String(sidecar.to_string_lossy().into_owned()),
            );
        }
    }

    for key in ["robot_yaml", "deployment_manifest", "config"] {
        let k = Value::String(key.to_string());
        let Some(v) = map.get_mut(&k) else { continue };
        let Some(s) = v.as_str() else { continue };
        // Empty string usually means "${SOME_UNSET_VAR}" got expanded
        // away by manifest preparation. Don't paper over that by turning
        // it into `manifest_dir/` — leave it empty so soma's own
        // "read Soma config '' … No such file" error still fires and
        // the operator gets a signal instead of a mystery success.
        if s.is_empty() {
            continue;
        }
        let p = Path::new(s);
        if p.is_absolute() {
            continue;
        }
        let joined = manifest_dir.join(p);
        *v = Value::String(joined.to_string_lossy().into_owned());
    }
}

fn resolve_executor_rule_paths(
    system: &mut HashMap<String, serde_yaml::Value>,
    manifest_dir: &Path,
) {
    let Some(executor) = system
        .get_mut("executor")
        .and_then(serde_yaml::Value::as_mapping_mut)
    else {
        return;
    };
    for key in ["sentinel_rules", "sentinel_rules_seed"] {
        let yaml_key = serde_yaml::Value::String(key.to_owned());
        let Some(path) = executor
            .get(&yaml_key)
            .and_then(serde_yaml::Value::as_str)
            .map(str::trim)
            .filter(|path| !path.is_empty())
            .map(PathBuf::from)
        else {
            continue;
        };
        if path.is_relative() {
            executor.insert(
                yaml_key,
                serde_yaml::Value::String(manifest_dir.join(path).to_string_lossy().into_owned()),
            );
        }
    }
}

// ── child-process helpers ───────────────────────────────────────────────

struct Spawned {
    name: String,
    /// "system_builtin" | "system_package" | "primitive" | "service"
    kind: String,
    child: Child,
    pid: u32,
    /// Process group id. Each child is spawned with `process_group(0)` so
    /// it becomes the leader of a new PGID == its own PID.
    pgid: u32,
    provider_id: Option<String>,
    driver_contract: Option<String>,
    /// Lifecycle contract selected by this package's exact manifest. Builtin
    /// system processes are not package-managed and leave this unset.
    expected_driver_contract: Option<String>,
    /// True only for an explicit legacy selection, permitting a current shared
    /// runtime Driver while the manifest is migrated.
    allow_shared_driver_upgrade: bool,
    /// Manifest transport comparison for package-managed processes.
    transport_check: Option<CapabilityTransportCheck>,
    config_json: Option<String>,
    package_dir: Option<PathBuf>,
    stop: Option<String>,
}

fn log_path(log_dir: &Path, name: &str) -> PathBuf {
    // `name` is the provider_id — the exact Scribe tag, so `<name>.log` is the
    // real file rbnx should point at. No name mangling.
    log_dir.join(format!("{name}.log"))
}

fn apply_pilot_catalog_env(cmd: &mut Command, catalog: &CatalogInfo) {
    let key_envs = std::env::var("ROBONIX_LLM_KEY_ENVS").unwrap_or_default();
    let mut allowed: HashSet<&str> =
        include_str!("../../../../pylib/robonix-api/robonix_api/llm/runtime_env.txt")
            .split_whitespace()
            .chain(key_envs.split(',').filter(|name| !name.is_empty()))
            .collect();
    // A key travels only with the endpoint it belongs to, so one component's
    // credential does not reach another.
    for (endpoint, key) in [
        ("VLM_BASE_URL", "VLM_API_KEY"),
        ("MEMGRAPH_LLM_BASE_URL", "MEMGRAPH_LLM_API_KEY"),
    ] {
        if std::env::var_os(endpoint).is_some_and(|value| !value.is_empty()) {
            allowed.insert(key);
        }
    }
    // An explicit Pilot key can override a catalog entry's credential.
    if std::env::var("ROBONIX_VLM_API_KEY")
        .ok()
        .is_some_and(|key| {
            !key.is_empty()
                && catalog
                    .pilot
                    .as_ref()
                    .is_some_and(|pilot| pilot.api_key == key)
        })
    {
        allowed.insert("ROBONIX_VLM_API_KEY");
    }
    cmd.env_clear().envs(
        std::env::vars_os()
            .filter(|(name, _)| name.to_str().is_some_and(|name| allowed.contains(name))),
    );
}

#[allow(clippy::too_many_arguments)]
async fn spawn_system_binary(
    log_dir: &Path,
    session_dir: &Path,
    name: &str,
    bin: &str,
    args: &[String],
    catalog: Option<&CatalogInfo>,
    bootstrap_password: Option<&std::ffi::OsStr>,
    config: Option<&serde_yaml::Value>,
) -> Result<Spawned> {
    // Run the installed binary directly.  Stdout / stderr are piped
    // through Scribe (tag = binary name, e.g. "executor") so nothing
    // escapes to the terminal.  Structured logs from within the binary
    // also go through Scribe via the `log` facade auto-init.
    let mut cmd = Command::new(bin);
    if name == "keystone"
        && let Some(password) = bootstrap_password
    {
        cmd.env(KEYSTONE_BOOTSTRAP_PASSWORD_ENV, password);
    }
    for a in args {
        cmd.arg(a);
    }
    if name == "pilot"
        && let Some(catalog) = catalog
    {
        apply_pilot_catalog_env(&mut cmd, catalog);
    }
    if name == "pilot"
        && let Some(key) = correction_learning_api_key(config)
    {
        cmd.env("ROBONIX_PILOT_CORRECTION_LEARNING_API_KEY", key);
    }
    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .env("SCRIBE_LOG_DIR", log_dir)
        .env("ROBONIX_SESSION_DIR", session_dir)
        .process_group(0);
    let mut child = cmd.spawn().with_context(|| {
        format!(
            "failed to spawn system binary `{bin}` — is it installed (try `make install` from the rust/ workspace)?"
        )
    })?;
    let pid = child
        .id()
        .ok_or_else(|| anyhow::anyhow!("spawned `{bin}` but it had no pid"))?;

    // Pipe stdout / stderr into Scribe so raw println!/eprintln! from the
    // binary are captured alongside its structured logs.
    let stdout = child.stdout.take().expect("stdout not piped");
    let stderr = child.stderr.take().expect("stderr not piped");
    let tag_out = name.to_string();
    let tag_err = name.to_string();
    tokio::spawn(async move {
        let reader = tokio::io::BufReader::new(stdout);
        let mut lines = reader.lines();
        while let Ok(Some(line)) = lines.next_line().await {
            scribe::ingest(&tag_out, &line);
        }
    });
    tokio::spawn(async move {
        let reader = tokio::io::BufReader::new(stderr);
        let mut lines = reader.lines();
        while let Ok(Some(line)) = lines.next_line().await {
            // stderr is not always errors — Python logging defaults to
            // stderr for INFO too.  Use `info` to avoid misrepresenting
            // the actual severity.
            scribe::ingest(&tag_err, &line);
        }
    });
    // Salient detail per builtin: port + role, redact long flag soup
    // (--capabilities path lists, --vlm-api-key, …). Full args are
    // available in the log file; the boot line stays terse so users
    // can scan the bring-up sequence at a glance.
    let detail = system_boot_detail(name, args, catalog);
    output::boot_ok(name, &detail);
    Ok(Spawned {
        name: name.to_string(),
        kind: "system_builtin".to_string(),
        child,
        pid,
        pgid: pid,
        provider_id: None,
        driver_contract: None,
        expected_driver_contract: None,
        allow_shared_driver_upgrade: false,
        transport_check: None,
        config_json: None,
        package_dir: None,
        stop: None,
    })
}

/// Fixed fd number rbnx exports as `ROBONIX_SOMA_STAGE_FD` in soma's
/// environment. Any fd ≥ 3 works — we pick 3 because it's the first
/// non-stdio slot, which keeps `ls /proc/<soma>/fd` readable at a
/// glance. Soma reads the trigger line, then closes it.
const SOMA_STAGE_FD: RawFd = 3;

/// Spawn soma with an inherited pipe on `SOMA_STAGE_FD`. The parent
/// keeps the write end and later writes `stage2\n` to it (see
/// `write_stage2_trigger` below). Layered on `spawn_system_binary`'s
/// stdio+scribe pattern but adds:
///   * pipe() to create the trigger channel
///   * pre_exec dup2 to move the child's end onto SOMA_STAGE_FD
///     (the natural fd from pipe() is unpredictable — some later
///     lib open() call could grab it — so we pin it to a known
///     number)
///   * ROBONIX_SOMA_STAGE_FD env so soma finds it
///   * close-on-exec cleared on the child fd (dup2 clears it by
///     default, which is what we want)
///
/// Returns the Spawned handle and the parent's write-end File. Drop
/// the File to close the pipe (soma sees EOF and continues without
/// stage 2 — matches the `no fd` env-absent path).
async fn spawn_soma_binary(
    log_dir: &Path,
    name: &str,
    bin: &str,
    args: &[String],
) -> Result<(Spawned, std::fs::File)> {
    use std::os::fd::{AsRawFd, IntoRawFd, OwnedFd};

    // Create the trigger pipe. Parent owns the write end for the
    // lifetime of the boot; child inherits the read end. We keep
    // the OwnedFd wrappers so an early error path drops the fds
    // rather than leaking them.
    let (read_fd, write_fd): (OwnedFd, OwnedFd) =
        nix::unistd::pipe().context("pipe() for soma stage-2 trigger")?;
    let child_raw = read_fd.as_raw_fd();

    // tokio::process::Command is a thin wrapper over std::process,
    // but pre_exec lives on the std side. We prime the std Command
    // via .as_std_mut() below.
    let mut cmd = Command::new(bin);
    for a in args {
        cmd.arg(a);
    }
    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .env("SCRIBE_LOG_DIR", log_dir)
        .env("ROBONIX_SOMA_STAGE_FD", SOMA_STAGE_FD.to_string())
        .process_group(0);

    // Hand the child's raw read fd into the closure. We can NOT let
    // `read_fd` (the OwnedFd) run its Drop in the parent before the
    // child inherits it — that would close the fd. Move ownership
    // into the closure and leak/consume it there.
    let read_owned = read_fd; // captured
    let child_target = SOMA_STAGE_FD;
    // Safety: pre_exec runs in the forked child before exec. Only
    // async-signal-safe syscalls are permitted; dup2 and close are
    // both on that list.
    unsafe {
        cmd.pre_exec(move || {
            // dup2(oldfd, newfd) atomically closes newfd (if open)
            // and duplicates oldfd onto it. The new fd has
            // CLOEXEC=0 by default, which is what we want (soma
            // needs to see it after exec).
            let old = read_owned.as_raw_fd();
            if old != child_target {
                let ret = libc_dup2(old, child_target);
                if ret < 0 {
                    return Err(std::io::Error::last_os_error());
                }
                // Original fd number is no longer needed in the
                // child; close it so it doesn't linger.
                let _ = libc_close(old);
            }
            Ok(())
        });
    }

    let mut child = cmd.spawn().with_context(|| {
        format!(
            "failed to spawn system binary `{bin}` — is it installed (try `make install` from the rust/ workspace)?"
        )
    })?;
    let pid = child
        .id()
        .ok_or_else(|| anyhow::anyhow!("spawned `{bin}` but it had no pid"))?;

    // fork() + our pre_exec dup2 have run; the child has its own
    // copy on fd 3 and the fork copy of read_owned (whatever number
    // pipe() picked). The parent's read_owned has been consumed by
    // the closure — the value inside the parent process is a dead
    // OwnedFd shell that will drop at the end of pre_exec's scope.
    // Nothing left to close on this side; child_raw is only used
    // for the debug/log line below.
    let _ = child_raw;

    // Turn the parent's write-end OwnedFd into a std File so the
    // caller can write! into it. into_raw_fd releases ownership;
    // File::from_raw_fd takes it back.
    let write_raw = write_fd.into_raw_fd();
    // Safety: write_raw is a valid, open, owned fd we just released
    // from OwnedFd — we're transferring ownership one hop over.
    let writer = unsafe { <std::fs::File as std::os::fd::FromRawFd>::from_raw_fd(write_raw) };

    // Pipe stdout / stderr into Scribe. (Same pattern as
    // spawn_system_binary — kept inline rather than extracted so
    // both call sites stay readable.)
    let stdout = child.stdout.take().expect("stdout not piped");
    let stderr = child.stderr.take().expect("stderr not piped");
    let tag_out = name.to_string();
    let tag_err = name.to_string();
    tokio::spawn(async move {
        let reader = tokio::io::BufReader::new(stdout);
        let mut lines = reader.lines();
        while let Ok(Some(line)) = lines.next_line().await {
            scribe::ingest(&tag_out, &line);
        }
    });
    tokio::spawn(async move {
        let reader = tokio::io::BufReader::new(stderr);
        let mut lines = reader.lines();
        while let Ok(Some(line)) = lines.next_line().await {
            scribe::ingest(&tag_err, &line);
        }
    });

    let detail = system_boot_detail(name, args, None);
    output::boot_ok(name, &detail);
    Ok((
        Spawned {
            name: name.to_string(),
            kind: "system_builtin".to_string(),
            child,
            pid,
            pgid: pid,
            provider_id: None,
            driver_contract: None,
            expected_driver_contract: None,
            allow_shared_driver_upgrade: false,
            transport_check: None,
            config_json: None,
            package_dir: None,
            stop: None,
        },
        writer,
    ))
}

// Local libc thunks to avoid pulling libc as a direct dep — nix
// exposes these via `nix::unistd::dup2` / `close`, but we need
// async-signal-safety inside pre_exec and can't rely on nix's
// wrappers not allocating on the error path. Raw syscalls are the
// safe choice.
unsafe extern "C" {
    fn dup2(oldfd: i32, newfd: i32) -> i32;
    fn close(fd: i32) -> i32;
}
#[inline]
fn libc_dup2(oldfd: RawFd, newfd: RawFd) -> i32 {
    unsafe { dup2(oldfd, newfd) }
}
#[inline]
fn libc_close(fd: RawFd) -> i32 {
    unsafe { close(fd) }
}

struct PackageSpawnEnv<'a> {
    log_dir: &'a Path,
    cache_root: &'a Path,
    instances_dir: &'a Path,
    manifest_dir: &'a Path,
    atlas_endpoint: &'a str,
}

async fn spawn_package(
    component: &str,
    entry: &PackageEntry,
    env: &PackageSpawnEnv<'_>,
) -> Result<Spawned> {
    let pkg_path = resolve_entry_path(entry, env.cache_root, env.manifest_dir)?;
    let pkg_path = pkg_path
        .canonicalize()
        .with_context(|| format!("package path not found: {}", pkg_path.display()))?;

    let name = entry.instance_name(&pkg_path);
    let package_manifest =
        robonix_cli::manifest::detect_and_load(&pkg_path, entry.manifest.as_deref())
            .with_context(|| format!("load package manifest for {}", pkg_path.display()))?;
    package_manifest.manifest.validate_and_summarize()?;
    let explicit_driver_contract = package_manifest
        .manifest
        .explicit_lifecycle_driver_contract()?;
    let allow_shared_driver_upgrade = explicit_driver_contract.is_some_and(|contract| {
        contract != robonix_cli::manifest::SHARED_LIFECYCLE_DRIVER_CONTRACT
    });
    let expected_driver_contract = Some(
        package_manifest
            .manifest
            .selected_lifecycle_driver_contract()?
            .to_string(),
    );
    let stop = package_manifest.manifest.stop.trim().to_string();
    let stop = if stop.is_empty() { None } else { Some(stop) };
    // Scribe tag + log-file stem = the provider_id (`entry.name`) verbatim.
    // provider_id is unique per deploy (atlas enforces it), so no kind prefix
    // is needed for disambiguation — `rbnx logs -t <provider_id>` and the file
    // `<provider_id>.log` both key on the same name the user wrote.
    let log_name = name.clone();

    // Write this instance's config to disk for boot's own bookkeeping
    // (debugging via `cat <instances>/<name>.json`, post-mortem
    // inspection). Boot itself reads `entry.config` in-memory and
    // pushes it via Driver(CMD_INIT, config_json) — see call_driver_cmd
    // below. The provider process MUST NOT see this path; we do not export
    // it as an env var to the spawned `rbnx start`.
    let cfg_json = serde_json::to_value(&entry.config).unwrap_or(serde_json::Value::Null);
    let cfg_pretty = serde_json::to_string_pretty(&cfg_json).unwrap_or_else(|_| "{}".into());
    let cfg_file = env.instances_dir.join(format!("{name}.json"));
    std::fs::write(&cfg_file, &cfg_pretty)
        .with_context(|| format!("failed to write {}", cfg_file.display()))?;

    // Spawn `rbnx start -p <pkg>` via the currently-running rbnx binary
    // itself — i.e. argv[0] of the deploy process. This way deploy doesn't
    // need a cargo workspace on disk and version-skew is impossible.
    // Stdout / stderr are piped through Scribe (tag = log_name, e.g.
    // "service_mapping") so boot-time display stays clean.
    let rbnx_bin = std::env::current_exe()
        .context("could not resolve current rbnx binary path for `start` re-exec")?;
    // Per v0.1 layering: do NOT pass the config file path to the
    // spawned `rbnx start` (which would propagate to the provider process
    // env). rbnx boot itself drives Driver(CMD_INIT, config_json) over
    // gRPC after the provider registers (see `call_driver_cmd` below). The
    // cfg_file on disk is for boot's own use — we read it back via
    // `entry.config` higher in this module — and atlas-side bookkeeping;
    // the provider never sees it.
    let _ = &cfg_file; // kept for debug / inspection; not exported
    // Tell the provider which atlas to register with — derived from the
    // manifest's `system.atlas.listen`, NOT the hard default 127.0.0.1:50051.
    // Without this an alt-port deploy (e.g. an isolated CI run) leaves every
    // provider dialing 50051 and failing to register. A bind-all listen
    // (0.0.0.0) is rewritten to a dialable loopback for the provider; an
    // in-container driver further overrides this via ROBONIX_SIM_ATLAS.
    let provider_atlas = env.atlas_endpoint.replacen("0.0.0.0", "127.0.0.1", 1);
    let mut cmd = Command::new(&rbnx_bin);
    cmd.arg("start")
        .arg("-p")
        .arg(pkg_path.as_os_str())
        .arg("--endpoint")
        .arg(&provider_atlas)
        .env("RBNX_INSTANCE_NAME", &name)
        .env("RBNX_INVOCATION_CWD", env.manifest_dir)
        // `rbnx start` must keep its package shell in this group.  Otherwise
        // ProcessManager creates a nested PGID and boot's failure teardown
        // kills only the wrapper, leaving the real package process orphaned.
        .env("RBNX_DEPLOY_MANAGED", "1")
        .env("SCRIBE_LOG_DIR", env.log_dir)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .process_group(0);
    // Per-deployment-target package manifest selector (deploy entry's
    // `manifest:` field) — `rbnx start` loads this file instead of the
    // default package_manifest.yaml so the right start path runs.
    if let Some(m) = entry.manifest.as_deref() {
        cmd.arg("--manifest").arg(m);
    }
    // From this spawn to the return below there must be no `.await`. The
    // caller pushes the returned process into `children` in the same poll,
    // and a boot interrupted by SIGINT/SIGTERM drops the bring-up future only
    // at an await point; so a process exists only once it is in `children`,
    // where the interrupted-boot teardown stops it. An await added here would
    // reopen the gap this closes, and nothing would flag it. A Drop guard on
    // `Spawned` that kills its process group would not depend on this. If
    // rbnx itself is killed (SIGKILL) or crashes, no teardown runs at all and
    // the package outlives it; that needs the child to watch its parent
    // (PR_SET_PDEATHSIG), which this does not do.
    let mut child = cmd.spawn().with_context(|| {
        format!(
            "failed to spawn package {name} via `{} start`",
            rbnx_bin.display()
        )
    })?;
    let pid = child
        .id()
        .ok_or_else(|| anyhow::anyhow!("spawned package '{name}' but it had no pid"))?;

    // Pipe stdout / stderr into Scribe — tag = provider_id, so the file is
    // `<provider_id>.log` (e.g. "mapping.log").
    let stdout = child.stdout.take().expect("stdout not piped");
    let stderr = child.stderr.take().expect("stderr not piped");
    let tag_out = log_name.clone();
    let tag_err = log_name.clone();
    tokio::spawn(async move {
        let reader = tokio::io::BufReader::new(stdout);
        let mut lines = reader.lines();
        while let Ok(Some(line)) = lines.next_line().await {
            scribe::ingest(&tag_out, &line);
        }
    });
    tokio::spawn(async move {
        let reader = tokio::io::BufReader::new(stderr);
        let mut lines = reader.lines();
        while let Ok(Some(line)) = lines.next_line().await {
            // stderr is not always errors — Python logging defaults to
            // stderr for INFO too.  Use `info` to avoid misrepresenting
            // the actual severity.
            scribe::ingest(&tag_err, &line);
        }
    });
    // No spawn line here — wait until provider registration and emit one
    // boot_ok with the provider_id so each component takes ONE line in the
    // boot log instead of three (spawn + waiting + registered).
    let kind = match component {
        "system" => "system_package",
        other => other,
    }
    .to_string();
    Ok(Spawned {
        name: log_name,
        kind,
        child,
        pid,
        pgid: pid,
        provider_id: None,
        driver_contract: None,
        expected_driver_contract,
        allow_shared_driver_upgrade,
        transport_check: Some(CapabilityTransportCheck::new(
            &name,
            &package_manifest.manifest,
        )),
        config_json: None,
        package_dir: Some(pkg_path),
        stop,
    })
}

// ── entry point ─────────────────────────────────────────────────────────

pub async fn execute(
    config: robonix_cli::Config,
    manifest_path: PathBuf,
    log_dir: Option<PathBuf>,
    skip_system: bool,
    no_update_check: bool,
    verbose: bool,
    bootstrap_password: Option<std::ffi::OsString>,
) -> Result<()> {
    output::set_boot_verbose(verbose);
    let manifest_path = manifest_path
        .canonicalize()
        .with_context(|| format!("manifest not found: {}", manifest_path.display()))?;
    let manifest_dir = manifest_path
        .parent()
        .context("manifest has no parent directory")?
        .to_path_buf();

    let raw = std::fs::read_to_string(&manifest_path)
        .with_context(|| format!("failed to read {}", manifest_path.display()))?;
    let root: serde_yaml::Value = serde_yaml::from_str(&raw)
        .with_context(|| format!("failed to parse {}", manifest_path.display()))?;
    let root = prepare_manifest(root, config.robonix_source_path.as_deref())
        .with_context(|| format!("failed to prepare {}", manifest_path.display()))?;
    let bootstrap_password = root["env"][KEYSTONE_BOOTSTRAP_PASSWORD_ENV]
        .as_str()
        .filter(|password| !password.is_empty())
        .map(std::ffi::OsString::from)
        .or(bootstrap_password);
    robonix_cli::manifest::validate_deployment_instance_names(&root).with_context(|| {
        format!(
            "invalid deployment identities in {}",
            manifest_path.display()
        )
    })?;
    let mut deploy: DeployManifest = serde_yaml::from_value(root)
        .with_context(|| format!("failed to decode {}", manifest_path.display()))?;
    // Banner + boot header FIRST, so the logo/version and what we're booting
    // lead the output — before the (possibly slow) remote freshness check.
    output::boot_banner();
    output::boot_start(
        if deploy.name.is_empty() {
            "robonix"
        } else {
            &deploy.name
        },
        &manifest_path.display().to_string(),
    );
    // Notice (non-fatal) if any cloned remote provider is behind upstream.
    // `--no-update-check` skips the per-package `git fetch` pass entirely.
    if !no_update_check {
        super::check_remotes::report_outdated(&manifest_path);
    }

    // Resolve the model catalog and Pilot's VLM settings before any component
    // is spawned. A broken catalog or an empty `${VLM_BASE_URL}` must fail
    // here, not after the primitives are already up.
    let starts_pilot = !skip_system && deploy.system.contains_key("pilot");
    let catalog = if let Some((path, source)) =
        resolve_model_catalog(deploy.model_catalog.as_deref(), &manifest_dir)
    {
        Some(
            validate_model_catalog(&path, source, &deploy.system, starts_pilot)
                .inspect_err(|error| output::boot_fail("pilot", &format!("{error:#}")))?,
        )
    } else {
        if starts_pilot {
            let args = system_cli_args("pilot", deploy.system.get("pilot"), None);
            resolve_pilot_config(&args)
                .inspect_err(|error| output::boot_fail("pilot", &format!("{error:#}")))
                .context("system/pilot")?;
        }
        None
    };

    // soma owns primitive + skill bring-up (see
    // docs/docs/architecture/deployment-and-startup.md). If the manifest
    // declares ANY primitive or skill, we MUST start a soma — otherwise those
    // packages are silently never spawned (boot looks "OK" because rbnx
    // got through atlas/executor/pilot, but the robot stays dead).
    //
    // Two manifest patterns we want to keep working without forcing
    // every existing deploy to add a `system.soma:` block:
    //   1. manifest has primitive/skill, no system.soma at all
    //      → inject a default soma block.
    //   2. manifest has system.soma but didn't set deployments / didn't
    //      set start_packages → fill in sane defaults (deployments =
    //      [this manifest's dir], start_packages = true).
    //
    // Both branches route through `ensure_soma_defaults` so the rest of
    // deploy.rs (spawning the soma binary in the builtin loop, sending
    // the stage 2 trigger after service: bring-up) just sees a
    // populated system.soma entry like any other.
    //
    // Existing operator-supplied values are NEVER overwritten — this
    // hole-fills, it does not override intent.
    //
    // We also run this whenever `system.soma` was explicitly declared,
    // even if there are no primitives/skills that would auto-imply
    // soma. Rationale: `ensure_soma_defaults` no longer just fills in
    // a mapping shell — it also resolves `robot_yaml` / `config`
    // relative paths against manifest_dir. An operator who writes
    // `system.soma: { config: soma_config.local.yaml }` on its own
    // deserves the same path-normalisation as the auto-injected case.
    let soma_declared = deploy.system.contains_key("soma");
    let soma_implied = !deploy.primitive.is_empty() || !deploy.skill.is_empty();
    if (soma_declared || soma_implied) && !skip_system {
        ensure_soma_defaults(&mut deploy.system, &manifest_dir, &manifest_path);
    }
    if !skip_system {
        resolve_executor_rule_paths(&mut deploy.system, &manifest_dir);
        validate_system_listen_plan(&deploy).context("invalid system listen plan")?;
    }

    let log_dir = log_dir.unwrap_or_else(|| manifest_dir.join("rbnx-boot").join("logs"));
    // Session state (Pilot transcripts) outlives the logs: boot clears old
    // log files, and `rbnx clean` keeps this directory unless asked.
    let session_dir = std::env::var_os("ROBONIX_SESSION_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| manifest_dir.join("rbnx-boot").join("sessions"));
    // Model usage records outlive the logs for the same reason; every child
    // inherits the variable, so set it once here. An existing value wins.
    let metrics_dir = std::env::var_os("ROBONIX_LLM_METRICS_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| manifest_dir.join("rbnx-boot").join("llm-metrics"));
    std::fs::create_dir_all(&metrics_dir)
        .with_context(|| format!("failed to create {}", metrics_dir.display()))?;
    // The CLI prepares and clears this directory before Scribe's first log
    // call. Do not remove files here: Scribe may already hold open handles.
    std::fs::create_dir_all(&log_dir)
        .with_context(|| format!("failed to create log dir {}", log_dir.display()))?;

    // SCRIBE_CONSOLE_LEVEL is set in main.rs before any scribe call.
    // Set SCRIBE_LOG_DIR so boot-time scribe messages (bootstrap,
    // child-process pipe forwarding) land in the deploy log dir rather
    // than the default ./logs.
    // Safety: called before any child spawns, no concurrent access.
    unsafe {
        std::env::set_var("SCRIBE_LOG_DIR", log_dir.as_os_str());
        std::env::set_var("ROBONIX_LLM_METRICS_DIR", metrics_dir.as_os_str());
    }
    scribe::info(
        "bootstrap",
        &format!(
            "booting {} from {}",
            if deploy.name.is_empty() {
                "robonix"
            } else {
                &deploy.name
            },
            manifest_path.display()
        ),
    );

    let cache_root = manifest_dir.join("rbnx-boot").join("cache");
    let instances_dir = manifest_dir.join("rbnx-boot").join("instances");
    std::fs::create_dir_all(&instances_dir)
        .with_context(|| format!("failed to create instances dir {}", instances_dir.display()))?;

    let mut children: Vec<Spawned> = Vec::new();
    let state_path = teardown::state_path(&manifest_dir);
    let boot_id = Uuid::new_v4().to_string();
    // Every wrapper and provider inherits this marker. Persisted teardown
    // verifies it against /proc before signalling a PGID, preventing stale
    // state from killing an unrelated process after PID reuse.
    unsafe { std::env::set_var("RBNX_BOOT_ID", &boot_id) };
    let boot_start_time_ticks = robonix_cli::launch::proc_start_time_ticks(std::process::id());
    let started_at_ms = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0);
    let atlas_endpoint = deploy
        .system
        .get("atlas")
        .and_then(|v| v.as_mapping())
        .and_then(|m| m.get(serde_yaml::Value::String("listen".into())))
        .and_then(|v| v.as_str())
        .unwrap_or("127.0.0.1:50051")
        .to_string();
    teardown::write_state(
        &state_path,
        &teardown::BootState {
            manifest_path: manifest_path.display().to_string(),
            boot_pid: std::process::id(),
            boot_start_time_ticks,
            boot_id: boot_id.clone(),
            started_at_ms,
            atlas_endpoint: atlas_endpoint.clone(),
            components: Vec::new(),
        },
    )?;
    super::boot_watchdog::spawn(
        &state_path,
        std::process::id(),
        boot_start_time_ticks,
        &boot_id,
    )?;
    let spawn_env = PackageSpawnEnv {
        log_dir: &log_dir,
        cache_root: &cache_root,
        instances_dir: &instances_dir,
        manifest_dir: &manifest_dir,
        atlas_endpoint: &atlas_endpoint,
    };

    // Boot is responsible for spawning + atlas registration ONLY.
    // Fetching (git clone of url-remote pkgs) and building are
    // `rbnx build`'s job. We just verify both have happened; if
    // not, warn loudly and remediate inline so the user isn't
    // stuck on a fresh clone.
    check_prerequisites(
        &deploy,
        &cache_root,
        &manifest_dir,
        config.robonix_source_path.as_deref(),
    )?;

    let link_count = inject_package_panels(
        &mut deploy,
        &cache_root,
        &manifest_dir,
        if skip_system {
            None
        } else {
            config.robonix_source_path.as_deref()
        },
    )
    .context("collect package panels")?;
    if link_count > 0 {
        scribe::info!("aggregated {link_count} package panel declaration(s) for Client Gateway");
    }

    // Record what this run is about to use, after the caches are settled and
    // before anything is spawned.
    write_lockfile(&deploy, &cache_root, &manifest_dir);

    // Install the SIGINT/SIGTERM handlers BEFORE bringup begins, not after.
    // Bringup takes many seconds (git, spawns, waiting for ACTIVE); a Ctrl-C
    // in that window used to hit the default disposition and kill rbnx
    // outright, orphaning every child already spawned. Racing the bringup
    // future against these streams lets us tear the partial stack down
    // instead. (SIGKILL can't be trapped — only SIGINT/SIGTERM.) The same
    // streams are reused for the post-boot idle wait further down.
    let mut sigint = signal(SignalKind::interrupt())?;
    let mut sigterm = signal(SignalKind::terminate())?;

    // Owns the parent side of the stage-2 trigger pipe (created inside
    // `spawn_soma_binary`, drained by `write_stage2_trigger`). Declared
    // outside `bringup` so it survives the async-block scope even
    // though we only assign into it from inside.
    let mut soma_stage_writer: Option<std::fs::File> = None;

    let bringup = async {
        if !skip_system {
            output::boot_section("system");
            // System Rust binaries: launched in atlas → executor → pilot order.
            // Each is fed CLI flags translated from `system.<name>:` block.
            // executor + pilot inherit `--atlas` from `system.atlas.listen`
            // unless they declare their own `atlas:` (rare).
            let atlas_listen = deploy
                .system
                .get("atlas")
                .and_then(|v| v.as_mapping())
                .and_then(|m| m.get(serde_yaml::Value::String("listen".into())))
                .and_then(|v| v.as_str())
                .map(str::to_string);
            let soma_listen = deploy
                .system
                .get("soma")
                .and_then(|v| v.as_mapping())
                .and_then(|m| m.get(serde_yaml::Value::String("listen".into())))
                .and_then(|v| v.as_str())
                .map(|s| s.replacen("0.0.0.0", "127.0.0.1", 1));
            // Atlas's contract registry walks every dir in
            // --capabilities at startup. We seed it with:
            //   1. <robonix_source>/capabilities — the global tree
            //   2. <pkg>/capabilities for every primitive/service/skill
            //      package whose source dir is on disk and contains a
            //      `capabilities/` subdir
            // Roots are merged in order; later wins on duplicate id, so
            // a package can re-declare a global contract for itself.
            // A manifest-level override `system.atlas.capabilities`
            // still wins via system_cli_args (clobbers the auto list).
            let mut atlas_caps_roots: Vec<String> = Vec::new();
            if let Some(root) = config.robonix_source_path.as_ref() {
                atlas_caps_roots.push(root.join("capabilities").to_string_lossy().into_owned());
            }
            for entry in deploy
                .primitive
                .iter()
                .chain(deploy.service.iter())
                .chain(deploy.skill.iter())
            {
                if let Ok(pkg_path) = resolve_entry_path(entry, &cache_root, &manifest_dir) {
                    let providers = pkg_path.join("capabilities");
                    if providers.is_dir() {
                        atlas_caps_roots.push(providers.to_string_lossy().into_owned());
                    }
                }
            }
            let atlas_caps_default: Option<String> = if atlas_caps_roots.is_empty() {
                None
            } else {
                Some(atlas_caps_roots.join(","))
            };
            let bin_map: &[(&str, &str)] = &[
                ("atlas", "robonix-atlas"),
                ("chronos", "robonix-chronos"),
                ("executor", "robonix-executor"),
                ("keystone", "robonix-keystone"),
                ("soma", "robonix-soma"),
                ("vitals", "robonix-vitals"),
                ("pilot", "robonix-pilot"),
                ("liaison", "robonix-liaison"),
            ];
            for (name, bin) in bin_map {
                if !deploy.system.contains_key(*name) {
                    continue;
                }
                let mut args =
                    system_cli_args(name, deploy.system.get(*name), atlas_listen.as_deref());
                if *name == "vitals"
                    && !args.iter().any(|arg| arg == "--soma-endpoint")
                    && let Some(endpoint) = soma_listen.as_ref()
                {
                    args.push("--soma-endpoint".into());
                    args.push(endpoint.clone());
                }
                if *name == "atlas"
                    && !args.iter().any(|a| a == "--capabilities")
                    && let Some(p) = atlas_caps_default.as_ref()
                {
                    args.push("--capabilities".into());
                    args.push(p.clone());
                }
                // Refuse to spawn if the listen port is already taken — without
                // this, the spawned binary silently dies on bind() failure but
                // boot keeps going against whoever already owns the port (often
                // a stale debug-build atlas/executor/etc from a prior aborted
                // run). The fallout is mysterious: register_capability hits an
                // atlas that doesn't have your takeover/state-push fixes,
                // endpoints route to dead orphan gRPC servers, …
                for listen in system_listens(name, deploy.system.get(*name))? {
                    if let Err(e) = port_is_free(&listen.address) {
                        output::boot_fail(
                            name,
                            &format!(
                                "listen address '{}' is taken: {e:#}. \
                                      Stop the running process (try `bash sim/stop.sh` \
                                      or `pkill -f robonix-{name}`) and retry.",
                                listen.address
                            ),
                        );
                        anyhow::bail!(
                            "system/{name}.{}: listen address '{}' is already in use; \
                             refusing to spawn (would shadow the existing process)",
                            listen.field,
                            listen.address,
                        );
                    }
                }

                let sp = if *name == "soma" {
                    // soma needs an inherited pipe fd for the stage-2
                    // trigger. Everything else uses the plain spawn path.
                    let (sp, writer) = spawn_soma_binary(&log_dir, name, bin, &args).await?;
                    soma_stage_writer = Some(writer);
                    sp
                } else {
                    spawn_system_binary(
                        &log_dir,
                        &session_dir,
                        name,
                        bin,
                        &args,
                        catalog.as_ref(),
                        bootstrap_password.as_deref(),
                        deploy.system.get(*name),
                    )
                    .await?
                };
                children.push(sp);
                persist_state(
                    &state_path,
                    &manifest_path,
                    &atlas_endpoint,
                    started_at_ms,
                    &children,
                );
                tokio::time::sleep(Duration::from_millis(1500)).await;
                if *name == "soma" {
                    if !deploy.primitive.is_empty() {
                        output::boot_section("primitive");
                        if output::boot_verbose() {
                            for entry in &deploy.primitive {
                                output::boot_wait(&entry.name, "waiting for registration");
                            }
                        }
                    }
                    let mut stage1_atlas = AtlasClient::connect_with_retry(
                        &atlas_endpoint,
                        20,
                        Duration::from_millis(500),
                    )
                    .await
                    .with_context(|| {
                        format!("connect to atlas at '{atlas_endpoint}' for primitive readiness")
                    })?;
                    // We just pushed the soma `Spawned` above; grab a
                    // mutable borrow on its Child so the stage-1 waiter
                    // can `try_wait()` per tick. Without this the waiter
                    // sits for the full SOMA_STAGE1_TIMEOUT even when
                    // soma exited immediately (e.g. `missing robot_yaml`
                    // config error). The unwrap is safe: we just pushed.
                    let soma_child = &mut children
                        .last_mut()
                        .expect("soma Spawned pushed above")
                        .child;
                    let mut transport_checks = load_transport_checks(&deploy.primitive, &spawn_env);
                    wait_for_soma_stage1(
                        &mut stage1_atlas,
                        &deploy
                            .primitive
                            .iter()
                            .map(|entry| entry.name.clone())
                            .collect::<Vec<_>>(),
                        soma_child,
                        &log_dir,
                        &mut transport_checks,
                    )
                    .await?;

                    // soma just finished stage 1 (all primitives ACTIVE). The
                    // next thing the operator sees on this terminal is the
                    // remaining builtins (pilot, liaison — whichever come
                    // after soma in `bin_map`) followed by the non-builtin
                    // `system:` entries loop below (memory / scene / speech
                    // / …). Both cohorts are *system services*, NOT
                    // primitives, but without a fresh section header they
                    // visually chain onto the "primitive" header just above
                    // and readers routinely mistake pilot for a primitive
                    // — the exact confusion this header exists to prevent.
                    //
                    // Only emit the header if there's actually something
                    // downstream to label. Concretely: at least one builtin
                    // ordered after soma in `bin_map` is declared in the
                    // manifest, OR the manifest has any non-builtin
                    // `system:` key that will run in the loop after this
                    // for-loop finishes. Otherwise (e.g. an atlas-executor-
                    // soma-only deploy) skip the header — dangling section
                    // titles with nothing under them are worse than none.
                    let builtin_after_soma = bin_map
                        .iter()
                        .skip_while(|(n, _)| *n != "soma")
                        .skip(1) // drop soma itself
                        .any(|(n, _)| deploy.system.contains_key(*n));
                    let has_non_builtin_system = deploy
                        .system
                        .keys()
                        .any(|k| !bin_map.iter().any(|(n, _)| n == k));
                    if builtin_after_soma || has_non_builtin_system {
                        output::boot_section("system");
                    }
                }
            }
        } else {
            output::sub_step("Skipping system bring-up (--skip-system)");
        }

        // Connect to atlas once; reuse for every primitive/service init dance.
        let mut atlas =
            AtlasClient::connect_with_retry(&atlas_endpoint, 20, Duration::from_millis(500))
                .await
                .with_context(|| {
                    format!("connect to atlas at '{atlas_endpoint}' for lifecycle init")
                })?;

        // Non-builtin `system:` keys (memory / speech / …) are real robonix
        // packages — same start/init/register flow as primitive/service, just
        // resolved by name against `<robonix_source>/system/<key>/`. Builtin
        // Rust binaries (atlas/executor/pilot) were spawned above and skipped
        // here. A key whose package directory is missing on disk is warned
        // and skipped, not fatal — manifests can declare optional services
        // that aren't installed yet (e.g. liaison while it's being ported).
        // Best-effort boot: a failure on any non-system-builtin package is
        // recorded but does NOT bail the whole bring-up. Goal is to get
        // atlas + executor + pilot + liaison up so `rbnx chat` can still
        // be poked at even when scene / memory / mapping is broken — the
        // alternative (the previous fail-fast model) means a single
        // package's milvus lock or sensor-init quirk gates every other
        // component the operator wants to test.
        //
        // System builtins (atlas/executor/pilot/liaison) are still
        // bail-on-error: nothing else makes sense without those.
        let mut failures: Vec<(String, String, String)> = Vec::new(); // (component, name, err)

        if !skip_system {
            for (key, value) in &deploy.system {
                if is_builtin_system(key) {
                    continue;
                }
                let source_root = match config.robonix_source_path.as_deref() {
                    Some(root) => root,
                    None => {
                        output::boot_skip(
                            key,
                            "robonix_source_path unset (`rbnx setup` from repo root)",
                        );
                        continue;
                    }
                };
                if !source_root.join("system").join(key).is_dir() {
                    output::boot_skip(key, "not on disk");
                    continue;
                }
                let entry = system_package_entry(source_root, key, value)?;
                match spawn_and_init("system", &entry, &spawn_env, &mut atlas, &mut children).await
                {
                    Ok(()) => {
                        persist_state(
                            &state_path,
                            &manifest_path,
                            &atlas_endpoint,
                            started_at_ms,
                            &children,
                        );
                    }
                    Err(e) => {
                        failures.push(("system".to_string(), key.clone(), format!("{e:#}")));
                    }
                }
            }
        }

        // primitive: handled by soma's stage 1 (kicked off when soma
        //   starts up, finishes before soma declares get_yaml/get_urdf).
        // skill:     handled by soma's stage 2 (kicked off by the
        //   StageTrigger("stage2") we send below, after non-builtin
        //   system services and service: entries have finished
        //   bring-up — which is the earliest skills can safely talk
        //   to executor/pilot/memory/scene from their MCP tools).
        // The deploy.primitive / deploy.skill fields stay in the
        // manifest schema because soma reads them; rbnx just doesn't
        // launch those processes any more.
        if !deploy.service.is_empty() {
            output::boot_section("service");
        }
        for e in &deploy.service {
            match spawn_and_init("service", e, &spawn_env, &mut atlas, &mut children).await {
                Ok(()) => {
                    persist_state(
                        &state_path,
                        &manifest_path,
                        &atlas_endpoint,
                        started_at_ms,
                        &children,
                    );
                }
                Err(err) => {
                    failures.push(("service".to_string(), e.name.clone(), format!("{err:#}")));
                }
            }
        }

        // All system + service bring-up done; fire soma's stage 2
        // trigger so it spawns + INITs the skill packages. Best
        // effort: a soma that never went ACTIVE (or shut down
        // between our checks and this NotifyProvider) is a deploy
        // problem the operator already sees in earlier boot output;
        // we log and continue rather than tearing everything down
        // for the skills that never started.
        //
        // The section is labelled "skill" (not "stage 2") because
        // that's what the operator actually sees launching under the
        // header — the "stage 2" name is an internal rbnx↔soma pipe
        // protocol detail (see `STAGE2_TRIGGER` in soma/main.rs and
        // `write_stage2_trigger` below). Keeping the wire word out
        // of the terminal UI avoids operators having to learn our
        // two-stage bring-up vocabulary just to read boot output.
        if deploy.system.contains_key("soma") && !skip_system {
            output::boot_section("skill");
            if output::boot_verbose() {
                for entry in &deploy.skill {
                    output::boot_wait(&entry.name, "waiting for registration");
                }
            }
            let mut transport_checks = load_transport_checks(&deploy.skill, &spawn_env);
            if let Err(e) = write_stage2_trigger(&mut soma_stage_writer) {
                failures.push((
                    "system".to_string(),
                    "soma".to_string(),
                    format!("start skill packages: {e:#}"),
                ));
            } else if let Err(e) = wait_for_soma_skills(
                &mut atlas,
                &deploy
                    .skill
                    .iter()
                    .map(|entry| entry.name.clone())
                    .collect::<Vec<_>>(),
                &mut transport_checks,
            )
            .await
            {
                failures.push(("skill".to_string(), "soma".to_string(), format!("{e:#}")));
            }
        }
        Ok(failures)
    };

    // Race bringup against the signal streams. On a mid-boot signal the
    // pinned future is dropped at the end of this scope (cancelling bringup
    // at its current await point), which releases its `&mut children` borrow
    // so we can tear down whatever was spawned so far.
    let mut interrupted_during_boot = false;
    let outcome: Result<Vec<(String, String, String)>> = {
        tokio::pin!(bringup);
        tokio::select! {
            o = &mut bringup => o,
            _ = sigint.recv() => { interrupted_during_boot = true; Ok(Vec::new()) }
            _ = sigterm.recv() => { interrupted_during_boot = true; Ok(Vec::new()) }
        }
    };

    if interrupted_during_boot {
        output::action(
            "Interrupted",
            &format!("tearing down {} partial child(ren)", children.len()),
        );
        scribe::info(
            "bootstrap",
            &format!(
                "boot interrupted by signal — tearing down {} partial children",
                children.len()
            ),
        );
        persist_state(
            &state_path,
            &manifest_path,
            &atlas_endpoint,
            started_at_ms,
            &children,
        );
        let providers = component_records(&children);
        let complete = teardown::teardown(Some(&atlas_endpoint), &providers, Some(&boot_id)).await;
        if !complete {
            anyhow::bail!(
                "interrupted boot left identity-mismatched process groups; preserving {}",
                state_path.display()
            );
        }
        for sp in &mut children {
            let _ = sp.child.wait().await;
        }
        let _ = std::fs::remove_file(&state_path);
        return Ok(());
    }

    let failures = match outcome {
        Ok(failures) => failures,
        Err(e) => {
            output::action("Boot failed", &format!("{e:#}"));
            // System-builtin failure is still terminal — no point
            // pretending the deploy is usable when atlas itself didn't come
            // up. Reap whatever we did spawn before bailing.
            persist_state(
                &state_path,
                &manifest_path,
                &atlas_endpoint,
                started_at_ms,
                &children,
            );
            let providers = component_records(&children);
            let complete =
                teardown::teardown(Some(&atlas_endpoint), &providers, Some(&boot_id)).await;
            if complete {
                let _ = std::fs::remove_file(&state_path);
            } else {
                return Err(e.context(format!(
                    "cleanup refused identity-mismatched process groups; preserving {}",
                    state_path.display()
                )));
            }
            return Err(e);
        }
    };

    if !failures.is_empty() {
        output::boot_section("failures");
        for (component, name, err) in &failures {
            // Trim the err to a single line — the full stack already lives
            // in the per-package log file we listed in the FAIL line.
            let one_line = err.lines().next().unwrap_or(err.as_str());
            output::boot_fail(name, &format!("[{component}] {one_line}"));
        }
        eprintln!();
        eprintln!(
            "  {} of {} packages failed to start; the rest are running. \
             `rbnx caps` to inspect, `rbnx shutdown` to tear down.",
            failures.len(),
            failures.len() + children.len(),
        );
    }

    output::success(&format!(
        "{} component(s) up; logs under {}",
        children.len(),
        log_dir.display()
    ));
    if failures.is_empty() {
        scribe::info("bootstrap", "all components up — waiting for signal");
    } else {
        scribe::info(
            "bootstrap",
            &format!(
                "{} component(s) up, {} package(s) failed — waiting for signal",
                children.len(),
                failures.len()
            ),
        );
    }
    output::sub_step("Ctrl-C to tear down (or run `rbnx shutdown` from another shell).");

    // Wait for SIGINT / SIGTERM (reusing the streams installed before
    // bringup), then shut children down.
    tokio::select! {
        _ = sigint.recv() => {}
        _ = sigterm.recv() => {}
    }
    output::action("Stopping", &format!("{} child(ren)", children.len()));
    scribe::info(
        "bootstrap",
        &format!(
            "shutdown signal received, tearing down {} children",
            children.len()
        ),
    );
    let providers = component_records(&children);
    let complete = teardown::teardown(Some(&atlas_endpoint), &providers, Some(&boot_id)).await;
    if !complete {
        anyhow::bail!(
            "shutdown refused identity-mismatched process groups; preserving {}",
            state_path.display()
        );
    }
    // Best-effort wait so we get clean "exited" lines in our own log.
    for sp in &mut children {
        let _ = sp.child.wait().await;
    }
    let _ = std::fs::remove_file(&state_path);
    Ok(())
}

fn component_records(children: &[Spawned]) -> Vec<teardown::ComponentRecord> {
    children
        .iter()
        .map(|s| PackageRuntimeRecord {
            name: s.name.clone(),
            kind: s.kind.clone(),
            pid: s.pid,
            pgid: s.pgid,
            provider_id: s.provider_id.clone(),
            driver_contract: s.driver_contract.clone(),
            config_json: s.config_json.clone(),
            package_dir: s.package_dir.as_ref().map(|p| p.display().to_string()),
            stop: s.stop.clone(),
        })
        .collect()
}

fn persist_state(
    state_path: &Path,
    manifest_path: &Path,
    atlas_endpoint: &str,
    started_at_ms: u64,
    children: &[Spawned],
) {
    let state = teardown::BootState {
        manifest_path: manifest_path.display().to_string(),
        boot_pid: std::process::id(),
        boot_start_time_ticks: robonix_cli::launch::proc_start_time_ticks(std::process::id()),
        boot_id: std::env::var("RBNX_BOOT_ID").unwrap_or_default(),
        started_at_ms,
        atlas_endpoint: atlas_endpoint.to_string(),
        components: component_records(children),
    };
    if let Err(e) = teardown::write_state(state_path, &state) {
        output::sub_step(&format!(
            "[boot] warning: failed to persist boot state to {}: {e:#}",
            state_path.display()
        ));
    }
}

/// Use Pilot's parser so preflight honors the same CLI, env and file settings.
fn resolve_pilot_config(args: &[String]) -> Result<VlmConfig> {
    let argv = std::iter::once("robonix-pilot").chain(args.iter().map(String::as_str));
    let args = PilotArgs::try_parse_from(argv).context("parse Pilot arguments")?;
    Ok(PilotConfig::resolve(args)?.vlm)
}

/// Model catalog selected for this deployment.
#[derive(Debug, Clone)]
struct CatalogInfo {
    /// Where the path came from: `env`, `manifest`, or `user`.
    source: &'static str,
    /// Pilot's validated model configuration, when the deployment starts Pilot.
    pilot: Option<VlmConfig>,
}

/// Resolve the catalog path: `ROBONIX_LLM_CATALOG`, then manifest
/// `model_catalog:`, then `~/.robonix/models.yaml`.
fn resolve_model_catalog(
    manifest_catalog: Option<&str>,
    manifest_dir: &Path,
) -> Option<(PathBuf, &'static str)> {
    if let Ok(value) = std::env::var("ROBONIX_LLM_CATALOG") {
        let value = value.trim();
        if !value.is_empty() {
            return Some((PathBuf::from(value), "env"));
        }
    }
    if let Some(value) = manifest_catalog {
        let value = value.trim();
        if !value.is_empty() {
            let path = Path::new(value);
            let path = if path.is_absolute() {
                path.to_path_buf()
            } else {
                manifest_dir.join(path)
            };
            return Some((path, "manifest"));
        }
    }
    let user = dirs::home_dir()?.join(".robonix").join("models.yaml");
    user.is_file().then_some((user, "user"))
}

/// Load and validate a catalog before any system component is spawned, and
/// export the path plus the exact `api_key_env` names for consumers.
fn validate_model_catalog(
    path: &Path,
    source: &'static str,
    system: &HashMap<String, serde_yaml::Value>,
    validate_pilot: bool,
) -> Result<CatalogInfo> {
    let catalog = ModelCatalog::load(path)
        .with_context(|| format!("load model catalog {}", path.display()))?;
    let absolute = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    let mut key_envs: Vec<String> = catalog
        .models
        .iter()
        .filter_map(|model| model.api_key_env.clone())
        .collect();
    key_envs.sort();
    key_envs.dedup();
    unsafe {
        std::env::set_var("ROBONIX_LLM_CATALOG", &absolute);
        std::env::set_var("ROBONIX_LLM_KEY_ENVS", key_envs.join(","));
    }

    let pilot = if validate_pilot {
        let args = system_cli_args("pilot", system.get("pilot"), None);
        Some(resolve_pilot_config(&args).context("resolve Pilot configuration")?)
    } else {
        None
    };

    Ok(CatalogInfo { source, pilot })
}

fn system_boot_detail(name: &str, args: &[String], catalog: Option<&CatalogInfo>) -> String {
    let port = args
        .windows(2)
        .find(|pair| pair[0] == "--listen")
        .and_then(|pair| pair[1].rsplit(':').next())
        .map(|port| format!(":{port}"))
        .unwrap_or_default();
    if name != "pilot" {
        return port;
    }
    let resolved = catalog
        .and_then(|info| info.pilot.clone())
        .map(Ok)
        .unwrap_or_else(|| resolve_pilot_config(args));
    let vlm = match resolved {
        Ok(vlm) => vlm,
        Err(error) => return format!("{port}  invalid VLM configuration: {error:#}"),
    };
    let id = vlm
        .catalog_id
        .as_ref()
        .map(|id| format!(" catalog={id}"))
        .unwrap_or_default();
    let source = if vlm.catalog_id.is_some() {
        catalog.map_or("env", |info| info.source)
    } else {
        "explicit"
    };
    let capacity = vlm
        .context_window_tokens
        .map(|tokens| format!("context={tokens} (manual)"))
        .unwrap_or_else(|| "context=auto".into());
    format!(
        "{port}  vlm={} endpoint={}{} source={}  {capacity}",
        vlm.model,
        vlm.endpoint_for_log(),
        id,
        source
    )
}

/// Socket that a built-in component will bind during this deployment.
#[derive(Debug, Clone, PartialEq, Eq)]
struct SystemListen {
    /// Manifest field used in conflict diagnostics.
    field: &'static str,
    /// Effective host and port checked before spawning the component.
    address: String,
}

/// Extract every effective `host:port` a system binary will try to bind.
/// Executor owns both its execution and Sentinel management endpoints; when
/// `sentinel_listen` is omitted, Executor derives a loopback address one port
/// above `listen`.
fn system_listens(name: &str, cfg: Option<&serde_yaml::Value>) -> Result<Vec<SystemListen>> {
    if !is_builtin_system(name) {
        return Ok(Vec::new());
    }
    let map = cfg.and_then(serde_yaml::Value::as_mapping);
    let mut listens = Vec::new();
    let configured_primary = map
        .and_then(|map| map.get(serde_yaml::Value::String("listen".into())))
        .and_then(serde_yaml::Value::as_str)
        .map(str::trim)
        .filter(|value| !value.is_empty());
    let effective_primary = configured_primary.or(match name {
        "executor" => Some(DEFAULT_EXECUTOR_LISTEN),
        "chronos" => Some("127.0.0.1:50094"),
        "keystone" => Some("127.0.0.1:50095"),
        _ => None,
    });
    if let Some(primary) = effective_primary {
        listens.push(SystemListen {
            field: "listen",
            address: primary.to_owned(),
        });
    }

    if name == "executor" {
        let configured_sentinel = map
            .and_then(|map| map.get(serde_yaml::Value::String("sentinel_listen".into())))
            .and_then(serde_yaml::Value::as_str)
            .map(str::trim)
            .filter(|value| !value.is_empty());
        let (field, address) = match configured_sentinel {
            Some(sentinel) => ("sentinel_listen", sentinel.to_owned()),
            None => (
                "sentinel_listen (derived)",
                adjacent_executor_listen(
                    effective_primary.expect("Executor always has an effective listen"),
                )?,
            ),
        };
        let sentinel_address: std::net::SocketAddr = address
            .parse()
            .with_context(|| format!("invalid Executor {field} address '{address}'"))?;
        if sentinel_address.ip() != std::net::Ipv4Addr::LOCALHOST {
            anyhow::bail!("system/executor.{field} must listen on 127.0.0.1, got '{address}'");
        }
        listens.push(SystemListen { field, address });
    }
    Ok(listens)
}

fn adjacent_executor_listen(listen: &str) -> Result<String> {
    let address: std::net::SocketAddr = listen
        .parse()
        .with_context(|| format!("invalid Executor listen address '{listen}'"))?;
    let port = address.port().checked_add(1).with_context(|| {
        format!(
            "cannot derive sentinel_listen from listen port {}",
            address.port()
        )
    })?;
    Ok(format!("127.0.0.1:{port}"))
}

/// Validate the whole built-in system listen plan before spawning anything.
/// Checking ports one component at a time cannot catch two currently-free
/// addresses that overlap each other, especially Executor's derived endpoint.
fn validate_system_listen_plan(deploy: &DeployManifest) -> Result<()> {
    let mut planned: Vec<(&str, SystemListen)> = Vec::new();
    for &component in robonix_cli::manifest::SYSTEM_BUILTINS {
        if !deploy.system.contains_key(component) {
            continue;
        }
        for candidate in system_listens(component, deploy.system.get(component))? {
            for (existing_component, existing) in &planned {
                if listen_addresses_conflict(&existing.address, &candidate.address)? {
                    anyhow::bail!(
                        "system/{}.{} listen address '{}' conflicts with system/{}.{} '{}'",
                        component,
                        candidate.field,
                        candidate.address,
                        existing_component,
                        existing.field,
                        existing.address,
                    );
                }
            }
            planned.push((component, candidate));
        }
    }
    Ok(())
}

fn listen_addresses_conflict(left: &str, right: &str) -> Result<bool> {
    use std::net::ToSocketAddrs;

    let resolve = |listen: &str| -> Result<Vec<std::net::SocketAddr>> {
        let addresses = listen
            .to_socket_addrs()
            .with_context(|| format!("parse listen address '{listen}'"))?
            .collect::<Vec<_>>();
        if addresses.is_empty() {
            anyhow::bail!("listen address '{listen}' resolved to no socket addresses");
        }
        Ok(addresses)
    };
    let left = resolve(left)?;
    let right = resolve(right)?;
    Ok(left.iter().any(|left| {
        right.iter().any(|right| {
            left.port() == right.port()
                && (left.ip() == right.ip()
                    || left.ip().is_unspecified()
                    || right.ip().is_unspecified())
        })
    }))
}

/// Probe a host:port. Returns `Ok(())` when nothing is listening (we can
/// safely bind), `Err` describing the live owner otherwise. This is a
/// race-prone pre-check (someone else can grab the port between probe
/// and spawn) but in practice the failure mode it catches — a stale
/// previous-boot daemon — has been alive for minutes, not seconds, so
/// a single connect attempt is enough.
fn port_is_free(listen: &str) -> std::result::Result<(), anyhow::Error> {
    use std::net::{TcpStream, ToSocketAddrs};
    let addrs: Vec<_> = listen
        .to_socket_addrs()
        .with_context(|| format!("parse listen='{listen}' as socket addr"))?
        .collect();
    for addr in &addrs {
        // 200 ms is enough for a local connect; if a daemon is alive on
        // 127.0.0.1 the SYN-ACK is sub-ms.
        if TcpStream::connect_timeout(addr, std::time::Duration::from_millis(200)).is_ok() {
            return Err(anyhow::anyhow!("something is already listening on {addr}"));
        }
    }
    Ok(())
}

/// Translate supported `system:` manifest fields into CLI args for built-in binaries.
/// Components inherit `system.atlas.listen` unless they configure their own Atlas endpoint.
fn system_cli_args(
    name: &str,
    cfg: Option<&serde_yaml::Value>,
    atlas_listen: Option<&str>,
) -> Vec<String> {
    let mut out = Vec::new();
    let map = cfg.and_then(|v| v.as_mapping());

    // Pass the component's whole manifest config block as one JSON arg. The
    // binary parses the keys it needs (e.g. scribe reads `log` via
    // robonix_scribe::init_from_config), so new manifest keys flow through
    // without per-key plumbing here. The typed flags below remain for the
    // fields binaries still read individually.
    // `status` is rbnx's own switch; components never see it.
    let component_cfg = cfg.map(|v| {
        let mut v = v.clone();
        if let Some(m) = v.as_mapping_mut() {
            m.remove("status");
            if name == "pilot" {
                m.remove("correction_learning_api_key");
            }
        }
        v
    });
    if let Some(v) = component_cfg.as_ref()
        && let Ok(json) = serde_json::to_string(v)
    {
        out.push("--config-json".into());
        out.push(json);
    }

    let s = |k: &str| -> Option<String> {
        map.and_then(|m| {
            m.get(serde_yaml::Value::String(k.into()))
                .and_then(|v| v.as_str())
                .map(|s| s.to_string())
        })
    };
    let nested_str = |outer: &str, inner: &str| -> Option<String> {
        map.and_then(|m| m.get(serde_yaml::Value::String(outer.into())))
            .and_then(|v| v.as_mapping())
            .and_then(|m| m.get(serde_yaml::Value::String(inner.into())))
            .and_then(|v| v.as_str())
            .map(|s| s.to_string())
    };
    let nested_tokens = |outer: &str, inner: &str| -> Option<String> {
        map.and_then(|m| m.get(serde_yaml::Value::String(outer.into())))
            .and_then(|v| v.as_mapping())
            .and_then(|m| m.get(serde_yaml::Value::String(inner.into())))
            .and_then(|v| v.as_u64())
            .map(|tokens| tokens.to_string())
    };
    let push_pair = |out: &mut Vec<String>, flag: &str, val: Option<String>| {
        if let Some(v) = val {
            out.push(flag.into());
            out.push(v);
        }
    };
    match name {
        "atlas" => {
            push_pair(&mut out, "--listen", s("listen"));
            push_pair(&mut out, "--log", s("log"));
            // Atlas walks `<root>/capabilities/**/*.toml` at startup to
            // build the contract registry. Honour an explicit override
            // from the manifest, otherwise let atlas fall back to its
            // own ROBONIX_SOURCE_PATH-derived default (we don't pass
            // --capabilities here from rbnx; deploy.rs sets the env var
            // on the spawned process so the default path stays correct
            // even when manifests don't mention atlas at all).
            push_pair(&mut out, "--capabilities", s("capabilities"));
        }
        "keystone" => {
            push_pair(&mut out, "--listen", s("listen"));
            push_pair(
                &mut out,
                "--atlas",
                s("atlas_endpoint")
                    .or_else(|| s("atlas"))
                    .or_else(|| atlas_listen.map(str::to_string)),
            );
        }
        "executor" => {
            push_pair(&mut out, "--listen", s("listen"));
            push_pair(
                &mut out,
                "--atlas",
                s("atlas").or_else(|| atlas_listen.map(str::to_string)),
            );
            push_pair(&mut out, "--log", s("log"));
        }
        "pilot" => {
            push_pair(&mut out, "--listen", s("listen"));
            push_pair(
                &mut out,
                "--atlas",
                s("atlas").or_else(|| atlas_listen.map(str::to_string)),
            );
            push_pair(&mut out, "--log", s("log"));
            // Embedded VLM block.
            push_pair(&mut out, "--vlm-upstream", nested_str("vlm", "upstream"));
            push_pair(&mut out, "--vlm-api-key", nested_str("vlm", "api_key"));
            push_pair(&mut out, "--vlm-model", nested_str("vlm", "model"));
            push_pair(
                &mut out,
                "--vlm-reasoning-effort",
                nested_str("vlm", "reasoning_effort"),
            );
            push_pair(&mut out, "--vlm-format", nested_str("vlm", "api_format"));
            push_pair(
                &mut out,
                "--vlm-context-window-tokens",
                nested_tokens("vlm", "context_window_tokens"),
            );
            // Directory of correction rules; Pilot reads it at startup. A
            // relative path resolves against the directory `rbnx boot` runs in.
            push_pair(&mut out, "--corrections-dir", s("corrections_dir"));
            if map
                .and_then(|m| m.get(serde_yaml::Value::String("correction_learning".into())))
                .and_then(serde_yaml::Value::as_bool)
                == Some(true)
            {
                out.push("--correction-learning".into());
            }
            push_pair(
                &mut out,
                "--correction-learning-dir",
                s("correction_learning_dir"),
            );
            push_pair(
                &mut out,
                "--correction-learning-upstream",
                s("correction_learning_upstream").filter(|value| !value.trim().is_empty()),
            );
            push_pair(
                &mut out,
                "--correction-learning-model",
                s("correction_learning_model").filter(|value| !value.trim().is_empty()),
            );
        }
        "liaison" => {
            push_pair(&mut out, "--listen", s("listen"));
            push_pair(
                &mut out,
                "--atlas",
                s("atlas").or_else(|| atlas_listen.map(str::to_string)),
            );
            push_pair(&mut out, "--keystone-endpoint", s("keystone_endpoint"));
            push_pair(&mut out, "--log", s("log"));
        }
        "soma" => {
            // v2 flat schema: four keys, four CLI flags. rbnx no longer
            // passes `--rbnx-bin` (soma calls the on-PATH `rbnx`),
            // `--default-robot` / `--deployment` (single robot, deployment
            // path derived from --robot-yaml's parent), or
            // `--start-packages` (soma always spawns primitives + skills;
            // opting out was never actually used). Stage 2 is delivered
            // over an inherited pipe fd (see spawn_soma_binary), not
            // atlas RPC.
            push_pair(&mut out, "--listen", s("listen"));
            push_pair(
                &mut out,
                "--atlas",
                s("atlas_endpoint")
                    .or_else(|| s("atlas"))
                    .or_else(|| atlas_listen.map(str::to_string)),
            );
            push_pair(&mut out, "--provider-id", s("provider_id"));
            push_pair(&mut out, "--robot-yaml", s("robot_yaml"));
            push_pair(&mut out, "--deployment-manifest", s("deployment_manifest"));
            push_pair(&mut out, "--config", s("config"));
            push_pair(&mut out, "--log", s("log"));
        }
        "chronos" => {
            // provider_id and log reach Chronos through --config-json.
            push_pair(&mut out, "--listen", s("listen"));
            if s("atlas_endpoint").is_none() {
                push_pair(&mut out, "--atlas", atlas_listen.map(str::to_string));
            }
        }
        "vitals" => {
            push_pair(&mut out, "--listen", s("listen"));
            push_pair(
                &mut out,
                "--atlas",
                s("atlas").or_else(|| atlas_listen.map(str::to_string)),
            );
            push_pair(&mut out, "--id", s("provider_id").or_else(|| s("id")));
            push_pair(&mut out, "--thresholds-path", s("thresholds_path"));
            push_pair(&mut out, "--soma-endpoint", s("soma_endpoint"));
            push_pair(&mut out, "--config", s("config"));
            push_pair(&mut out, "--log", s("log"));
        }
        _ => {}
    }
    out
}

fn correction_learning_api_key(config: Option<&serde_yaml::Value>) -> Option<&str> {
    config?
        .as_mapping()?
        .get(serde_yaml::Value::String(
            "correction_learning_api_key".into(),
        ))?
        .as_str()
        .filter(|value| !value.trim().is_empty())
}

/// Spawn one package and wait for its provider to register with Atlas.
///
/// The selected shared or explicit legacy Driver is verified before
/// INIT/ACTIVATE and receives the entry's config. Omission and explicit shared
/// selections stay shared-only; only an exact namespace legacy selection may
/// accept an upgraded shared runtime Driver.
/// Spawn one package and bring it to INACTIVE (skills) or ACTIVE. The process
/// joins `children` as soon as it exists, so a Ctrl-C that cancels this future
/// mid-way leaves it where the interrupted-boot teardown stops it; a failure
/// stops it here and takes it back out.
async fn spawn_and_init(
    component: &str,
    entry: &PackageEntry,
    spawn_env: &PackageSpawnEnv<'_>,
    atlas: &mut AtlasClient,
    children: &mut Vec<Spawned>,
) -> Result<()> {
    let before = snapshot_provider_ids(atlas)
        .await
        .with_context(|| format!("[{component}] pre-spawn atlas snapshot"))?;

    children.push(spawn_package(component, entry, spawn_env).await?);
    let sp = children.last_mut().expect("just pushed");
    let result = init_spawned(component, entry, spawn_env, atlas, &before, sp).await;
    if result.is_err() {
        children.pop();
    }
    result
}

async fn init_spawned(
    component: &str,
    entry: &PackageEntry,
    spawn_env: &PackageSpawnEnv<'_>,
    atlas: &mut AtlasClient,
    before: &ProviderRegistrationSnapshot,
    sp: &mut Spawned,
) -> Result<()> {
    let pkg_label = sp.name.clone();

    // One package = one provider. Atlas may reuse a stable provider id on
    // takeover, so registration_id (not id alone) correlates this spawn.

    // Every error path below terminates the PGID before returning: the caller
    // drops this record on error, and the process would otherwise keep what
    // the package opened (memsearch's milvus DB lock, executor's gRPC port).
    // The provider's SIGTERM handler gets time to run `on_shutdown` before the
    // SIGKILL fallback; it may own ROS children in process groups only it
    // knows about.
    let pgid = sp.pgid;

    let registration = match wait_for_registration(
        atlas,
        before,
        &entry.name,
        &pkg_label,
        component,
        spawn_env.log_dir,
        &mut sp.child,
    )
    .await
    {
        Ok(v) => v,
        Err(e) => {
            terminate_process_group(pgid, Duration::from_secs(8)).await;
            return Err(e);
        }
    };
    let provider_id = registration.provider_id.clone();
    if let Some(check) = sp.transport_check.as_mut() {
        warn_capability_transports(check, &registration.provider);
    }
    // The exact-id waiter makes this an internal invariant. Keep the check as
    // defense in depth so a future launcher refactor cannot deliver config to
    // a provider other than the manifest instance.
    if provider_id != entry.name {
        let log_file = log_path(spawn_env.log_dir, &pkg_label);
        output::boot_fail(
            short_label(&pkg_label, component),
            &format!(
                "deployment instance propagation failed: expected manifest name='{}', \
                 observed Capability(id='{}'). Log: {}",
                entry.name,
                provider_id,
                log_file.display()
            ),
        );
        terminate_process_group(pgid, Duration::from_secs(8)).await;
        anyhow::bail!(
            "[{component}/{pkg_label}] deployment identity invariant failed: manifest name='{}' vs Capability(id='{}')",
            entry.name,
            provider_id,
        );
    }

    sp.provider_id = Some(provider_id.clone());
    let expected_driver_contract = sp
        .expected_driver_contract
        .as_deref()
        .expect("package spawns always carry a lifecycle selection");
    let driver_contract = match resolve_runtime_driver_contract(
        &provider_id,
        &registration.provider_namespace,
        expected_driver_contract,
        &registration.driver_contracts,
        sp.allow_shared_driver_upgrade,
    ) {
        Ok(contract) => contract,
        Err(error) => {
            let log_file = log_path(spawn_env.log_dir, &pkg_label);
            output::boot_fail(
                short_label(&pkg_label, component),
                &format!("{error}; log {}", log_file.display()),
            );
            terminate_process_group(pgid, Duration::from_secs(8)).await;
            return Err(error).with_context(|| format!("[{component}/{pkg_label}] lifecycle"));
        }
    };

    if driver_contract != expected_driver_contract {
        output::warning(&format!(
            "provider '{provider_id}' publishes shared lifecycle Driver '{driver_contract}' for legacy manifest selection '{expected_driver_contract}'; remove the legacy Driver declaration to finish migration"
        ));
    }

    let config_json = serde_json::to_string(&entry.config).with_context(|| {
        format!(
            "[{component}/{pkg_label}] serialize config for deployment instance '{}'",
            entry.name
        )
    })?;
    sp.driver_contract = Some(driver_contract.clone());
    sp.config_json = Some(config_json.clone());

    let display_label = short_label(&pkg_label, component);
    let init_state = match with_spinner(
        display_label,
        "driver(INIT)…",
        call_driver_cmd(
            atlas,
            &provider_id,
            &driver_contract,
            component,
            &pkg_label,
            CMD_INIT,
            config_json.clone(),
        ),
    )
    .await
    {
        Ok(v) => v,
        Err(e) => {
            terminate_process_group(pgid, Duration::from_secs(8)).await;
            return Err(e);
        }
    };

    if component == "skill" {
        observe_package_transports(atlas, sp).await;
        // Skills stop at INACTIVE post-INIT; the executor sends
        // CMD_ACTIVATE on first MCP call (lazy-activate).
        output::boot_ok(
            display_label,
            &format!(
                "{}  (skill — awaits executor activate)",
                init_state.to_uppercase()
            ),
        );
        return Ok(());
    }

    let activate_state = match with_spinner(
        display_label,
        "driver(ACTIVATE)…",
        call_driver_cmd(
            atlas,
            &provider_id,
            &driver_contract,
            component,
            &pkg_label,
            CMD_ACTIVATE,
            config_json,
        ),
    )
    .await
    {
        Ok(v) => v,
        Err(e) => {
            terminate_process_group(pgid, Duration::from_secs(8)).await;
            return Err(e);
        }
    };
    // Boot succeeded: provider walked REGISTERED → INACTIVE → ACTIVE. Show
    // only the final state — the two intermediate driver calls already
    // got their own spinner lines and OK ticks above. provider_id is the
    // leftmost label so we don't repeat it here.
    let _ = init_state; // intermediate, only kept for the assertion below
    observe_package_transports(atlas, sp).await;
    output::boot_ok(display_label, &activate_state.to_uppercase());

    Ok(())
}

/// Run `fut` while animating the boot spinner so the user sees the
/// `[ ⠙ ] name  msg_prefix N.Ns` line update steadily even when the
/// underlying RPC takes a while (Driver(CMD_INIT) for sensor-warm-up
/// packages routinely sits at 30+ seconds). Without this the line goes
/// silent right after `wait_for_registration` finishes and rbnx looks
/// hung between OK lines.
async fn with_spinner<F, T>(label: &str, msg_prefix: &str, fut: F) -> T
where
    F: std::future::Future<Output = T>,
{
    if output::boot_verbose() {
        output::boot_wait(label, msg_prefix);
        return fut.await;
    }
    use std::time::Instant;
    let started = Instant::now();
    let mut tick = tokio::time::interval(Duration::from_millis(100));
    tick.tick().await; // first tick fires immediately; consume so the
    // first redraw is delayed by 100 ms (no double-frame at t=0).
    tokio::pin!(fut);
    let mut frame: usize = 0;
    loop {
        tokio::select! {
            res = &mut fut => return res,
            _ = tick.tick() => {
                let elapsed = started.elapsed().as_secs_f32();
                output::boot_progress(
                    label,
                    &format!("{msg_prefix} {elapsed:>4.1}s"),
                    frame,
                );
                frame = frame.wrapping_add(1);
            }
        }
    }
}

fn warn_capability_transports(
    check: &mut CapabilityTransportCheck,
    provider: &atlas_pb::CapabilityProvider,
) {
    for warning in check.observe(provider) {
        output::warning(&warning);
    }
}

fn load_transport_checks(
    entries: &[PackageEntry],
    env: &PackageSpawnEnv<'_>,
) -> HashMap<String, CapabilityTransportCheck> {
    entries
        .iter()
        .filter_map(|entry| {
            let manifest = resolve_entry_path(entry, env.cache_root, env.manifest_dir).and_then(
                |path| robonix_cli::manifest::detect_and_load(&path, entry.manifest.as_deref()),
            );
            match manifest {
                // A skill without a process serves no capability to compare.
                Ok(detected) if detected.manifest.manual_skill_namespace().is_some() => None,
                Ok(detected) => Some((
                    entry.name.clone(),
                    CapabilityTransportCheck::new(&entry.name, &detected.manifest),
                )),
                Err(error) => {
                    output::warning(&format!(
                        "package '{}': could not read manifest for runtime transport comparison: {error:#}",
                        entry.name
                    ));
                    None
                }
            }
        })
        .collect()
}

async fn observe_package_transports(atlas: &mut AtlasClient, spawned: &mut Spawned) {
    let (Some(check), Some(provider_id)) = (
        spawned.transport_check.as_mut(),
        spawned.provider_id.as_deref(),
    ) else {
        return;
    };
    match tokio::time::timeout(
        Duration::from_secs(1),
        atlas.query_capabilities(provider_id, "", atlas_pb::Transport::Unspecified),
    )
    .await
    {
        Ok(Ok(providers)) => {
            if let Some(provider) = providers.iter().find(|provider| provider.id == provider_id) {
                warn_capability_transports(check, provider);
            } else {
                output::warning(&format!(
                    "package '{provider_id}': no Atlas registration available for runtime transport comparison"
                ));
            }
        }
        Ok(Err(error)) => output::warning(&format!(
            "package '{provider_id}': could not observe registered capability transports: {error:#}"
        )),
        Err(_) => output::warning(&format!(
            "package '{provider_id}': runtime transport observation timed out after 1s"
        )),
    }
}

async fn wait_for_soma_stage1(
    atlas: &mut AtlasClient,
    primitive_names: &[String],
    soma_child: &mut Child,
    log_dir: &Path,
    transport_checks: &mut HashMap<String, CapabilityTransportCheck>,
) -> Result<()> {
    const SPINNER_TICK: Duration = Duration::from_millis(100);
    const POLLS_PER_TICK: usize = 5; // poll atlas every 500 ms
    const SOMA_STAGE1_TIMEOUT: Duration = Duration::from_secs(180);
    const SOMA_GET_YAML_CONTRACT: &str = "robonix/system/soma/get_yaml";

    let started = Instant::now();
    let deadline = started + SOMA_STAGE1_TIMEOUT;
    let mut frame: usize = 0;
    let mut observed_states: HashMap<String, i32> = HashMap::new();
    let mut active_primitives: HashSet<String> = HashSet::new();
    let mut reported_failures: HashSet<String> = HashSet::new();
    if output::boot_verbose() {
        output::boot_wait("primitive", "waiting for Soma-managed providers");
    }
    loop {
        let elapsed_s = started.elapsed().as_secs_f32();
        let detail = if primitive_names.is_empty() {
            format!("waiting for Soma gRPC readiness… {elapsed_s:>4.1}s")
        } else {
            format!(
                "starting {} primitive package(s)… {elapsed_s:>4.1}s",
                primitive_names.len()
            )
        };
        if output::boot_verbose() {
            if frame > 0 && frame.is_multiple_of(50) {
                output::boot_note("primitive", &detail);
            }
        } else {
            output::boot_progress("primitive", &detail, frame);
        }
        // Check every tick whether soma is still alive. If it exited
        // (typically: `missing robot_yaml`, `read Soma config`, port
        // bind failure), surface that immediately with the tail of
        // its own log rather than sitting on this spinner for the
        // full SOMA_STAGE1_TIMEOUT (180s) which frustrates operators
        // and blocks CI. try_wait is non-blocking; Ok(Some(_)) means
        // the child has been reaped and the OS-level status is known.
        if let Ok(Some(status)) = soma_child.try_wait() {
            let mut provider_failures = Vec::new();
            for name in primitive_names {
                let log_file = log_dir.join(format!("{name}.log"));
                if let Some(cause) = read_provider_failure(&log_file) {
                    if reported_failures.insert(name.clone()) {
                        output::boot_fail(
                            name,
                            &format!("ERROR; {cause}; log {}", log_file.display()),
                        );
                    }
                    provider_failures.push((name, cause, log_file));
                }
            }
            if !provider_failures.is_empty() {
                let names = provider_failures
                    .iter()
                    .map(|(name, _, _)| name.as_str())
                    .collect::<Vec<_>>()
                    .join(", ");
                let logs = provider_failures
                    .iter()
                    .map(|(_, _, path)| path.display().to_string())
                    .collect::<Vec<_>>()
                    .join(", ");
                output::boot_fail(
                    "primitive",
                    &format!("soma exited after provider failure(s): {names}"),
                );
                anyhow::bail!(
                    "Soma exited with {status:?} after provider failure(s): {names}; logs: {logs}"
                );
            }

            let log_file = log_dir.join("soma.log");
            let tail = read_log_tail(&log_file, 20);
            output::boot_fail(
                "primitive",
                &format!(
                    "soma exited before becoming ACTIVE (status={status:?}); see {}",
                    log_file.display()
                ),
            );
            let hint = if tail.is_empty() {
                String::new()
            } else {
                format!("\n--- soma.log tail ---\n{tail}\n--- end ---")
            };
            anyhow::bail!(
                "soma exited with {status:?} before primitive readiness; \
                 log: {}{hint}",
                log_file.display()
            );
        }
        if frame.is_multiple_of(POLLS_PER_TICK) {
            for name in primitive_names {
                let providers = atlas
                    .query_capabilities(name, "", atlas_pb::Transport::Unspecified)
                    .await
                    .with_context(|| format!("poll primitive '{name}' during Soma bring-up"))?;
                let Some(provider) = providers.into_iter().find(|provider| provider.id == *name)
                else {
                    continue;
                };
                if let Some(check) = transport_checks.get_mut(name) {
                    warn_capability_transports(check, &provider);
                }
                let previous = observed_states.insert(name.clone(), provider.state);
                if previous != Some(provider.state) {
                    let state = lifecycle_state_label(provider.state);
                    if provider.state == atlas_pb::LifecycleState::StateActive as i32 {
                        output::boot_ok(name, "ACTIVE");
                        active_primitives.insert(name.clone());
                    } else if provider.state == atlas_pb::LifecycleState::StateError as i32 {
                        let log_file = log_dir.join(format!("{name}.log"));
                        let detail = read_provider_failure(&log_file).map_or_else(
                            || format!("ERROR; log {}", log_file.display()),
                            |cause| format!("ERROR; {cause}; log {}", log_file.display()),
                        );
                        output::boot_fail(name, &detail);
                        reported_failures.insert(name.clone());
                    } else if output::boot_verbose() {
                        output::boot_note(name, state);
                    }
                }
            }
            let providers = atlas
                .query_capabilities("soma", SOMA_GET_YAML_CONTRACT, atlas_pb::Transport::Grpc)
                .await
                .context("wait for Soma primitive readiness")?;
            if let Some(soma) = providers.into_iter().find(|p| p.id == "soma")
                && soma.state == atlas_pb::LifecycleState::StateActive as i32
                && soma_grpc_ready(atlas, SOMA_GET_YAML_CONTRACT).await
            {
                for name in primitive_names {
                    if !active_primitives.contains(name) {
                        output::boot_ok(name, "ACTIVE");
                    }
                }
                return Ok(());
            }
        }
        if Instant::now() >= deadline {
            output::boot_fail(
                "primitive",
                &format!(
                    "timeout after {:?}; service bring-up needs primitives ACTIVE first",
                    SOMA_STAGE1_TIMEOUT
                ),
            );
            anyhow::bail!(
                "Soma primitive bring-up did not become ready within {:?}; refusing to start service packages before primitives are ready",
                SOMA_STAGE1_TIMEOUT
            );
        }
        tokio::time::sleep(SPINNER_TICK).await;
        frame = frame.wrapping_add(1);
    }
}

fn lifecycle_state_label(state: i32) -> &'static str {
    if state == atlas_pb::LifecycleState::StateRegistered as i32 {
        "REGISTERED"
    } else if state == atlas_pb::LifecycleState::StateInactive as i32 {
        "INACTIVE"
    } else if state == atlas_pb::LifecycleState::StateActive as i32 {
        "ACTIVE"
    } else if state == atlas_pb::LifecycleState::StateError as i32 {
        "ERROR"
    } else if state == atlas_pb::LifecycleState::StateTerminated as i32 {
        "TERMINATED"
    } else {
        "STARTING"
    }
}

async fn wait_for_soma_skills(
    atlas: &mut AtlasClient,
    skill_names: &[String],
    transport_checks: &mut HashMap<String, CapabilityTransportCheck>,
) -> Result<()> {
    const TIMEOUT: Duration = Duration::from_secs(180);
    if skill_names.is_empty() {
        return Ok(());
    }
    let deadline = Instant::now() + TIMEOUT;
    let mut observed_states: HashMap<String, i32> = HashMap::new();
    let mut ready: HashSet<String> = HashSet::new();
    while Instant::now() < deadline {
        for name in skill_names {
            let providers = atlas
                .query_capabilities(name, "", atlas_pb::Transport::Unspecified)
                .await
                .with_context(|| format!("poll skill '{name}' during soma bring-up"))?;
            let Some(provider) = providers.into_iter().find(|provider| provider.id == *name) else {
                continue;
            };
            if let Some(check) = transport_checks.get_mut(name) {
                warn_capability_transports(check, &provider);
            }
            if observed_states.insert(name.clone(), provider.state) != Some(provider.state) {
                let state = lifecycle_state_label(provider.state);
                if provider.state == atlas_pb::LifecycleState::StateInactive as i32
                    || provider.state == atlas_pb::LifecycleState::StateActive as i32
                {
                    output::boot_ok(name, state);
                    ready.insert(name.clone());
                } else if provider.state == atlas_pb::LifecycleState::StateError as i32 {
                    output::boot_fail(name, "ERROR; see soma.log and provider log");
                    anyhow::bail!("skill '{name}' entered ERROR during Soma bring-up");
                } else if output::boot_verbose() {
                    output::boot_note(name, state);
                }
            }
        }
        if ready.len() == skill_names.len() {
            return Ok(());
        }
        tokio::time::sleep(Duration::from_millis(200)).await;
    }
    let pending = skill_names
        .iter()
        .filter(|name| !ready.contains(*name))
        .cloned()
        .collect::<Vec<_>>();
    for name in &pending {
        output::boot_fail(
            name,
            "registration/INIT timeout; see soma.log and provider log",
        );
    }
    anyhow::bail!(
        "Soma skill bring-up timed out after {TIMEOUT:?}: {}",
        pending.join(", ")
    )
}

/// Read the last `max_lines` lines of a file for embedding into an
/// error message. Best-effort: an unreadable/missing file returns an
/// empty string rather than an error — the caller already reports the
/// path, we just enrich when we can. We read the whole file (soma.log
/// is scribe-managed and stays small during boot), split, and take
/// the tail — no seek-from-end acrobatics needed for the boot-time
/// use case.
fn read_log_tail(path: &Path, max_lines: usize) -> String {
    let Ok(contents) = std::fs::read_to_string(path) else {
        return String::new();
    };
    let lines: Vec<&str> = contents.lines().collect();
    let start = lines.len().saturating_sub(max_lines);
    lines[start..].join("\n")
}

/// Return the provider's actual lifecycle failure rather than whichever
/// shutdown record happened to be written last. Scribe records are JSONL;
/// providers commonly report lifecycle transitions at info level, so prefer
/// `-> ERROR (...)` messages before falling back to an error-level record.
fn read_provider_failure(path: &Path) -> Option<String> {
    let contents = std::fs::read_to_string(path).ok()?;
    let mut error_level_fallback = None;
    for line in contents.lines().rev() {
        let Ok(record) = serde_json::from_str::<serde_json::Value>(line) else {
            continue;
        };
        let Some(message) = record.get("msg").and_then(|value| value.as_str()) else {
            continue;
        };
        if let Some((_, cause)) = message.split_once(" -> ERROR (") {
            return Some(cause.strip_suffix(')').unwrap_or(cause).to_string());
        }
        if error_level_fallback.is_none()
            && record.get("level").and_then(|value| value.as_str()) == Some("error")
        {
            error_level_fallback = Some(message.to_string());
        }
    }
    error_level_fallback
}

/// Summarize a package that exited before Atlas registration. Providers often
/// forward Python tracebacks through Scribe at info level, so the lifecycle-
/// specific parser above may intentionally return None. In that case the last
/// structured message is the most useful single-line cause for boot output.
fn read_provider_exit_summary(path: &Path) -> Option<String> {
    if let Some(cause) = read_provider_failure(path) {
        return Some(cause);
    }
    let contents = std::fs::read_to_string(path).ok()?;
    for line in contents.lines().rev() {
        if let Ok(record) = serde_json::from_str::<serde_json::Value>(line)
            && let Some(message) = record.get("msg").and_then(|value| value.as_str())
            && !message.trim().is_empty()
        {
            return Some(message.trim().to_string());
        }
        if !line.trim().is_empty() {
            return Some(line.trim().to_string());
        }
    }
    None
}

async fn soma_grpc_ready(atlas: &mut AtlasClient, contract_id: &str) -> bool {
    let Ok((channel_id, endpoint, _params)) = atlas
        .connect_capability(
            DEPLOY_CONSUMER_ID,
            "soma",
            contract_id,
            atlas_pb::Transport::Grpc,
        )
        .await
    else {
        return false;
    };
    let normalized = if endpoint.starts_with("http") {
        endpoint
    } else {
        format!("http://{endpoint}")
    };
    let ready = match Endpoint::new(normalized.clone()) {
        Ok(endpoint) => tokio::time::timeout(Duration::from_secs(1), endpoint.connect())
            .await
            .is_ok_and(|r| r.is_ok()),
        Err(_) => false,
    };
    let _ = atlas.disconnect_capability(&channel_id).await;
    ready
}

/// Write the `stage2\n` trigger into the pipe rbnx and soma share
/// (see `spawn_soma_binary`). This is a one-shot: soma reads the
/// line, unblocks its skill-package launcher, and closes its read
/// end. rbnx-side we drop the writer here — no reason to hold it
/// open, and closing gives soma an immediate EOF on the (very
/// unlikely) chance it re-reads.
///
/// If we don't have a writer (soma wasn't spawned by us, e.g.
/// --skip-system), this is a no-op with a warning: someone else
/// owns soma's fd and there's nothing rbnx can meaningfully do.
fn write_stage2_trigger(writer: &mut Option<std::fs::File>) -> Result<()> {
    use std::io::Write;
    let Some(mut w) = writer.take() else {
        output::boot_skip(
            "skill",
            "start skipped: no trigger writer (Soma was not spawned by this rbnx)",
        );
        return Ok(());
    };
    w.write_all(b"stage2\n")
        .context("write 'stage2' to soma stage-trigger pipe")?;
    w.flush().context("flush soma stage-trigger pipe")?;
    // "written", not "delivered": all we know at this point is that
    // the bytes hit the pipe. Actual delivery (soma reads the line,
    // spawns skills, and their MCP tools/caps register) is verified
    // downstream by the boot-poll cap-wait loop, not here.
    Ok(())
}

/// Issue one Driver(cmd) RPC against a freshly-connected channel, then
/// release the channel. Returns the response's `state` string on success;
/// bail-errors when ok=false or the RPC itself fails. Used by the boot
/// path for both CMD_INIT and CMD_ACTIVATE, with identical timeout / channel
/// hygiene.
async fn call_driver_cmd(
    atlas: &mut AtlasClient,
    provider_id: &str,
    driver_contract: &str,
    component: &str,
    pkg_label: &str,
    cmd: u32,
    config_json: String,
) -> Result<String> {
    let cmd_name = match cmd {
        CMD_INIT => "INIT",
        CMD_ACTIVATE => "ACTIVATE",
        CMD_DEACTIVATE => "DEACTIVATE",
        CMD_SHUTDOWN => "SHUTDOWN",
        _ => "?",
    };
    let channel = atlas
        .connect_channel::<LifecycleDriver>(
            DEPLOY_CONSUMER_ID,
            provider_id,
            driver_contract,
            atlas_pb::Transport::Grpc,
        )
        .await
        .with_context(|| format!("[{component}/{pkg_label}] connect {driver_contract}"))?;
    let driver_timeout = driver_init_timeout();
    let result = tokio::time::timeout(
        driver_timeout,
        channel.call(DriverRequest {
            command: cmd,
            config_json,
        }),
    )
    .await;
    if let Err(error) = channel.close().await {
        scribe::warn!("[{component}/{pkg_label}] close Driver channel: {error:#}");
    }
    let r = result
        .with_context(|| {
            format!("[{component}/{pkg_label}] Driver(CMD_{cmd_name}) timed out after {driver_timeout:?}")
        })?
        .with_context(|| format!("[{component}/{pkg_label}] Driver(CMD_{cmd_name}) RPC failed"))?;
    if !r.ok {
        anyhow::bail!(
            "[{component}/{pkg_label}] Driver(CMD_{cmd_name}) returned ok=false (state={}, error={})",
            r.state,
            r.error
        );
    }
    Ok(r.state)
}

/// Strip the leading `<component>_` from the boot-log pkg_label.
/// `system_memory` → `memory`; `primitive_tiago_chassis` → `tiago_chassis`.
/// Keeps boot-output columns narrow (the section header above already
/// said which class the entry belongs to).
fn short_label<'a>(pkg_label: &'a str, component: &str) -> &'a str {
    pkg_label
        .strip_prefix(&format!("{component}_"))
        .unwrap_or(pkg_label)
}

/// Poll atlas until a provider NOT in `before` appears. Returns the new
/// `provider_id` plus every distinct lifecycle Driver observed after the
/// declaration settle window. The caller verifies this list before sending
/// config or lifecycle commands.
async fn wait_for_registration(
    atlas: &mut AtlasClient,
    before: &ProviderRegistrationSnapshot,
    expected_provider_id: &str,
    pkg_label: &str,
    component: &str,
    log_dir: &Path,
    child: &mut Child,
) -> Result<RegistrationOutcome> {
    if before.contains_key(expected_provider_id) {
        anyhow::bail!(
            "[{component}/{pkg_label}] deployment instance '{expected_provider_id}' \
             was already registered before spawn"
        );
    }

    // Wait for this manifest instance's exact id with a fresh registration
    // generation. Unrelated providers can register concurrently and must not
    // receive this instance's lifecycle config.
    const SPINNER_TICK: Duration = Duration::from_millis(100);
    const POLLS_PER_TICK: u32 = 2; // poll atlas every 200 ms
    let started = Instant::now();
    let register_timeout = driver_register_timeout();
    let deadline = started + register_timeout;
    let mut frame: usize = 0;
    let display_label = short_label(pkg_label, component);
    if output::boot_verbose() {
        output::boot_wait(display_label, "registering with atlas");
    }
    loop {
        let elapsed_s = started.elapsed().as_secs_f32();
        let detail = format!("registering with atlas… {elapsed_s:>4.1}s");
        if output::boot_verbose() {
            if frame > 0 && frame.is_multiple_of(50) {
                output::boot_note(display_label, &detail);
            }
        } else {
            output::boot_progress(display_label, &detail, frame);
        }
        // A package wrapper that exits before registering can never recover.
        // Detect it on every spinner tick instead of waiting out the full
        // registration timeout and then continuing with a misleading generic
        // timeout. The caller still terminates the package PGID so any child
        // processes left behind by a failed start hook are reaped.
        match child.try_wait() {
            Ok(Some(status)) => {
                let log_file = log_path(log_dir, pkg_label);
                let cause = read_provider_exit_summary(&log_file)
                    .unwrap_or_else(|| "no diagnostic message in provider log".to_string());
                output::boot_fail(
                    display_label,
                    &format!(
                        "start process exited ({status}); {cause}; log {}",
                        log_file.display()
                    ),
                );
                anyhow::bail!(
                    "[{component}/{pkg_label}] start process exited ({status}) before Atlas registration: {cause}. Log: {}",
                    log_file.display()
                );
            }
            Ok(None) => {}
            Err(error) => {
                anyhow::bail!(
                    "[{component}/{pkg_label}] inspect start process while waiting for Atlas registration: {error}"
                );
            }
        }
        if frame.is_multiple_of(POLLS_PER_TICK as usize) {
            let providers = atlas
                .query_capabilities("", "", atlas_pb::Transport::Unspecified)
                .await
                .with_context(|| format!("[{component}/{pkg_label}] poll atlas"))?;
            let matched = providers.iter().find(|provider| {
                robonix_cli::launch::is_expected_provider_registration(
                    provider,
                    before,
                    expected_provider_id,
                )
            });
            if let Some(first) = matched {
                let provider_id = first.id.clone();
                let registration_id = first.registration_id.clone();
                // RegisterPrimitive/Service/Skill and DeclareCapability are
                // two separate RPCs from the package side — Register lands
                // first, declares follow within a few hundred ms. Give it
                // up to a 1 s settle window so we don't false-fire a missing
                // Driver error on a fast poll. Capped by the outer
                // `deadline` so we never exceed user-facing timeout.
                let settle_until = Instant::now()
                    .checked_add(Duration::from_millis(1000))
                    .map(|t| t.min(deadline))
                    .unwrap_or(deadline);
                let mut current: atlas_pb::CapabilityProvider = (*first).clone();
                // Consume the complete settle window so a package that
                // declares both shared and legacy Drivers cannot hide the
                // second declaration behind the first successful poll.
                loop {
                    if Instant::now() >= settle_until {
                        break;
                    }
                    tokio::time::sleep(Duration::from_millis(100)).await;
                    let providers = atlas
                        .query_capabilities(&provider_id, "", atlas_pb::Transport::Unspecified)
                        .await
                        .with_context(|| format!("[{component}/{pkg_label}] re-poll for driver"))?;
                    match providers.into_iter().find(|p| p.id == provider_id) {
                        Some(p) if p.registration_id == registration_id => current = p,
                        Some(p) => {
                            let log_file = log_path(log_dir, pkg_label);
                            output::boot_fail(
                                display_label,
                                &format!(
                                    "provider '{provider_id}' registration changed during settle — see {}",
                                    log_file.display(),
                                ),
                            );
                            anyhow::bail!(
                                "[{component}/{pkg_label}] provider '{provider_id}' registration changed during settle ('{registration_id}' -> '{}'). Log: {}",
                                p.registration_id,
                                log_file.display(),
                            );
                        }
                        None => {
                            // Provider vanished between the original match
                            // and now (crashed mid-settle, atlas evicted,
                            // heartbeat lapsed). Report loudly so downstream
                            // boot logic cannot march on against a dead process.
                            let log_file = log_path(log_dir, pkg_label);
                            output::boot_fail(
                                display_label,
                                &format!(
                                    "provider '{provider_id}' disappeared during settle — see {}",
                                    log_file.display()
                                ),
                            );
                            anyhow::bail!(
                                "[{component}/{pkg_label}] provider '{provider_id}' \
                                 unregistered during settle window. Log: {}",
                                log_file.display()
                            );
                        }
                    }
                }
                let mut driver_contracts = current
                    .capabilities
                    .iter()
                    .filter(|capability| {
                        capability.transport == atlas_pb::Transport::Grpc as i32
                            && capability.contract_id.ends_with("/driver")
                    })
                    .map(|capability| capability.contract_id.clone())
                    .collect::<Vec<_>>();
                driver_contracts.sort();
                driver_contracts.dedup();
                return Ok(RegistrationOutcome {
                    provider: current.clone(),
                    provider_id,
                    provider_kind: current.kind,
                    provider_namespace: current.namespace,
                    registration_id: current.registration_id,
                    driver_contracts,
                });
            }
        }
        if Instant::now() >= deadline {
            let log_file = log_path(log_dir, pkg_label);
            output::boot_fail(
                display_label,
                &format!(
                    "registration timeout after {:?}; expected instance '{}' — see {}",
                    register_timeout,
                    expected_provider_id,
                    log_file.display()
                ),
            );
            anyhow::bail!(
                "[{component}/{pkg_label}] timed out after {:?} — package never registered expected deployment instance '{}' with atlas. Log: {}",
                register_timeout,
                expected_provider_id,
                log_file.display()
            );
        }
        tokio::time::sleep(SPINNER_TICK).await;
        frame = frame.wrapping_add(1);
    }
}
