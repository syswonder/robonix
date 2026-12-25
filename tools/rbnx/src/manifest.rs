// SPDX-License-Identifier: MulanPSL-2.0
// Manifest parsing and validation for robonix-cli.
//
// New (dev-packaging) spec: `package_manifest.yaml` with a single top-level
// `build` + `start` shell string, a list of `capabilities`, optional
// `depends`. One package = one `start` body — no `nodes: [...]` list, no
// `-n` flag.
//
// Legacy (pre-dev-packaging) spec still accepted for backward compatibility:
//   - filename `robonix_manifest.yaml`
//   - `package.id` (used as identity if `name` is missing)
//   - `build: { script: <path> }` instead of top-level `build: <string>`
//   - `nodes: [{id, type, start}, ...]` instead of top-level `start: <string>`
//     → node `start` blocks are concatenated and run as a single background
//       process group (best-effort; use the new spec for deterministic order).
//
// `node` / `runtime` terminology is gone from the spec — "node" is deprecated
// in favour of "capability"; "runtime" is "system".

use anyhow::{Context, Result};
use robonix_scribe::warn;
use serde::Deserialize;
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};

/// Preferred per-package manifest filename. Legacy `robonix_manifest.yaml`
/// is also accepted by [`detect_manifest_path`].
pub const MANIFEST_FILE: &str = "package_manifest.yaml";
pub const LEGACY_MANIFEST_FILE: &str = "robonix_manifest.yaml";
/// Manual of an [Agent Skill](https://agentskills.io/specification), the format
/// of Claude Code and Codex. It also serves as the skill's package manifest.
pub const SKILL_FILE: &str = "SKILL.md";
pub const SHARED_LIFECYCLE_DRIVER_CONTRACT: &str = "robonix/lifecycle/driver";

/// First-boot password passed only to the Keystone process.
pub const KEYSTONE_BOOTSTRAP_PASSWORD_ENV: &str = "ROBONIX_KEYSTONE_BOOTSTRAP_ADMIN_PASSWORD";
/// Bearer credential for the operator's CLI session.
pub const SESSION_TOKEN_ENV: &str = "ROBONIX_SESSION_TOKEN";

/// Cache directory name for a URL-backed deploy package.
///
/// The name comes from the repository, not the configured provider id: one
/// repository can supply more than one configured instance.
pub fn deploy_repo_dir_name(url: &str) -> String {
    url.trim_end_matches('/')
        .trim_end_matches(".git")
        .rsplit('/')
        .next()
        .filter(|segment| !segment.is_empty())
        .unwrap_or("pkg")
        .to_string()
}

/// Where a deployment finds a primitive, service or skill.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct DeploySource {
    /// Local package directory relative to the deployment.
    pub path: Option<PathBuf>,
    /// Git repository shared by all entries with this URL.
    pub url: Option<String>,
    /// Git ref requested at clone time.
    pub branch: Option<String>,
    /// Package directory relative to the repository root.
    pub pkgpath: Option<String>,
}

impl DeploySource {
    /// Entries without a package location are skipped by build and clean.
    pub fn is_unspecified(&self) -> bool {
        self.path.is_none() && self.url.is_none() && self.pkgpath.is_none()
    }

    /// Resolve before fetching for validation and again after cloning to check symlinks.
    pub fn package_dir(&self, manifest_dir: &Path, cache_root: &Path) -> Result<PathBuf> {
        let url = match (&self.path, &self.url) {
            (Some(path), None) => {
                anyhow::ensure!(
                    self.pkgpath.is_none(),
                    "`pkgpath` requires `url` and cannot accompany `path`"
                );
                return Ok(manifest_dir.join(path));
            }
            (None, Some(url)) => url,
            (Some(_), Some(_)) => {
                anyhow::bail!("package entry has both `path` and `url`; pick one")
            }
            (None, None) => anyhow::bail!("package entry has neither `path` nor `url`"),
        };
        let repo = deploy_repo_dir_name(url);
        anyhow::ensure!(
            repo != "." && repo != "..",
            "invalid repository directory {repo:?}"
        );
        let root = cache_root.join(repo);
        let Some(relative) = &self.pkgpath else {
            return Ok(root);
        };
        let path = Path::new(relative);
        anyhow::ensure!(
            !relative.is_empty()
                && path.components().all(|part| matches!(
                    part,
                    std::path::Component::Normal(_) | std::path::Component::CurDir
                )),
            "invalid `pkgpath` {relative:?}: expected a relative directory without `..`"
        );
        anyhow::ensure!(
            !root.is_symlink(),
            "checkout {} cannot be a symlink with `pkgpath`",
            root.display()
        );
        let package = root.join(path);
        if root.try_exists()? {
            let resolved = package
                .canonicalize()
                .with_context(|| format!("resolve `pkgpath` {relative:?} in {}", root.display()))?;
            anyhow::ensure!(
                resolved.starts_with(root.canonicalize()?) && resolved.is_dir(),
                "`pkgpath` {relative:?} must select a directory inside {}",
                root.display()
            );
        }
        Ok(package)
    }
}

/// Entries with the same cache directory share its clone, so they must name the
/// same repository and branch.
pub fn ensure_one_source_per_clone<'a>(
    entries: impl IntoIterator<Item = (&'a str, Option<&'a str>)>,
) -> Result<()> {
    let mut sources = HashMap::new();
    for (url, branch) in entries {
        let repo = url.trim_end_matches('/').trim_end_matches(".git");
        let dir = deploy_repo_dir_name(url);
        let (first_repo, first) = *sources.entry(dir.clone()).or_insert((repo, branch));
        anyhow::ensure!(
            first_repo == repo,
            "{first_repo} and {repo} would both be cloned to `{dir}`: clone one of them yourself and use `path`"
        );
        anyhow::ensure!(
            first == branch,
            "entries that use {url} must all set the same `branch`: found {} and {}",
            first.unwrap_or("none"),
            branch.unwrap_or("none")
        );
    }
    Ok(())
}

/// Single source of truth for which `system:` keys are shipped binaries
/// rather than packages under `<robonix_source>/system/<key>/`.
pub const SYSTEM_BUILTINS: &[&str] = &[
    "atlas", "chronos", "sentinel", "executor", "keystone", "pilot", "liaison", "soma", "vitals",
];

pub fn is_builtin_system(name: &str) -> bool {
    SYSTEM_BUILTINS.contains(&name)
}

/// Deployment manifests may disable any built-in component outside this list.
pub const SYSTEM_REQUIRED: &[&str] = &["atlas", "executor", "soma"];

/// Whether a deployment entry says `status: disabled`. `enabled`, or no
/// `status` at all, means on; any other value is a mistake worth stopping
/// for rather than guessing at.
pub fn entry_disabled(entry: &serde_yaml::Value, at: &str) -> Result<bool> {
    match entry.get("status") {
        None => Ok(false),
        Some(v) => match v.as_str() {
            Some("enabled") => Ok(false),
            Some("disabled") => Ok(true),
            _ => anyhow::bail!("{at}: status must be `enabled` or `disabled`, not {v:?}"),
        },
    }
}

/// Remove disabled entries from the expanded deployment and return their
/// names for CLI reporting. Atlas, executor and soma are required
/// ([`SYSTEM_REQUIRED`]): without them nothing else runs.
pub fn drop_disabled(root: &mut serde_yaml::Value) -> Result<Vec<String>> {
    let mut dropped = Vec::new();
    let Some(map) = root.as_mapping_mut() else {
        return Ok(dropped);
    };
    for section in ["primitive", "service", "skill"] {
        let Some(entries) = map.get_mut(section).and_then(|v| v.as_sequence_mut()) else {
            continue;
        };
        let mut kept = Vec::with_capacity(entries.len());
        for (i, entry) in std::mem::take(entries).into_iter().enumerate() {
            let at = format!("{section}[{i}]");
            if entry_disabled(&entry, &at)? {
                let name = entry.get("name").and_then(|n| n.as_str()).unwrap_or(&at);
                dropped.push(format!("{section} {name}"));
            } else {
                kept.push(entry);
            }
        }
        *entries = kept;
    }
    if let Some(system) = map.get_mut("system").and_then(|v| v.as_mapping_mut()) {
        let keys: Vec<serde_yaml::Value> = system.keys().cloned().collect();
        for key in keys {
            let name = key.as_str().unwrap_or_default().to_string();
            let at = format!("system.{name}");
            let entry = &system[&key];
            if entry_disabled(entry, &at)? {
                if SYSTEM_REQUIRED.contains(&name.as_str()) {
                    anyhow::bail!("{at}: atlas, executor and soma cannot be disabled");
                }
                system.remove(&key);
                dropped.push(format!("system {name}"));
            }
        }
    }
    Ok(dropped)
}

/// Prepare the same deployment as the CLI without reporting skipped entries.
pub fn prepare_deployment_manifest(
    root: serde_yaml::Value,
    robonix_source_path: Option<&Path>,
) -> Result<serde_yaml::Value> {
    let (prepared, _) = prepare_deployment_manifest_with_skips(root, robonix_source_path)?;
    Ok(prepared)
}

/// Apply deployment `env`, expand `$VAR` and `${VAR}`, then remove disabled
/// entries and return their names so the CLI reports exactly what it skips.
pub fn prepare_deployment_manifest_with_skips(
    mut root: serde_yaml::Value,
    robonix_source_path: Option<&Path>,
) -> Result<(serde_yaml::Value, Vec<String>)> {
    if std::env::var_os("ROBONIX_SOURCE_PATH").is_none()
        && let Some(path) = robonix_source_path
    {
        // This runs before package child processes start.
        unsafe { std::env::set_var("ROBONIX_SOURCE_PATH", path) };
    }
    let env: HashMap<String, String> = root
        .get("env")
        .cloned()
        .map(serde_yaml::from_value)
        .transpose()
        .context("parse top-level env")?
        .unwrap_or_default();
    let expanded: Vec<(&String, String)> = env
        .iter()
        .filter(|(key, _)| {
            !matches!(
                key.as_str(),
                KEYSTONE_BOOTSTRAP_PASSWORD_ENV | SESSION_TOKEN_ENV
            )
        })
        .map(|(key, value)| (key, expand_deployment_env(value)))
        .collect();
    for (key, value) in expanded {
        unsafe { std::env::set_var(key, value) };
    }
    expand_deployment_yaml(&mut root);
    let skipped = drop_disabled(&mut root)?;
    Ok((root, skipped))
}

/// Validate package instance identities in one deployment.
///
/// Every primitive, service, and skill entry ``name`` becomes an Atlas provider
/// id. The ids must therefore be non-empty, whitespace-normalized, and unique
/// across package sections. Built-in system processes resolve their provider
/// ids through component-specific configuration and are checked against the
/// live Atlas registry when package startup begins.
pub fn validate_deployment_instance_names(root: &serde_yaml::Value) -> Result<()> {
    let mut seen = HashSet::new();
    let mut record = |name: &str, location: &str| -> Result<()> {
        let trimmed = name.trim();
        if trimmed.is_empty() {
            anyhow::bail!("{location} must declare a non-empty `name`");
        }
        if name != trimmed {
            anyhow::bail!("{location} `name` must not contain leading or trailing whitespace");
        }
        if !seen.insert(name.to_string()) {
            anyhow::bail!(
                "duplicate deployment instance name '{name}' at {location}; \
                 every primitive, service, and skill instance must be unique"
            );
        }
        Ok(())
    };

    for section in ["primitive", "service", "skill"] {
        let Some(entries) = root.get(section) else {
            continue;
        };
        let entries = entries
            .as_sequence()
            .ok_or_else(|| anyhow::anyhow!("deployment `{section}` must be a list"))?;
        for (index, entry) in entries.iter().enumerate() {
            let name = entry
                .get("name")
                .and_then(serde_yaml::Value::as_str)
                .unwrap_or("");
            record(name, &format!("{section}[{index}]"))?;
        }
    }
    Ok(())
}

pub fn expand_deployment_env(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'$' && i + 1 < bytes.len() {
            if bytes[i + 1] == b'{' {
                if let Some(end) = s[i + 2..].find('}') {
                    out.push_str(&std::env::var(&s[i + 2..i + 2 + end]).unwrap_or_default());
                    i = i + 2 + end + 1;
                    continue;
                }
            } else if bytes[i + 1].is_ascii_alphabetic() || bytes[i + 1] == b'_' {
                let start = i + 1;
                let mut end = start;
                while end < bytes.len()
                    && (bytes[end].is_ascii_alphanumeric() || bytes[end] == b'_')
                {
                    end += 1;
                }
                out.push_str(&std::env::var(&s[start..end]).unwrap_or_default());
                i = end;
                continue;
            }
        }
        let ch = s[i..].chars().next().expect("non-empty by loop guard");
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

/// Split deployment-owned package fields from a non-builtin `system:`
/// package's runtime configuration.
///
/// The canonical shape mirrors primitive/service/skill entries:
/// `manifest:` selects the package manifest and nested `config:` is delivered
/// through Driver(CMD_INIT). Historical system entries put config keys beside
/// `manifest`; keep accepting those keys with a migration warning. If both
/// forms are present, nested `config:` wins on duplicate keys so deployments
/// can migrate incrementally without changing runtime values.
pub fn split_system_package_config(
    value: &serde_yaml::Value,
) -> Result<(Option<String>, serde_yaml::Value)> {
    let Some(source) = value.as_mapping() else {
        return Ok((None, value.clone()));
    };
    let mut fields = source.clone();
    let manifest_key = serde_yaml::Value::String("manifest".to_string());
    let config_key = serde_yaml::Value::String("config".to_string());
    let manifest = match fields.remove(&manifest_key) {
        Some(raw_manifest) => Some(
            raw_manifest
                .as_str()
                .map(str::trim)
                .filter(|name| !name.is_empty())
                .ok_or_else(|| {
                    anyhow::anyhow!("system package `manifest` must be a non-empty string")
                })?
                .to_string(),
        ),
        None => None,
    };

    let nested = fields.remove(&config_key);
    if nested.is_none() {
        if !fields.is_empty() {
            warn!(
                "system package uses deprecated flat runtime config keys; move them under `config:` (flat keys remain supported for compatibility)"
            );
        }
        return Ok((manifest, serde_yaml::Value::Mapping(fields)));
    }

    let nested = nested.expect("checked as present above");
    let nested = match nested {
        serde_yaml::Value::Null => serde_yaml::Mapping::new(),
        serde_yaml::Value::Mapping(mapping) => mapping,
        _ => anyhow::bail!("system package `config` must be a mapping"),
    };
    if !fields.is_empty() {
        warn!(
            "system package mixes deprecated flat runtime config keys with nested `config:`; nested values take precedence"
        );
    }
    for (key, value) in nested {
        fields.insert(key, value);
    }
    Ok((manifest, serde_yaml::Value::Mapping(fields)))
}

fn expand_deployment_yaml(value: &mut serde_yaml::Value) {
    match value {
        serde_yaml::Value::String(s) => *s = expand_deployment_env(s),
        serde_yaml::Value::Sequence(sequence) => {
            for item in sequence {
                expand_deployment_yaml(item);
            }
        }
        serde_yaml::Value::Mapping(mapping) => {
            for (_, item) in mapping.iter_mut() {
                expand_deployment_yaml(item);
            }
        }
        _ => {}
    }
}

#[derive(Debug, Clone)]
pub struct DetectedManifest {
    pub path: PathBuf,
    pub manifest: Manifest,
}

#[derive(Debug, Clone)]
pub struct PackageSummary {
    pub name: String,
    pub version: String,
    pub capabilities: Vec<String>,
    pub depends: Vec<String>,
}

#[derive(Debug, Clone, Default)]
pub struct Manifest {
    pub manifest_version: u32,
    pub package: Package,
    pub build: String,
    pub start: String,
    pub stop: String,
    pub capabilities: Vec<CapabilityRef>,
    /// Panels exported by the package for Client Gateway.
    pub panels: Vec<Panel>,
    pub depends: Vec<DependsRef>,
    /// True iff the manifest was parsed from legacy fields (id/nodes/build.script).
    /// `rbnx` prints a deprecation warning in this case.
    pub is_legacy: bool,
}

/// A user-facing panel exported by a package.
#[derive(Debug, Clone, Deserialize)]
pub struct Panel {
    /// Stable name within the package.
    pub name: String,
    /// Title shown in Studio.
    pub title: String,
    /// Link type, also used as the protocol when protocol is omitted.
    #[serde(rename = "type", alias = "kind")]
    pub kind: String,
    /// Upstream protocol: HTTP, RTSP or VNC (lowercase in the manifest).
    #[serde(default)]
    pub protocol: String,
    /// Upstream host, defaulting to IPv4 loopback.
    pub host: Option<String>,
    /// Default upstream port.
    pub port: Option<u16>,
    /// Deployment configuration key overriding the default host.
    pub host_config: Option<String>,
    /// Deployment configuration key overriding the default port; zero disables the Link.
    pub port_config: Option<String>,
    /// Environment fallback for the host, below deployment configuration.
    pub host_env: Option<String>,
    /// Environment fallback for the port, below deployment configuration.
    pub port_env: Option<String>,
    /// HTTP or RTSP upstream path, defaulting to the root.
    pub path: Option<String>,
    /// Existing WebRTC signaling endpoint for an RTSP Link.
    pub webrtc_url: Option<String>,
    /// Additional browser-reachable host advertised for WebRTC.
    pub advertise_host: Option<String>,
    /// Labels associated with the Link in Studio.
    #[serde(default)]
    pub tags: Vec<String>,
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct Package {
    /// New spec: `package.name`. Legacy spec allowed a separate `package.id`
    /// — if present and `name` is missing, we fall back to `id`.
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub id: Option<String>,
    #[serde(default)]
    pub version: String,
    /// Legacy publisher label retained for manifest compatibility. It is not
    /// used as package identity or Catalog metadata; new manifests should use
    /// `name`, `tags`, and `maintainers` instead.
    #[serde(default)]
    pub vendor: String,
    #[serde(default)]
    pub description: String,
    #[serde(default)]
    pub tags: Vec<String>,
    #[serde(default)]
    pub maintainers: Vec<String>,
    #[serde(default)]
    pub license: String,
}

/// A contract and the transports served by this package.
#[derive(Debug, Clone, Deserialize)]
pub struct CapabilityRef {
    /// Contract id (matches one of the TOMLs under `capabilities/`).
    pub name: String,
    /// Declared transports; empty only for manifests that omit the field.
    #[serde(default, deserialize_with = "deserialize_transports")]
    pub transport: Vec<String>,
    /// Optional path to a package-local TOML that overrides / defines
    /// this capability (for experimental providers not yet in the official
    /// capabilities directory). Relative to the package root.
    #[serde(default, alias = "definition")]
    pub path: Option<String>,
}

fn deserialize_transports<'de, D>(deserializer: D) -> std::result::Result<Vec<String>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum Transports {
        One(String),
        Many(Vec<String>),
    }
    let transports = match Transports::deserialize(deserializer)? {
        Transports::One(value) => vec![value],
        Transports::Many(values) => values,
    };
    if transports.is_empty() {
        return Err(serde::de::Error::custom("transport list must not be empty"));
    }
    let mut seen = HashSet::new();
    for transport in &transports {
        if !matches!(transport.as_str(), "mcp" | "grpc" | "ros2") {
            return Err(serde::de::Error::custom(format!(
                "invalid transport '{transport}'; expected mcp, grpc or ros2"
            )));
        }
        if !seen.insert(transport) {
            return Err(serde::de::Error::custom(format!(
                "duplicate transport '{transport}'"
            )));
        }
    }
    Ok(transports)
}

/// One entry under a package's `depends:` list. Models a *source / lib*
/// dependency (think Linux kernel module SOFT_DEPS) — i.e. another
/// package whose codegen output / Python package this package needs at
/// build or import time. NOT a boot-order dependency.
///
/// `name` is required (the depended-on package's `package.name`).
/// Exactly one of `path` / `url` should be set:
///   - `path`: filesystem path relative to this package's manifest dir
///   - `url`:  git URL (cloned to `<pkg>/rbnx-build/deps/<name>/` on first build)
///     Neither set means "expect it to already be installed / on PYTHONPATH".
#[derive(Debug, Clone, Deserialize)]
pub struct DependsRef {
    pub name: String,
    #[serde(default)]
    pub path: Option<String>,
    #[serde(default)]
    pub url: Option<String>,
    #[serde(default)]
    pub branch: Option<String>,
}

// ── raw shape accepting both old and new ────────────────────────────────

#[derive(Debug, Clone, Deserialize, Default)]
struct RawManifest {
    #[serde(rename = "manifestVersion", default)]
    manifest_version: u32,
    #[serde(default)]
    package: Package,
    /// Accept either a plain shell string (new) or `{ script: <path> }` (legacy).
    #[serde(default)]
    build: Option<BuildField>,
    /// New: top-level shell string.
    #[serde(default)]
    start: Option<String>,
    /// Optional package-owned cleanup command, symmetric with `start`.
    #[serde(default)]
    stop: Option<String>,
    /// Legacy: list of nodes, each with its own `start` block.
    #[serde(default)]
    nodes: Vec<LegacyNode>,
    #[serde(default)]
    capabilities: Vec<CapabilityRef>,
    panels: Option<Vec<Panel>>,
    /// Legacy package-owned Studio links. New manifests use top-level `panels`.
    #[serde(default)]
    visualization: Option<LegacyVisualization>,
    #[serde(default)]
    depends: Vec<DependsRef>,
    /// Legacy `provider_id:` field. Removed from spec — accepted by serde but
    /// ignored. rbnx-boot now discovers the provider_id by polling atlas for any provider
    /// that registered after `start.sh` spawned. Future warning: emit deprecation.
    #[serde(default)]
    #[allow(dead_code)]
    provider_id: Option<String>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(untagged)]
enum BuildField {
    Shell(String),
    Script { script: String },
}

#[derive(Debug, Clone, Deserialize)]
struct LegacyNode {
    #[serde(default)]
    #[allow(dead_code)]
    id: String,
    #[serde(default, rename = "type")]
    #[allow(dead_code)]
    node_type: Option<String>,
    #[serde(default)]
    start: String,
}

#[derive(Debug, Clone, Deserialize, Default)]
struct LegacyVisualization {
    #[serde(default)]
    links: Vec<Panel>,
}

/// Locate a package's manifest file inside `package_root`.
///
/// `override_name` lets a deploy entry select a non-default manifest file
/// (the `manifest:` field on a deploy `PackageEntry`) so one package can
/// ship per-deployment-target variants — e.g. `package_manifest.yaml`
/// (x86 + docker), `package_manifest.jetson-native.yaml`, and
/// `package_manifest.jetson-docker.yaml`, each with its own build/start —
/// without changing the manifest schema itself. When set, the named file
/// MUST exist (a typo'd target should fail loud, not silently fall back to
/// the default manifest and build the wrong thing). When `None`, the
/// default `package_manifest.yaml` (then legacy) is used as before. A directory
/// with neither is a package if it has a [`SKILL_FILE`].
pub fn detect_manifest_path(package_root: &Path, override_name: Option<&str>) -> Result<PathBuf> {
    if let Some(name) = override_name {
        let p = package_root.join(name);
        if p.is_file() {
            return Ok(p);
        }
        anyhow::bail!(
            "manifest override `{name}` not found in {} — the deploy entry's \
             `manifest:` field names a file the package does not ship",
            package_root.display()
        );
    }
    let new_path = package_root.join(MANIFEST_FILE);
    if new_path.exists() {
        return Ok(new_path);
    }
    let legacy = package_root.join(LEGACY_MANIFEST_FILE);
    if legacy.exists() {
        return Ok(legacy);
    }
    let skill = package_root.join(SKILL_FILE);
    if skill.is_file() {
        return Ok(skill);
    }
    anyhow::bail!(
        "{} has no {MANIFEST_FILE} (or legacy {LEGACY_MANIFEST_FILE}) and no {SKILL_FILE}",
        package_root.display()
    )
}

pub fn is_skill_file(manifest_path: &Path) -> bool {
    manifest_path.file_name().is_some_and(|n| n == SKILL_FILE)
}

/// Manual of a skill without a process: the `SKILL.md` itself, or the
/// `CAPABILITY.md` beside the manifest.
pub fn skill_manual_path(manifest_path: &Path) -> PathBuf {
    if is_skill_file(manifest_path) {
        manifest_path.to_path_buf()
    } else {
        manifest_path.with_file_name("CAPABILITY.md")
    }
}

/// Read the manifest fields of an Agent Skill from its frontmatter. The spec
/// requires `name` and `description`; the rest is optional.
fn parse_skill_file(content: &str) -> Result<Manifest> {
    #[derive(Deserialize)]
    struct Frontmatter {
        name: String,
        description: String,
        license: Option<String>,
    }
    let yaml = content
        .trim_start_matches('\u{feff}')
        .strip_prefix("---")
        .and_then(|rest| rest.split_once("\n---"))
        .context("no YAML frontmatter between `---` lines")?
        .0;
    let skill: Frontmatter = serde_yaml::from_str(yaml)?;
    anyhow::ensure!(
        !skill.name.is_empty()
            && skill
                .name
                .chars()
                .all(|c| c.is_alphanumeric() || matches!(c, '-' | '_')),
        "skill name {:?} may only have letters, digits and hyphens",
        skill.name
    );
    Ok(Manifest {
        manifest_version: 1,
        package: Package {
            name: format!("robonix.skill.{}", skill.name.replace('-', "_")),
            version: "0.0.0".into(),
            description: skill.description,
            license: skill.license.unwrap_or_else(|| "NOASSERTION".into()),
            ..Default::default()
        },
        ..Default::default()
    })
}

pub fn detect_and_load(
    package_root: &Path,
    override_name: Option<&str>,
) -> Result<DetectedManifest> {
    let path = detect_manifest_path(package_root, override_name)?;
    let manifest = load_from_path(&path)?;
    Ok(DetectedManifest { path, manifest })
}

pub fn load_from_path(manifest_path: &Path) -> Result<Manifest> {
    let content = std::fs::read_to_string(manifest_path)
        .with_context(|| format!("Failed to read manifest: {}", manifest_path.display()))?;
    if is_skill_file(manifest_path) {
        return parse_skill_file(&content)
            .with_context(|| format!("Failed to parse skill: {}", manifest_path.display()));
    }
    let raw: RawManifest = serde_yaml::from_str(&content)
        .with_context(|| format!("Failed to parse manifest: {}", manifest_path.display()))?;
    let manifest = normalize(raw, manifest_path);
    manifest.validate_capabilities(manifest_path.parent().unwrap_or(Path::new(".")))?;
    Ok(manifest)
}

fn normalize(raw: RawManifest, manifest_path: &Path) -> Manifest {
    let mut is_legacy = false;
    let filename_is_legacy = manifest_path
        .file_name()
        .and_then(|n| n.to_str())
        .map(|s| s == LEGACY_MANIFEST_FILE)
        .unwrap_or(false);

    // package.name fallback to package.id (legacy used id as canonical name).
    let mut package = raw.package;
    if package.name.trim().is_empty()
        && let Some(id) = &package.id
        && !id.trim().is_empty()
    {
        package.name = id.clone();
        is_legacy = true;
    }

    // build: string (new) or { script } (legacy).
    let build = match raw.build {
        Some(BuildField::Shell(s)) => s,
        Some(BuildField::Script { script }) => {
            is_legacy = true;
            format!("bash {script}")
        }
        None => String::new(),
    };

    // start: top-level string (new) or concatenate nodes (legacy).
    let start = match (raw.start, raw.nodes.is_empty()) {
        (Some(s), _) => s,
        (None, false) => {
            is_legacy = true;
            // Concatenate legacy node start blocks. Each block gets wrapped
            // in a subshell and backgrounded; a `wait` at the end keeps
            // `rbnx start` alive until all nodes exit. This is a best-effort
            // port — for deterministic deploys, migrate to the new spec.
            let parts: Vec<String> = raw
                .nodes
                .iter()
                .filter(|n| !n.start.trim().is_empty())
                .map(|n| format!("( {} ) &", n.start.trim()))
                .collect();
            if parts.is_empty() {
                String::new()
            } else {
                format!("{}\nwait", parts.join("\n"))
            }
        }
        (None, true) => String::new(),
    };

    let stop = raw.stop.unwrap_or_default();

    if filename_is_legacy {
        is_legacy = true;
    }

    let panels = raw.panels.unwrap_or_else(|| {
        raw.visualization
            .map_or_else(Vec::new, |legacy| legacy.links)
    });

    Manifest {
        manifest_version: raw.manifest_version,
        package,
        build,
        start,
        stop,
        capabilities: raw.capabilities,
        panels,
        depends: raw.depends,
        is_legacy,
    }
}

impl Manifest {
    fn validate_capabilities(&self, package_root: &Path) -> Result<()> {
        let mut names = HashSet::new();
        for capability in &self.capabilities {
            if !names.insert(&capability.name) {
                anyhow::bail!(
                    "package '{}': repeated capability contract '{}'",
                    self.package.name,
                    capability.name
                );
            }
            if capability.transport.is_empty() {
                crate::output::warning(&format!(
                    "package '{}': capability '{}' is missing `transport`; declare mcp, grpc or ros2 (or a non-empty list)",
                    self.package.name, capability.name
                ));
            }
        }

        if self.capabilities.iter().all(|c| c.transport.is_empty()) {
            return Ok(());
        }
        let mut roots = Vec::new();
        let source = std::env::var_os("ROBONIX_SOURCE_PATH")
            .map(PathBuf::from)
            .or_else(|| {
                package_root
                    .ancestors()
                    .find(|root| {
                        root.join("Cargo.toml").is_file() && root.join("capabilities").is_dir()
                    })
                    .map(Path::to_path_buf)
            })
            .or_else(|| {
                let path = crate::Config::config_file_path().ok()?;
                let content = std::fs::read_to_string(path).ok()?;
                serde_yaml::from_str::<crate::Config>(&content)
                    .ok()?
                    .robonix_source_path
            });
        if let Some(source) = source {
            roots.push(source.join("capabilities"));
        }
        roots.push(package_root.join("capabilities"));
        let roots: Vec<&Path> = roots
            .iter()
            .filter(|root| root.is_dir())
            .map(PathBuf::as_path)
            .collect();
        let contracts =
            robonix_atlas::contract_registry::ContractRegistry::load_from_capability_roots(&roots)?;
        for capability in &self.capabilities {
            let local = capability.path.as_ref().map(|path| package_root.join(path));
            let explicit_mode = if let Some(path) = local.filter(|path| path.is_file()) {
                let value: toml::Value = toml::from_str(&std::fs::read_to_string(&path)?)
                    .with_context(|| format!("parse contract {}", path.display()))?;
                value
                    .get("mode")
                    .and_then(|v| v.get("type"))
                    .and_then(toml::Value::as_str)
                    .map(str::to_string)
            } else {
                None
            };
            let Some(mode) = explicit_mode.as_deref().or_else(|| {
                contracts
                    .get(&capability.name)
                    .map(|contract| contract.mode.as_str())
            }) else {
                continue;
            };
            for transport in &capability.transport {
                let allowed = match mode {
                    "rpc" => true,
                    "rpc_server_stream" | "rpc_client_stream" | "rpc_bidirectional_stream" => {
                        transport == "grpc"
                    }
                    "topic_out" | "topic_in" => transport == "grpc" || transport == "ros2",
                    _ => false,
                };
                if !allowed {
                    anyhow::bail!(
                        "package '{}': capability '{}' transport '{}' is incompatible with contract mode '{}'",
                        self.package.name,
                        capability.name,
                        transport,
                        mode
                    );
                }
            }
        }
        Ok(())
    }

    /// Return the Driver written in `capabilities:`, if any.
    pub fn explicit_lifecycle_driver_contract(&self) -> Result<Option<&str>> {
        let drivers = self
            .capabilities
            .iter()
            .filter(|capability| capability.name.ends_with("/driver"))
            .map(|capability| capability.name.as_str())
            .collect::<Vec<_>>();
        if drivers.len() > 1 {
            anyhow::bail!(
                "package '{}' declares multiple lifecycle Driver contracts: {}; declare at most one shared or legacy Driver, never both",
                self.package.name,
                drivers.join(", ")
            );
        }
        Ok(drivers.first().copied())
    }

    /// Resolve the lifecycle contract selected by this package manifest.
    ///
    /// Omission selects the shared Driver so every current provider has a
    /// managed lifecycle. An explicitly declared legacy namespace Driver is
    /// preserved exactly. Runtime launchers may select the exact legacy
    /// namespace Driver when an older generated package lacks the shared
    /// binding; if neither binding exists, startup fails.
    pub fn selected_lifecycle_driver_contract(&self) -> Result<&str> {
        Ok(self
            .explicit_lifecycle_driver_contract()?
            .unwrap_or(SHARED_LIFECYCLE_DRIVER_CONTRACT))
    }

    /// Namespace of a skill that is only a `CAPABILITY.md` and its scripts.
    ///
    /// Such a package has no `start` and declares no capability, so no process
    /// states its namespace: `robonix.skill.code_tools` is
    /// `robonix/skill/code_tools`. Returns `None` for every other package.
    pub fn manual_skill_namespace(&self) -> Option<String> {
        let name = self.package.name.strip_prefix("robonix.skill.")?;
        (!name.is_empty() && self.start.trim().is_empty() && self.capabilities.is_empty())
            .then(|| format!("robonix/skill/{}", name.replace('.', "/")))
    }

    pub fn validate_and_summarize(&self) -> Result<PackageSummary> {
        if self.manifest_version == 0 {
            anyhow::bail!("Invalid 'manifestVersion': must be >= 1");
        }
        let p = &self.package;
        for (name, val) in [
            ("package.name", &p.name),
            ("package.version", &p.version),
            ("package.description", &p.description),
            ("package.license", &p.license),
        ] {
            if val.trim().is_empty() {
                anyhow::bail!("Missing '{name}' in manifest");
            }
        }
        // `build` remains optional — packages that ship pre-built binaries
        // can omit it. `start` is required unless the package is a skill with
        // nothing to run.
        if self.start.trim().is_empty() && self.manual_skill_namespace().is_none() {
            anyhow::bail!(
                "manifest.start is required (shell string, run at package root). \
                 If migrating from the legacy spec with `nodes: [...]`, either \
                 concatenate their start blocks into one top-level `start:` or \
                 split into multiple packages."
            );
        }

        // Validate lifecycle selection in every package entry point (build,
        // install, start and validate), before any provider is launched.
        self.selected_lifecycle_driver_contract()?;

        if self.is_legacy {
            warn!(
                "package '{}' uses legacy manifest fields (package.id / nodes[] / \
                 build.script / robonix_manifest.yaml). These still work but are \
                 deprecated — migrate to the new spec (package_manifest.yaml with \
                 top-level build/start strings + capabilities).",
                self.package.name
            );
        }

        Ok(PackageSummary {
            name: p.name.clone(),
            version: p.version.clone(),
            capabilities: self.capabilities.iter().map(|c| c.name.clone()).collect(),
            depends: self.depends.iter().map(|d| d.name.clone()).collect(),
        })
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn disabled_entries_leave_the_deployment_and_say_so() {
        let mut root: serde_yaml::Value = serde_yaml::from_str(
            "primitive:\n  - {name: cam, path: cam}\n  - {name: arm, path: arm, status: disabled}\n\
             service:\n  - {name: memory, url: https://x/m.git, status: enabled}\n\
             skill:\n  - {name: find, url: https://x/f.git, status: disabled}\n\
             system:\n  atlas: {status: enabled}\n  pilot: {}\n  scene: {status: disabled}\n  vitals: {status: disabled}\n",
        )
        .unwrap();
        let dropped = drop_disabled(&mut root).unwrap();
        assert_eq!(
            dropped,
            [
                "primitive arm",
                "skill find",
                "system scene",
                "system vitals"
            ]
        );
        assert!(root["system"].get("vitals").is_none() && root["system"].get("atlas").is_some());
        assert_eq!(root["primitive"].as_sequence().unwrap().len(), 1);
        assert_eq!(root["service"].as_sequence().unwrap().len(), 1);
        assert!(root["skill"].as_sequence().unwrap().is_empty());
        assert!(root["system"].get("scene").is_none() && root["system"].get("pilot").is_some());
    }

    #[test]
    fn a_misspelt_status_or_a_disabled_required_component_stops_the_boot() {
        let mut typo: serde_yaml::Value =
            serde_yaml::from_str("service:\n  - {name: m, path: m, status: off}\n").unwrap();
        assert!(
            drop_disabled(&mut typo)
                .unwrap_err()
                .to_string()
                .contains("service[0]")
        );
        for name in SYSTEM_REQUIRED {
            let mut required: serde_yaml::Value =
                serde_yaml::from_str(&format!("system:\n  {name}: {{status: disabled}}\n"))
                    .unwrap();
            assert!(drop_disabled(&mut required).is_err(), "{name}");
        }
    }

    use super::*;

    fn load_transport_manifest(capabilities: &str, mode: Option<&str>) -> Result<Manifest> {
        let root = std::env::temp_dir().join(format!("rbnx-transport-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir_all(root.join("capabilities")).unwrap();
        if let Some(mode) = mode {
            std::fs::write(
                root.join("capabilities/example.v1.toml"),
                format!("[contract]\nid = 'test/contract'\n[mode]\ntype = '{mode}'\n"),
            )
            .unwrap();
        }
        let path = root.join(MANIFEST_FILE);
        std::fs::write(
            &path,
            format!(
                "manifestVersion: 1\npackage:\n  name: test.package\n  version: 1.0.0\n  description: Test package\n  license: MIT\nstart: 'true'\ncapabilities:\n{capabilities}\n"
            ),
        )
        .unwrap();
        let result = load_from_path(&path);
        std::fs::remove_dir_all(root).unwrap();
        result
    }

    #[test]
    fn capability_transports_accept_scalar_list_and_missing() {
        for (field, expected) in [
            ("transport: mcp", vec!["mcp"]),
            ("transport: [grpc, ros2]", vec!["grpc", "ros2"]),
            ("", vec![]),
        ] {
            let manifest = load_transport_manifest(
                &format!("  - name: test/contract\n    {field}"),
                Some("rpc"),
            )
            .unwrap();
            assert_eq!(manifest.manifest_version, 1);
            assert_eq!(manifest.capabilities[0].transport, expected);
            manifest.validate_and_summarize().unwrap();
        }
    }

    #[test]
    fn legacy_visualization_links_remain_available_when_panels_are_absent() {
        let root =
            std::env::temp_dir().join(format!("rbnx-legacy-panels-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir_all(&root).unwrap();
        let path = root.join(MANIFEST_FILE);
        std::fs::write(
            &path,
            "manifestVersion: 1\npackage:\n  name: test.package\n  version: 1.0.0\n  description: Test package\n  license: MIT\nstart: 'true'\nvisualization:\n  links:\n    - name: scene\n      title: Scene\n      type: http\n      port: 4880\n",
        )
        .unwrap();

        let manifest = load_from_path(&path).unwrap();
        assert_eq!(manifest.panels.len(), 1);
        assert_eq!(manifest.panels[0].name, "scene");
        assert_eq!(manifest.panels[0].title, "Scene");
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn explicitly_empty_panels_take_precedence_over_legacy_links() {
        let root = std::env::temp_dir().join(format!("rbnx-empty-panels-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir_all(&root).unwrap();
        let path = root.join(MANIFEST_FILE);
        std::fs::write(
            &path,
            "manifestVersion: 1\npackage:\n  name: test.package\n  version: 1.0.0\n  description: Test package\n  license: MIT\nstart: 'true'\npanels: []\nvisualization:\n  links:\n    - name: scene\n      title: Scene\n      type: http\n      port: 4880\n",
        )
        .unwrap();

        let manifest = load_from_path(&path).unwrap();
        assert!(manifest.panels.is_empty());
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn invalid_or_duplicate_transports_are_rejected() {
        for field in [
            "transport: http",
            "transport: [grpc, http]",
            "transport: []",
            "transport: [grpc, grpc]",
            "transport: 42",
            "transport: null",
        ] {
            assert!(
                load_transport_manifest(&format!("  - name: test/contract\n    {field}"), None)
                    .is_err(),
                "{field}"
            );
        }
    }

    #[test]
    fn repeated_contracts_are_rejected_even_with_different_transports() {
        let error = load_transport_manifest(
            "  - {name: test/contract, transport: grpc}\n  - {name: test/contract, transport: ros2}",
            None,
        )
        .unwrap_err();
        assert!(
            error
                .to_string()
                .contains("repeated capability contract 'test/contract'")
        );
    }

    #[test]
    fn transports_must_fit_contract_mode_when_known() {
        for (mode, allowed) in [
            ("rpc", vec!["mcp", "grpc", "ros2"]),
            ("rpc_server_stream", vec!["grpc"]),
            ("rpc_client_stream", vec!["grpc"]),
            ("rpc_bidirectional_stream", vec!["grpc"]),
            ("topic_out", vec!["grpc", "ros2"]),
            ("topic_in", vec!["grpc", "ros2"]),
        ] {
            for transport in ["mcp", "grpc", "ros2"] {
                let result = load_transport_manifest(
                    &format!("  - {{name: test/contract, transport: {transport}}}"),
                    Some(mode),
                );
                if allowed.contains(&transport) {
                    result.unwrap();
                } else {
                    let message = result.unwrap_err().to_string();
                    assert!(
                        message.contains("incompatible with contract mode"),
                        "{message}"
                    );
                    assert!(message.contains(mode) && message.contains(transport));
                }
            }
        }
        load_transport_manifest("  - {name: test/contract, transport: mcp}", None).unwrap();
    }

    #[test]
    fn only_a_skill_without_capabilities_may_omit_start() {
        let mut manifest =
            load_transport_manifest("  - {name: test/contract, transport: grpc}", Some("rpc"))
                .unwrap();
        manifest.start.clear();
        manifest.package.name = "robonix.skill.acme.inspect".into();
        assert!(manifest.validate_and_summarize().is_err());

        manifest.capabilities.clear();
        manifest.validate_and_summarize().unwrap();
        assert_eq!(
            manifest.manual_skill_namespace().as_deref(),
            Some("robonix/skill/acme/inspect")
        );

        manifest.package.name = "robonix.service.inspect".into();
        assert!(manifest.validate_and_summarize().is_err());
    }

    #[test]
    fn an_agent_skill_is_a_package_without_a_manifest() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        assert!(detect_and_load(root, None).is_err());

        std::fs::create_dir_all(root.join("skills/motion-planning")).unwrap();
        let skill = "---\nname: motion-planning\ndescription: >-\n  Plans paths.\n  \
                     Use for arms.\nallowed-tools: Bash Read\nmetadata:\n  publisher: acme\n---\n\n# Plan\n";
        std::fs::write(root.join("skills/motion-planning/SKILL.md"), skill).unwrap();
        let nested = "skills/motion-planning/SKILL.md";
        for (dir, name) in [
            (root.join("skills/motion-planning"), None),
            (root.to_path_buf(), Some(nested)),
        ] {
            let detected = detect_and_load(&dir, name).unwrap();
            detected.manifest.validate_and_summarize().unwrap();
            assert_eq!(
                detected.manifest.package.description,
                "Plans paths. Use for arms."
            );
            assert_eq!(
                detected.manifest.manual_skill_namespace().as_deref(),
                Some("robonix/skill/motion_planning")
            );
            assert_eq!(skill_manual_path(&detected.path), root.join(nested));
        }
        assert_eq!(
            skill_manual_path(Path::new("skills/a/package_manifest.yaml")),
            Path::new("skills/a/CAPABILITY.md")
        );

        for bad in [
            "# No frontmatter",
            "---\nname: a/b\ndescription: d\n---\n",
            "---\nname: a\n---\n",
        ] {
            assert!(parse_skill_file(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn pkgpath_stays_inside_the_checkout() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let cache = tmp.path().join("cache");
        let root = cache.join("robot");
        let mut source = DeploySource {
            url: Some("https://example.com/robot.git".into()),
            ..Default::default()
        };
        assert_eq!(source.package_dir(tmp.path(), &cache)?, root);
        for path in ["", "/tmp", "../outside", "a/../b"] {
            source.pkgpath = Some(path.into());
            assert!(source.package_dir(tmp.path(), &cache).is_err());
        }
        std::fs::create_dir_all(&root)?;
        source.pkgpath = Some("outside".into());
        assert!(source.package_dir(tmp.path(), &cache).is_err());
        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(tmp.path(), root.join("outside"))?;
            assert!(source.package_dir(tmp.path(), &cache).is_err());
            std::os::unix::fs::symlink(tmp.path(), cache.join("link"))?;
            source.url = Some("https://example.com/link".into());
            source.pkgpath = Some("cache".into());
            assert!(source.package_dir(tmp.path(), &cache).is_err());
        }
        source.url = None;
        source.path = Some("local".into());
        assert!(source.package_dir(tmp.path(), &cache).is_err());
        source.pkgpath = None;
        assert_eq!(
            source.package_dir(tmp.path(), &cache)?,
            tmp.path().join("local")
        );
        Ok(())
    }

    #[test]
    fn entries_sharing_a_clone_use_one_source() {
        let (a, a_git, b) = ("https://host/a", "https://host/a.git", "https://host/b");
        ensure_one_source_per_clone([(a, Some("x")), (a_git, Some("x")), (b, None)]).unwrap();
        assert!(ensure_one_source_per_clone([(a, Some("x")), (a_git, Some("y"))]).is_err());
        assert!(ensure_one_source_per_clone([(a, None), (a, Some("x"))]).is_err());
        assert!(ensure_one_source_per_clone([(a, None), ("https://other/a", None)]).is_err());
    }

    #[test]
    fn package_vendor_is_backward_compatible() {
        let raw: RawManifest = serde_yaml::from_str(
            r#"
manifestVersion: 1
package:
  name: com.robonix.system.scene
  version: 0.1.0
  vendor: robonix
  description: Legacy package metadata example.
  license: MulanPSL-2.0
start: bash scripts/start.sh
capabilities: []
"#,
        )
        .expect("legacy package.vendor must parse");

        let manifest = normalize(raw, Path::new("package_manifest.yaml"));

        assert_eq!(manifest.package.vendor, "robonix");
        manifest
            .validate_and_summarize()
            .expect("package.vendor must not invalidate an otherwise valid manifest");
    }

    #[test]
    fn system_package_manifest_is_separate_from_runtime_config() {
        let value: serde_yaml::Value = serde_yaml::from_str(
            r#"
manifest: package_manifest.jetson-native.yaml
config:
  camera_provider_id: front_camera
  web_port: 50107
"#,
        )
        .unwrap();

        let (manifest, config) = split_system_package_config(&value).unwrap();

        assert_eq!(
            manifest.as_deref(),
            Some("package_manifest.jetson-native.yaml")
        );
        assert_eq!(config["camera_provider_id"], "front_camera");
        assert_eq!(config["web_port"], 50107);
        assert!(config.get("manifest").is_none());
    }

    #[test]
    fn legacy_system_package_config_is_unchanged() {
        let value: serde_yaml::Value = serde_yaml::from_str(
            r#"
camera_provider_id: front_camera
web_port: 50107
"#,
        )
        .unwrap();

        let (manifest, config) = split_system_package_config(&value).unwrap();

        assert!(manifest.is_none());
        assert_eq!(config, value);
    }

    #[test]
    fn nested_system_config_wins_during_incremental_migration() {
        let value: serde_yaml::Value = serde_yaml::from_str(
            r#"
manifest: package_manifest.jetson-native.yaml
camera_provider_id: legacy_camera
legacy_only: kept
config:
  camera_provider_id: front_camera
  web_port: 50107
"#,
        )
        .unwrap();

        let (manifest, config) = split_system_package_config(&value).unwrap();

        assert_eq!(
            manifest.as_deref(),
            Some("package_manifest.jetson-native.yaml")
        );
        assert_eq!(config["camera_provider_id"], "front_camera");
        assert_eq!(config["legacy_only"], "kept");
        assert_eq!(config["web_port"], 50107);
        assert!(config.get("manifest").is_none());
        assert!(config.get("config").is_none());
    }

    #[test]
    fn system_package_config_rejects_non_mapping_values() {
        let value: serde_yaml::Value = serde_yaml::from_str("config: front_camera\n").unwrap();
        let error = split_system_package_config(&value).unwrap_err();
        assert!(error.to_string().contains("`config` must be a mapping"));
    }

    #[test]
    fn system_package_manifest_rejects_non_string_values() {
        let value: serde_yaml::Value = serde_yaml::from_str("manifest: 42\n").unwrap();
        let error = split_system_package_config(&value).unwrap_err();
        assert!(error.to_string().contains("must be a non-empty string"));
    }

    #[test]
    fn deployment_instance_names_are_unique_across_sections() {
        let valid: serde_yaml::Value = serde_yaml::from_str(
            r#"
system:
  scene: {}
primitive:
  - name: front_camera
    path: camera
  - name: wrist_camera
    path: camera
service:
  - name: navigation
    path: navigation
"#,
        )
        .unwrap();
        validate_deployment_instance_names(&valid).unwrap();

        let duplicate: serde_yaml::Value = serde_yaml::from_str(
            r#"
system:
  scene: {}
primitive:
  - name: scene
    path: camera
service:
  - name: scene
    path: scene
"#,
        )
        .unwrap();
        let error = validate_deployment_instance_names(&duplicate)
            .unwrap_err()
            .to_string();
        assert!(error.contains("duplicate deployment instance name 'scene'"));
    }

    #[test]
    fn deployment_instance_names_reject_outer_whitespace() {
        let manifest: serde_yaml::Value = serde_yaml::from_str(
            r#"
primitive:
  - name: " front_camera "
    path: camera
"#,
        )
        .unwrap();
        let error = validate_deployment_instance_names(&manifest)
            .unwrap_err()
            .to_string();
        assert!(error.contains("must not contain leading or trailing whitespace"));
    }

    #[test]
    fn deployment_package_instance_name_is_required() {
        let manifest: serde_yaml::Value = serde_yaml::from_str(
            r#"
primitive:
  - path: camera
"#,
        )
        .unwrap();
        let error = validate_deployment_instance_names(&manifest)
            .unwrap_err()
            .to_string();
        assert!(error.contains("primitive[0] must declare a non-empty `name`"));
    }

    #[test]
    fn lifecycle_driver_omission_selects_shared_and_explicit_legacy_is_preserved() {
        let manifest_with = |capabilities: Vec<&str>| Manifest {
            package: Package {
                name: "test.package".to_string(),
                ..Package::default()
            },
            capabilities: capabilities
                .into_iter()
                .map(|name| CapabilityRef {
                    name: name.to_string(),
                    transport: Vec::new(),
                    path: None,
                })
                .collect(),
            ..Manifest::default()
        };

        assert_eq!(
            manifest_with(vec![])
                .selected_lifecycle_driver_contract()
                .unwrap(),
            SHARED_LIFECYCLE_DRIVER_CONTRACT
        );
        assert_eq!(
            manifest_with(vec![SHARED_LIFECYCLE_DRIVER_CONTRACT])
                .selected_lifecycle_driver_contract()
                .unwrap(),
            SHARED_LIFECYCLE_DRIVER_CONTRACT
        );
        assert_eq!(
            manifest_with(vec!["robonix/primitive/camera/driver"])
                .selected_lifecycle_driver_contract()
                .unwrap(),
            "robonix/primitive/camera/driver"
        );

        let error = manifest_with(vec![
            SHARED_LIFECYCLE_DRIVER_CONTRACT,
            "robonix/primitive/camera/driver",
        ])
        .selected_lifecycle_driver_contract()
        .unwrap_err()
        .to_string();
        assert!(error.contains("never both"));
    }
}
