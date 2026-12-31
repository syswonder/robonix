// SPDX-License-Identifier: MulanPSL-2.0
// Run package commands: build, start (start blocks until process exits).
//
// Dev-packaging contract: one package has ONE top-level `start` shell body
// (not a list of nodes). `rbnx start` just executes that body at the
// package root — the body itself is responsible for spawning processes
// and registering capabilities with atlas. No node-id flag.

use super::build;
use anyhow::{Context, Result};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::pb as atlas_pb;
use robonix_cli::Config;
use robonix_cli::launch::{
    CMD_ACTIVATE, CMD_INIT, ProviderRegistrationSnapshot, call_driver_cmd,
    resolve_runtime_driver_contract, snapshot_provider_ids, wait_for_registration_core,
};
use robonix_cli::manifest;
use robonix_cli::output;
use robonix_cli::process::ProcessManager;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

/// Directory against which relative `-p` is resolved: **the pwd of the command invocation**.
/// When `cargo run` runs from `robonix/rust`, the process cwd is not the user's shell cwd — wrappers
/// should `export RBNX_INVOCATION_CWD="$(pwd)"` before `cd`+`cargo run`. If unset, `std::env::current_dir()` is used.
pub(crate) const RBNX_INVOCATION_CWD: &str = "RBNX_INVOCATION_CWD";

/// Return the migration warning emitted by `rbnx start` for a non-shared
/// Driver declaration. Runtime registration later proves whether it is the
/// provider's exact namespace legacy contract before accepting it.
///
/// The warning lives in `rbnx`, rather than in a language SDK, so native and
/// non-Python providers receive the same guidance. Legacy contracts remain
/// exact namespace legacy contracts remain supported; the warning only
/// describes the incremental migration.
fn lifecycle_driver_migration_warning(
    package_name: &str,
    explicit_driver_contract: Option<&str>,
) -> Option<String> {
    let Some(driver_contract) = explicit_driver_contract else {
        // Omission is the canonical author-facing form: current codegen and
        // the SDK automatically provide the shared lifecycle Driver.
        return None;
    };
    if driver_contract == manifest::SHARED_LIFECYCLE_DRIVER_CONTRACT {
        return None;
    }
    Some(format!(
        "package '{package_name}' declares non-shared lifecycle contract \
         '{driver_contract}'; only the exact <provider namespace>/driver form \
         is backward-compatible and may use a shared runtime Driver. Remove the \
         legacy declaration to select '{}' automatically; do not declare both",
        manifest::SHARED_LIFECYCLE_DRIVER_CONTRACT,
    ))
}

/// POSIX-shell single-quoted escape, used when we synthesise `export FOO=...`
/// fragments to inject into a package's `start` body.
fn shell_escape(value: &str) -> String {
    format!("'{}'", value.replace('\'', "'\"'\"'"))
}

fn path_base_for_dash_p() -> Result<PathBuf> {
    if let Ok(s) = std::env::var(RBNX_INVOCATION_CWD) {
        Ok(PathBuf::from(s))
    } else {
        std::env::current_dir().context("Failed to get current directory")
    }
}

/// Resolve `-p` to a filesystem path before `canonicalize`: relative paths and `.` use
/// [`path_base_for_dash_p`] as the prefix (invocation pwd, or process cwd).
pub(crate) fn resolve_local_path_for_filesystem(p: &Path) -> Result<PathBuf> {
    if p.as_os_str() == "." || p.as_os_str() == "./" {
        return path_base_for_dash_p();
    }
    if p.is_absolute() {
        return Ok(p.to_path_buf());
    }
    Ok(path_base_for_dash_p()?.join(p))
}

/// Walk up from the invocation cwd looking for a directory that contains
/// a `package_manifest.yaml`. Returns the first match.
pub(crate) fn find_package_from_cwd() -> Result<PathBuf> {
    let start = path_base_for_dash_p()?;
    let mut cur: Option<&Path> = Some(&start);
    while let Some(d) = cur {
        if d.join(manifest::MANIFEST_FILE).is_file() {
            return d
                .canonicalize()
                .with_context(|| format!("Failed to canonicalize: {}", d.display()));
        }
        cur = d.parent();
    }
    anyhow::bail!(
        "no {} found in {} or any parent; pass -p <path> or `cd` into a package directory",
        manifest::MANIFEST_FILE,
        start.display()
    )
}

/// Resolve package path from -p (local path) or -g (system-installed name).
/// When neither is given, walk up from cwd to find a package manifest.
fn resolve_package_path(
    config: &Config,
    path: Option<PathBuf>,
    global: Option<String>,
) -> Result<PathBuf> {
    if let Some(p) = path {
        let p = resolve_local_path_for_filesystem(&p)?;
        let canonical = p
            .canonicalize()
            .with_context(|| format!("Failed to canonicalize: {}", p.display()))?;
        manifest::detect_manifest_path(&canonical, None)?;
        return Ok(canonical);
    }

    if let Some(name) = global {
        let db = robonix_cli::PackageDatabase::load(&config.package_storage_path)?;
        if let Some(pkg) = db.get_package(&name) {
            return Ok(pkg.path.clone());
        }
        anyhow::bail!(
            "Package '{}' not found in system storage ({})",
            name,
            config.package_storage_path.display()
        );
    }

    find_package_from_cwd()
}

/// Resolve package path for `start`: same `-p` rules as `build`, then system-installed name fallback.
fn resolve_package_path_for_start(config: &Config, spec: &str) -> Result<PathBuf> {
    let path = resolve_local_path_for_filesystem(Path::new(spec))?;
    if manifest::detect_manifest_path(&path, None).is_ok() {
        return path
            .canonicalize()
            .with_context(|| format!("Failed to canonicalize: {}", path.display()));
    }

    let db = robonix_cli::PackageDatabase::load(&config.package_storage_path)?;
    if let Some(pkg) = db.get_package(spec) {
        return Ok(pkg.path.clone());
    }

    anyhow::bail!(
        "Package '{}' not found at {} (relative -p uses {} or process cwd). Try -g <installed name> or export {}=\"$(pwd)\" before cargo run.",
        spec,
        path.display(),
        RBNX_INVOCATION_CWD,
        RBNX_INVOCATION_CWD
    )
}

pub async fn execute_build(
    config: Config,
    file: Option<PathBuf>,
    path: Option<PathBuf>,
    global: Option<String>,
    clean: bool,
    no_update_check: bool,
    no_fill_pkgid: bool,
) -> Result<()> {
    if let Some(file) = file {
        let manifest_path = resolve_local_path_for_filesystem(&file)?;
        if !manifest_path.is_file() {
            anyhow::bail!("deployment manifest not found: {}", manifest_path.display());
        }
        return build_deploy_manifest(
            &manifest_path,
            &config,
            clean,
            no_update_check,
            no_fill_pkgid,
        );
    }

    // Deploy-manifest mode: if `path` (or cwd, when -p is omitted)
    // contains a `robonix_manifest.yaml`, build every primitive /
    // service / skill entry it lists. This lets the user run
    //   `cd robots/pal-tiago/deploy/webots && rbnx build`
    // and get all packages built in one shot rather than chasing
    // each package directory by hand. The corresponding lookup for
    // `package_manifest.yaml` (single-package mode) stays as the
    // fallback below.
    let candidate_dir = match &path {
        Some(p) => Some(p.clone()),
        None => std::env::current_dir().ok(),
    };
    if let Some(dir) = candidate_dir {
        let deploy_manifest = dir.join("robonix_manifest.yaml");
        if deploy_manifest.is_file() {
            return build_deploy_manifest(
                &deploy_manifest,
                &config,
                clean,
                no_update_check,
                no_fill_pkgid,
            );
        }
    }
    let package_root = resolve_package_path(&config, path, global)?;
    build::execute_local(package_root, clean).await
}

/// URLs to try for a repository: for GitHub URLs, try configured mirror
/// prefixes in order (`ROBONIX_GH_MIRRORS` or legacy `RBNX_GH_MIRROR`; empty
/// disables mirrors), then always fall back to the direct GitHub URL itself.
pub(super) fn url_candidates(url: &str) -> Vec<String> {
    let mut urls = Vec::new();
    if url.starts_with("https://github.com/") {
        let mirrors_raw = if let Ok(v) = std::env::var("RBNX_GH_MIRROR") {
            v
        } else {
            std::env::var("ROBONIX_GH_MIRRORS").unwrap_or_else(|_| {
                "https://gh-proxy.com/,https://hk.gh-proxy.com/,https://ghfast.top/".into()
            })
        };
        for raw in mirrors_raw.split(',') {
            let m = raw.trim().trim_end_matches('/');
            if !m.is_empty() {
                let candidate = format!("{m}/{url}");
                if !urls.contains(&candidate) {
                    urls.push(candidate);
                }
            }
        }
    }
    if !urls.iter().any(|u| u == url) {
        urls.push(url.to_string());
    }
    urls
}

/// Build every package referenced by a top-level `robonix_manifest.yaml`.
/// Two phases:
///   1. **fetch** — `path:` entries already on disk; `url:` entries
///      get `git clone --depth 1` into `rbnx-boot/cache/<name>/`
///      (idempotent — skipped when the cache dir already exists).
///   2. **build** — for each resolved package, run its `build.sh`.
///
/// `rbnx boot` deliberately does NOT do either; it just verifies
/// both phases happened (warns + remediates if not). This lets
/// "fetch → build" be a controlled offline step the user can run
/// when they have network / time, then `rbnx boot` is a fast,
/// online-optional bring-up.
/// `git clone --depth 1` with bounded retries.
///
/// Clones the repo into `dest`, retrying transient failures. Between attempts
/// it removes any partial checkout git left behind, because git refuses to
/// clone into a non-empty directory and a half-written tree would otherwise
/// turn one flaky network moment into a permanent failure.
///
/// Retries exist because a deployment build clones several remotes over
/// several minutes, and any one of them dying takes the whole build with it.
/// On a runner whose only route to GitHub is a proxy that drops for stretches
/// at a time, a single `GnuTLS, handshake failed` mid-build was enough to fail
/// a run whose next attempt seconds later would have succeeded.
///
/// The last attempt's exit status is what the error reports. Returns `Err`
/// only after every attempt has failed, or if git could not be spawned at all
/// — a missing git binary is not transient, so that is not retried.
pub(super) fn git_clone_with_retry(
    url: &str,
    branch: Option<&str>,
    dest: &std::path::Path,
) -> Result<()> {
    const ATTEMPTS: u32 = 3;
    const BACKOFF: std::time::Duration = std::time::Duration::from_secs(5);

    let mut last_code: Option<i32> = None;
    let mut tried = false;
    for attempt in 1..=ATTEMPTS {
        for source in url_candidates(url) {
            // Only remove what an earlier try of this call left; callers
            // guarantee `dest` is absent to begin with.
            if tried {
                let _ = std::fs::remove_dir_all(dest);
            }
            tried = true;
            let mut clone = std::process::Command::new("git");
            clone.arg("clone").arg("--depth").arg("1");
            if let Some(b) = branch {
                clone.arg("--branch").arg(b);
            }
            clone.arg(&source).arg(dest);
            let status = clone
                .status()
                .with_context(|| format!("git clone {source} failed to spawn"))?;
            if status.success() {
                // A mirror is only the transport; the checkout records the real origin.
                if source != url {
                    let set = std::process::Command::new("git")
                        .arg("-C")
                        .arg(dest)
                        .args(["remote", "set-url", "origin", url])
                        .status()
                        .with_context(|| format!("git remote set-url in {}", dest.display()))?;
                    anyhow::ensure!(
                        set.success(),
                        "git remote set-url in {}: {set}",
                        dest.display()
                    );
                }
                return Ok(());
            }
            last_code = status.code();
        }
        if attempt < ATTEMPTS {
            output::warning(&format!(
                "git clone {url} failed (attempt {attempt}/{ATTEMPTS}); \
                 retrying in {}s",
                BACKOFF.as_secs()
            ));
            std::thread::sleep(BACKOFF);
        }
    }
    anyhow::bail!("git clone {url} exited with {last_code:?} after {ATTEMPTS} attempts")
}

/// Validate every package before cloning each missing repository once.
pub(super) fn fetch_deploy_sources<'a>(
    sources: impl Iterator<Item = &'a manifest::DeploySource> + Clone,
    manifest_dir: &Path,
    cache_root: &Path,
    inline: bool,
) -> Result<usize> {
    manifest::ensure_one_source_per_clone(
        sources
            .clone()
            .filter_map(|s| Some((s.url.as_deref()?, s.branch.as_deref()))),
    )?;
    let mut clones = std::collections::BTreeMap::new();
    for source in sources {
        source.package_dir(manifest_dir, cache_root)?;
        if let Some(url) = &source.url {
            let dest = cache_root.join(manifest::deploy_repo_dir_name(url));
            if !dest.exists() {
                clones
                    .entry(dest)
                    .or_insert((url, source.branch.as_deref()));
            }
        }
    }
    if clones.is_empty() {
        return Ok(0);
    }
    if inline {
        output::warning(
            "Missing cached repositories. Run `rbnx build` before `rbnx boot`. Cloning inline.",
        );
    }
    output::step("fetch", &format!("{} Git clone(s)", clones.len()));
    std::fs::create_dir_all(cache_root)?;
    for (dest, &(url, branch)) in &clones {
        output::sub_step(&format!("git clone -> {}", dest.display()));
        git_clone_with_retry(url, branch, dest)?;
    }
    Ok(clones.len())
}

fn build_deploy_manifest(
    manifest_path: &Path,
    config: &Config,
    clean: bool,
    no_update_check: bool,
    no_fill_pkgid: bool,
) -> Result<()> {
    use serde_yaml::Value;
    let manifest_dir = manifest_path
        .parent()
        .context("deploy manifest has no parent directory")?
        .to_path_buf();
    let raw = std::fs::read_to_string(manifest_path)
        .with_context(|| format!("read {}", manifest_path.display()))?;
    let root: Value =
        serde_yaml::from_str(&raw).with_context(|| format!("parse {}", manifest_path.display()))?;
    let root = super::deploy::prepare_manifest(root, config.robonix_source_path.as_deref())
        .with_context(|| format!("prepare {}", manifest_path.display()))?;
    let cache_root = manifest_dir.join("rbnx-boot").join("cache");

    output::action(
        "Building",
        &format!("packages declared in {}", manifest_path.display()),
    );
    // Notice (non-fatal) if any cloned remote provider is behind upstream.
    if !no_update_check {
        super::check_remotes::report_outdated(manifest_path);
    }

    /// Package to build once its repository is available.
    struct Resolved {
        /// Deployment section for the build summary.
        section: &'static str,
        /// Instance name for diagnostics.
        name: String,
        /// Location of the package and optional Git ref.
        source: manifest::DeploySource,
        /// Target-specific manifest relative to the package.
        manifest_override: Option<String>,
    }
    let mut entries: Vec<Resolved> = Vec::new();
    for section in &["primitive", "service", "skill"] {
        let Some(seq) = root.get(*section).and_then(|v| v.as_sequence()) else {
            continue;
        };
        for entry in seq {
            let name = entry
                .get("name")
                .and_then(|v| v.as_str())
                .unwrap_or("(unnamed)")
                .to_string();
            let source: manifest::DeploySource = serde_yaml::from_value(entry.clone())?;
            if source.is_unspecified() {
                output::warning(&format!(
                    "skipping {section}/{name}: entry has neither `path` nor `url`"
                ));
                continue;
            }
            entries.push(Resolved {
                section,
                name,
                source,
                manifest_override: entry
                    .get("manifest")
                    .and_then(Value::as_str)
                    .map(String::from),
            });
        }
    }
    // `system:` non-builtin entries are real packages too (memory / scene
    // / speech / …), they just live under `<robonix_source>/system/<key>/`
    // instead of being declared with an explicit `path:` / `url:`. The
    // builtin Rust binaries (atlas / chronos / executor / pilot / liaison / soma / vitals) are
    // shipped via `cargo install` and skipped here.
    if let Some(map) = root.get("system").and_then(|v| v.as_mapping()) {
        let source_root = config.robonix_source_path.as_ref();
        for (key, value) in map {
            let Some(key_str) = key.as_str() else {
                continue;
            };
            if super::deploy::is_builtin_system(key_str) {
                continue;
            }
            let Some(source_root) = source_root else {
                output::warning(&format!(
                    "skipping system/{key_str}: robonix_source_path unset \
                     (run `rbnx setup` from the repo root once)"
                ));
                continue;
            };
            let pkg_dir = source_root.join("system").join(key_str);
            if !pkg_dir.exists() {
                output::warning(&format!(
                    "skipping system/{key_str}: not on disk at {}",
                    pkg_dir.display()
                ));
                continue;
            }
            let (manifest_override, _runtime_config) = manifest::split_system_package_config(value)
                .with_context(|| format!("parse system/{key_str} package selector"))?;
            entries.push(Resolved {
                section: "system",
                name: key_str.to_string(),
                source: manifest::DeploySource {
                    path: Some(pkg_dir),
                    ..Default::default()
                },
                manifest_override,
            });
        }
    }

    let fetched = fetch_deploy_sources(
        entries.iter().map(|e| &e.source),
        &manifest_dir,
        &cache_root,
        false,
    )?;

    super::package_ids::check(manifest_path, &raw, &root, no_fill_pkgid, false)?;

    // Phase 2: build. Run build.sh for each resolved pkg.
    struct Row {
        section: &'static str,
        name: String,
        pkg_name: String, // reverse-domain `package.name` from package_manifest.yaml
        version: String,
        location: String, // path relative to manifest_dir, or absolute when outside
        source: Option<(String, Option<String>)>, // (git url, branch) for url-fetched
    }
    let mut built: Vec<Row> = Vec::new();
    let mut skipped: Vec<(&'static str, String, String)> = Vec::new(); // (section, name, reason)
    let mut failed: Vec<(&'static str, String, anyhow::Error)> = Vec::new();

    fn read_pkg_meta(pkg_dir: &Path, manifest_override: Option<&str>) -> (String, String) {
        // Best effort, for the summary only.
        manifest::detect_and_load(pkg_dir, manifest_override)
            .map(|detected| {
                let package = detected.manifest.package;
                (package.name, package.version)
            })
            .unwrap_or_default()
    }

    fn rel_to(_base: &Path, p: &Path) -> String {
        // Always show absolute (realpath) so the user can copy-paste straight
        // into a shell. The pkg_dir we get is already canonicalize()'d below.
        p.display().to_string()
    }

    for r in &entries {
        let pkg_dir = r.source.package_dir(&manifest_dir, &cache_root)?;
        // A missing `manifest:` file is an error, reported by the build below.
        if r.source.pkgpath.is_none()
            && r.manifest_override.is_none()
            && let Err(error) = manifest::detect_manifest_path(&pkg_dir, None)
        {
            let reason = error.to_string();
            output::warning(&format!("skipping {}/{}: {}", r.section, r.name, reason));
            skipped.push((r.section, r.name.clone(), reason));
            continue;
        }
        let canon = pkg_dir
            .canonicalize()
            .with_context(|| format!("canonicalize {}", pkg_dir.display()))?;
        output::step(r.section, &r.name);
        let (pkg_name, version) = read_pkg_meta(&canon, r.manifest_override.as_deref());
        let location = rel_to(&manifest_dir, &canon);
        match build::build_local_package(&canon, clean, r.manifest_override.as_deref()) {
            Ok(()) => built.push(Row {
                section: r.section,
                name: r.name.clone(),
                pkg_name,
                version,
                location,
                source: r
                    .source
                    .url
                    .clone()
                    .map(|url| (url, r.source.branch.clone())),
            }),
            Err(e) => failed.push((r.section, r.name.clone(), e)),
        }
    }

    // ── Summary ─────────────────────────────────────────────────────────────
    let manifest_label = manifest_path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("manifest");
    let term_w = crossterm::terminal::size()
        .map(|(c, _)| c as usize)
        .unwrap_or(120);

    fn center_title(width: usize, title: &str) -> String {
        let t = format!(" {title} ");
        if width <= t.len() {
            return "═".repeat(width);
        }
        let left = (width - t.len()) / 2;
        let right = width - t.len() - left;
        format!("{}{t}{}", "═".repeat(left), "═".repeat(right))
    }

    let h_status = "";
    let h_sec = "section";
    let h_name = "name";
    let h_pkg = "package.name";
    let h_ver = "version";
    let h_loc = "location";
    let w_status = 1;
    let w_sec = built
        .iter()
        .map(|r| r.section.len())
        .max()
        .unwrap_or(0)
        .max(h_sec.len());
    let w_name = built
        .iter()
        .map(|r| r.name.len())
        .max()
        .unwrap_or(0)
        .max(h_name.len());
    let w_pkg = built
        .iter()
        .map(|r| r.pkg_name.len())
        .max()
        .unwrap_or(0)
        .max(h_pkg.len());
    let w_ver = built
        .iter()
        .map(|r| r.version.len())
        .max()
        .unwrap_or(0)
        .max(h_ver.len());
    // Location: take its natural width so realpaths don't get truncated. The
    // table simply ends up wider than the terminal — better that the user can
    // copy-paste a full path than read a half-truncated one.
    let nat_loc = built
        .iter()
        .map(|r| r.location.len())
        .max()
        .unwrap_or(0)
        .max(h_loc.len());
    let w_loc = nat_loc;
    let table_w = if built.is_empty() {
        term_w
    } else {
        2 + w_status + 2 + w_sec + 2 + w_name + 2 + w_pkg + 2 + w_ver + 2 + w_loc
    };
    let bar_w = table_w.max(term_w);
    let bar = "═".repeat(bar_w);

    println!();
    println!("{}", center_title(bar_w, "Build summary"));
    println!("  Manifest: {}", manifest_path.display());
    println!(
        "  Built: {}   Fetched: {}   Skipped: {}   Failed: {}   Total: {}",
        built.len(),
        fetched,
        skipped.len(),
        failed.len(),
        entries.len()
    );

    if !built.is_empty() {
        println!();
        println!(
            "  {:<ws$}  {:<wsec$}  {:<wn$}  {:<wp$}  {:<wv$}  {:<wl$}",
            h_status,
            h_sec,
            h_name,
            h_pkg,
            h_ver,
            h_loc,
            ws = w_status,
            wsec = w_sec,
            wn = w_name,
            wp = w_pkg,
            wv = w_ver,
            wl = w_loc,
        );
        let rule = |w: usize| "─".repeat(w);
        println!(
            "  {}  {}  {}  {}  {}  {}",
            rule(w_status),
            rule(w_sec),
            rule(w_name),
            rule(w_pkg),
            rule(w_ver),
            rule(w_loc),
        );
        let cont_indent = 2 + w_status + 2 + w_sec + 2 + w_name + 2 + w_pkg + 2 + w_ver + 2;
        for r in &built {
            println!(
                "  {:<ws$}  {:<wsec$}  {:<wn$}  {:<wp$}  {:<wv$}  {}",
                "✓",
                r.section,
                r.name,
                r.pkg_name,
                r.version,
                r.location,
                ws = w_status,
                wsec = w_sec,
                wn = w_name,
                wp = w_pkg,
                wv = w_ver,
            );
            if let Some((url, branch)) = &r.source {
                let suffix = match branch {
                    Some(b) => format!("↳ {url} (branch={b})"),
                    None => format!("↳ {url}"),
                };
                println!("{}{suffix}", " ".repeat(cont_indent));
            }
        }
    }
    if !skipped.is_empty() {
        println!();
        for (section, name, reason) in &skipped {
            println!("  - {section}/{name}: {reason}");
        }
    }
    if !failed.is_empty() {
        println!();
        for (section, name, e) in &failed {
            println!("  ✗ {section}/{name}: {e:#}");
        }
    }
    println!("{bar}");

    if !failed.is_empty() {
        anyhow::bail!(
            "{} package(s) failed to build from {manifest_label}",
            failed.len()
        );
    }
    Ok(())
}

pub async fn execute_start(
    config: &Config,
    spec: Option<&str>,
    registry_endpoint: Option<&str>,
    config_file: Option<&Path>,
    set_overrides: &[String],
    manifest_override: Option<&str>,
) -> Result<()> {
    let package_root = match spec {
        Some(s) => resolve_package_path_for_start(config, s)?,
        None => find_package_from_cwd()?,
    };
    let detected = manifest::detect_and_load(&package_root, manifest_override)?;
    let manifest = &detected.manifest;
    manifest.validate_and_summarize()?;
    anyhow::ensure!(
        !manifest.start.trim().is_empty(),
        "package '{}' has no process to start; `rbnx boot` registers its manual",
        manifest.package.name
    );

    let endpoint = registry_endpoint
        .map(String::from)
        .unwrap_or_else(|| "127.0.0.1:50051".to_string());

    // Materialize per-instance config from --config + --set overrides
    // entirely in memory. The provider process never sees the file — config
    // is delivered via Driver(CMD_INIT, config_json) only (post-spawn
    // task below). Empty inputs still deliver Driver(CMD_INIT, "{}") so a
    // standalone `rbnx start` follows the same lifecycle as `rbnx boot`.
    let has_explicit_config = config_file.is_some() || !set_overrides.is_empty();
    // Omission is the canonical shared selection. Only one explicit legacy
    // selection may opt into a current shared runtime while manifests migrate;
    // omitted and explicit shared selections never downgrade to legacy.
    let explicit_driver_contract = manifest.explicit_lifecycle_driver_contract()?;
    let expected_driver_contract = manifest.selected_lifecycle_driver_contract()?.to_string();
    let allow_shared_driver_upgrade = explicit_driver_contract
        .is_some_and(|contract| contract != manifest::SHARED_LIFECYCLE_DRIVER_CONTRACT);
    let deploy_managed = std::env::var_os("RBNX_DEPLOY_MANAGED").is_some();
    let materialized_cfg_json = build_start_config_json(config_file, set_overrides)?;

    if let Some(message) =
        lifecycle_driver_migration_warning(&manifest.package.name, explicit_driver_contract)
    {
        output::warning(&message);
    }

    // Per-package run logs live under <pkg>/rbnx-build/logs (gitignored,
    // owned by the package itself).  When `rbnx boot` spawns us, it sets
    // $SCRIBE_LOG_DIR to the deploy log dir — respect that so boot-time
    // logs stay under `rbnx-boot/logs/` for `rbnx logs` to find.
    let log_dir = std::env::var("SCRIBE_LOG_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|_| package_root.join("rbnx-build").join("logs"));
    let process_manager = Arc::new(ProcessManager::new(log_dir.clone())?);

    output::action("Running", &manifest.package.name);
    output::sub_step(&format!("Atlas endpoint: {}", endpoint));
    if !manifest.capabilities.is_empty() {
        output::sub_step(&format!(
            "Capabilities: {}",
            manifest
                .capabilities
                .iter()
                .map(|c| c.name.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }

    let mut env = std::collections::HashMap::new();
    env.insert("ROBONIX_ATLAS".to_string(), endpoint.clone());
    env.insert("SCRIBE_LOG_DIR".to_string(), log_dir.display().to_string());
    // The exact selection and compatibility permission are distinct. The
    // historical marker name is retained across wrapper/container boundaries,
    // but it is now true only for a legacy manifest that may use shared runtime
    // stubs. Shared selections never receive downgrade permission.
    env.insert(
        "ROBONIX_DRIVER_CONTRACT_ID".to_string(),
        expected_driver_contract.clone(),
    );
    // Always overwrite any inherited marker so an explicit selection can
    // never accidentally inherit omission's downgrade permission.
    env.insert(
        "ROBONIX_DRIVER_ALLOW_OLD_ARTIFACT_FALLBACK".to_string(),
        if allow_shared_driver_upgrade {
            "1"
        } else {
            "0"
        }
        .to_string(),
    );
    if has_explicit_config && !deploy_managed {
        output::sub_step("Config: will deliver via Driver(CMD_INIT) post-register");
    } else if has_explicit_config && deploy_managed {
        output::sub_step("Config: deployment owner will deliver Driver(CMD_INIT)");
    }
    // Force unbuffered stdout/stderr in any Python child the package's
    // start body launches. Without this, Python block-buffers stdout
    // when it's a pipe (which `rbnx boot` always makes it), and a
    // primitive whose driver is still alive never flushes its
    // `Driver(cmd=0) received` line until the buffer fills or the
    // process exits — so a 60-second boot full of "what is happening"
    // looks like the package wedged at "ready - awaiting Driver".
    // See `robots/pal-tiago/deploy/webots/rbnx-boot/logs/primitive_tiago_camera.log`
    // for the diagnostic this turned up. Override with PYTHONUNBUFFERED=
    // (empty) in the manifest if a package really wants buffered output.
    env.entry("PYTHONUNBUFFERED".to_string())
        .or_insert_with(|| "1".to_string());

    if !manifest.build.trim().is_empty() && !build::build_stamp_path(&package_root).exists() {
        output::sub_step("No rbnx-build/.rbnx-built — running package build first");
        build::build_local_package(&package_root, false, manifest_override)?;
    }

    let exports = env
        .iter()
        .map(|(k, v)| format!("export {}={}", k, shell_escape(v)))
        .collect::<Vec<_>>()
        .join("; ");
    let pythonpath_export = generated_pythonpath_export(&package_root);
    let start_body = manifest.start.trim();
    let setup_bash = package_root
        .join("rbnx-build")
        .join("ws")
        .join("install")
        .join("setup.bash");
    let setup_source = if setup_bash.exists() {
        format!("source {}", shell_escape(&setup_bash.display().to_string()))
    } else {
        String::new()
    };
    let prefix_parts: Vec<String> = [setup_source, exports, pythonpath_export]
        .into_iter()
        .filter(|s| !s.is_empty())
        .collect();
    let start_command = if prefix_parts.is_empty() {
        start_body.to_string()
    } else {
        format!("{}; {start_body}", prefix_parts.join("; "))
    };

    // A standalone lifecycle owner snapshots Atlas before spawning. Snapshot
    // failures are fatal: treating them as an empty set could select an
    // unrelated pre-existing provider and deliver this package's config to it.
    // `rbnx boot` sets RBNX_DEPLOY_MANAGED and owns this sequence itself.
    let standalone_lifecycle = if !deploy_managed {
        let json = materialized_cfg_json
            .expect("start config materialization always returns a JSON object");
        let normalized = normalize_atlas_endpoint(&endpoint);
        let mut atlas = AtlasClient::connect(&normalized)
            .await
            .with_context(|| format!("connect Atlas at {normalized} before standalone spawn"))?;
        let before_snapshot = snapshot_provider_ids(&mut atlas)
            .await
            .context("standalone pre-spawn Atlas snapshot")?;
        Some((
            atlas,
            before_snapshot,
            json,
            expected_driver_contract.clone(),
            allow_shared_driver_upgrade,
        ))
    } else {
        None
    };

    // Scribe tag = the per-INSTANCE provider id, never the package name. A
    // single package (one `package.name`) can be deployed as N instances, each
    // with a distinct provider id; tagging by package.name would collide them
    // all into one log. `rbnx boot` passes the instance's provider id via
    // RBNX_INSTANCE_NAME (the deploy manifest entry's `name`); fall back to
    // package.name only for a bare standalone `rbnx start` with no instance.
    let instance_name =
        std::env::var("RBNX_INSTANCE_NAME").unwrap_or_else(|_| manifest.package.name.clone());
    let result = if let Some((mut atlas, before, json, expected_contract, allow_shared_upgrade)) =
        standalone_lifecycle
    {
        // `start_process` blocks for the package lifetime, so run it alongside
        // registration/lifecycle driving. On lifecycle failure, stop the exact
        // package process group instead of leaving a REGISTERED/ERROR provider.
        let manager_for_start = Arc::clone(&process_manager);
        let package_root_for_start = package_root.clone();
        let start_command_for_start = start_command.clone();
        let instance_for_start = instance_name.clone();
        let mut process_task = tokio::spawn(async move {
            manager_for_start
                .start_process(
                    &instance_for_start,
                    &instance_for_start,
                    "package",
                    &package_root_for_start,
                    &start_command_for_start,
                )
                .await
        });

        // Wait until ProcessManager has recorded the child so every lifecycle
        // failure path can terminate it. Surface an early child exit directly.
        let recorded_deadline = tokio::time::Instant::now() + Duration::from_secs(5);
        while !process_manager.has_process_record(&instance_name, "package") {
            if process_task.is_finished() {
                let process_result = process_task.await.context("package process task failed")?;
                return match process_result {
                    Ok(result) => anyhow::bail!(
                        "package exited before registering with Atlas (PID {})",
                        result.pid
                    ),
                    Err(error) => Err(error),
                };
            }
            if tokio::time::Instant::now() >= recorded_deadline {
                process_task.abort();
                anyhow::bail!("package process was not recorded within 5s after spawn");
            }
            tokio::time::sleep(Duration::from_millis(25)).await;
        }

        let lifecycle = drive_standalone_lifecycle(
            &mut atlas,
            &before,
            &instance_name,
            &expected_contract,
            allow_shared_upgrade,
            json,
        );
        tokio::pin!(lifecycle);
        tokio::select! {
            lifecycle_result = &mut lifecycle => {
                if let Err(error) = lifecycle_result {
                    output::warning(&format!("standalone lifecycle failed: {error:#}"));
                    if let Err(stop_error) = process_manager.stop_process(&instance_name, "package").await {
                        output::warning(&format!("failed to stop package after lifecycle error: {stop_error:#}"));
                    }
                    let _ = process_task.await;
                    return Err(error);
                }
            }
            process_result = &mut process_task => {
                let process_result = process_result.context("package process task failed")?;
                return match process_result {
                    Ok(result) => anyhow::bail!(
                        "package exited before completing standalone lifecycle (PID {})",
                        result.pid
                    ),
                    Err(error) => Err(error),
                };
            }
        }
        process_task
            .await
            .context("package process task failed")??
    } else {
        process_manager
            .start_process(
                &instance_name,
                &instance_name,
                "package",
                &package_root,
                &start_command,
            )
            .await?
    };
    output::check(&format!(
        "{} exited (PID {})",
        manifest.package.name, result.pid
    ));

    output::success(&format!("Package {} finished", manifest.package.name));
    Ok(())
}

/// Build the package-local Python import path without touching a colcon
/// workspace. A real `rbnx-build/ws/install/setup.bash`, when present, is
/// sourced first; this export then prepends generated stubs while preserving
/// every Python path contributed by that overlay and the parent environment.
fn generated_pythonpath_export(package_root: &Path) -> String {
    let codegen_root = package_root.join("rbnx-build").join("codegen");
    let mut paths = vec![package_root.to_path_buf()];
    for path in [
        codegen_root.join("proto_gen"),
        codegen_root.join("robonix_mcp_types"),
    ] {
        if path.is_dir() {
            paths.push(path);
        }
    }
    let joined = paths
        .iter()
        .map(|path| path.display().to_string())
        .collect::<Vec<_>>()
        .join(":");
    format!(
        "export PYTHONPATH={}:${{PYTHONPATH:-}}",
        shell_escape(&joined)
    )
}

fn normalize_atlas_endpoint(endpoint: &str) -> String {
    if endpoint.starts_with("http") {
        endpoint.to_string()
    } else {
        format!("http://{endpoint}")
    }
}

/// Wait for exactly one new provider, verify that it declares the driver
/// contract from this package manifest, then drive INIT and (except for
/// skills) ACTIVATE. Contract verification is mandatory before any config is
/// sent, so a provider exposing a different lifecycle cannot receive this
/// package's configuration. Concurrent starts of two instances with the same
/// driver contract still require a future registration token for full identity
/// correlation.
async fn drive_standalone_lifecycle(
    atlas: &mut AtlasClient,
    before: &ProviderRegistrationSnapshot,
    expected_provider_id: &str,
    expected_driver_contract: &str,
    allow_shared_driver_upgrade: bool,
    config_json: String,
) -> Result<()> {
    let outcome =
        wait_for_registration_core(atlas, before, expected_provider_id, "rbnx start").await?;
    let driver_contract = resolve_runtime_driver_contract(
        &outcome.provider_id,
        &outcome.provider_namespace,
        expected_driver_contract,
        &outcome.driver_contracts,
        allow_shared_driver_upgrade,
    )?;
    if driver_contract != expected_driver_contract {
        output::warning(&format!(
            "provider '{}' publishes shared lifecycle Driver '{}' for legacy manifest selection '{}'; remove the legacy Driver declaration to finish migration",
            outcome.provider_id, driver_contract, expected_driver_contract,
        ));
    }

    let init_state = call_driver_cmd(
        atlas,
        &outcome.provider_id,
        &driver_contract,
        CMD_INIT,
        config_json.clone(),
        "rbnx start",
    )
    .await?;
    output::sub_step(&format!(
        "Driver(CMD_INIT) → {} ok (state={init_state})",
        outcome.provider_id
    ));
    if should_activate_standalone_provider(outcome.provider_kind) {
        let state = call_driver_cmd(
            atlas,
            &outcome.provider_id,
            &driver_contract,
            CMD_ACTIVATE,
            config_json,
            "rbnx start",
        )
        .await?;
        output::sub_step(&format!(
            "Driver(CMD_ACTIVATE) → {} ok (state={state})",
            outcome.provider_id
        ));
    }
    Ok(())
}

fn should_activate_standalone_provider(provider_kind: i32) -> bool {
    provider_kind != atlas_pb::Kind::Skill as i32
}

/// Materialize a per-instance config from `--config <file>` plus
/// repeatable `--set k.v=val` overrides. Returns the merged JSON
/// string. When neither input was provided, returns an empty JSON object so
/// `rbnx start` still performs the provider lifecycle initialization.
///
/// Layering: load file (json or yaml) → overlay each `--set` on the
/// tree → serialise to a single JSON string. The string is delivered
/// to the provider exclusively via Driver(CMD_INIT, config_json). The provider
/// process MUST NOT read this through env / disk — that's the v0.1
/// invariant `rbnx start` and `rbnx boot` both honour.
fn build_start_config_json(config_file: Option<&Path>, sets: &[String]) -> Result<Option<String>> {
    if config_file.is_none() && sets.is_empty() {
        return Ok(Some("{}".to_string()));
    }

    let mut value: serde_json::Value = match config_file {
        Some(p) => {
            let raw = std::fs::read_to_string(p)
                .with_context(|| format!("read config file {}", p.display()))?;
            // Try JSON first; fall through to YAML.
            match serde_json::from_str::<serde_json::Value>(&raw) {
                Ok(v) => v,
                Err(_) => {
                    let y: serde_yaml::Value = serde_yaml::from_str(&raw)
                        .with_context(|| format!("parse config {} as JSON or YAML", p.display()))?;
                    serde_json::to_value(y)
                        .with_context(|| format!("convert {} YAML→JSON", p.display()))?
                }
            }
        }
        None => serde_json::Value::Object(serde_json::Map::new()),
    };

    for s in sets {
        let (key, raw_val) = s
            .split_once('=')
            .with_context(|| format!("--set {s:?}: expected KEY=VALUE"))?;
        let parsed: serde_json::Value = serde_json::from_str(raw_val)
            .unwrap_or_else(|_| serde_json::Value::String(raw_val.into()));
        merge_dotted(&mut value, key, parsed)?;
    }

    Ok(Some(
        serde_json::to_string(&value).unwrap_or_else(|_| "{}".into()),
    ))
}

/// Set `obj[a][b][c] = v` for a dotted key like `"a.b.c"`. Creates
/// intermediate objects as needed; bails on a non-object collision.
fn merge_dotted(root: &mut serde_json::Value, key: &str, v: serde_json::Value) -> Result<()> {
    let parts: Vec<&str> = key.split('.').filter(|p| !p.is_empty()).collect();
    if parts.is_empty() {
        anyhow::bail!("--set: empty key");
    }
    if !root.is_object() {
        *root = serde_json::Value::Object(serde_json::Map::new());
    }
    let mut cur = root;
    for p in &parts[..parts.len() - 1] {
        let map = cur.as_object_mut().ok_or_else(|| {
            anyhow::anyhow!("--set {key}: cannot descend into non-object at '{p}'")
        })?;
        let entry = map
            .entry((*p).to_string())
            .or_insert_with(|| serde_json::Value::Object(serde_json::Map::new()));
        if !entry.is_object() {
            *entry = serde_json::Value::Object(serde_json::Map::new());
        }
        cur = entry;
    }
    let last = parts[parts.len() - 1];
    cur.as_object_mut()
        .ok_or_else(|| anyhow::anyhow!("--set {key}: parent is not an object"))?
        .insert(last.to_string(), v);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn build_and_start_resolve_stored_packages_by_manifest_name() {
        let storage = tempfile::tempdir().unwrap();
        let package = storage.path().join("checkout");
        fs::create_dir(&package).unwrap();
        fs::write(
            package.join(manifest::MANIFEST_FILE),
            "manifestVersion: 1\npackage: {name: test.camera, version: 1.0.0, description: Camera, license: MIT}\nstart: 'true'\n",
        ).unwrap();
        let config = Config {
            package_storage_path: storage.path().to_owned(),
            robonix_source_path: None,
        };
        robonix_cli::PackageDatabase::sync(storage.path()).unwrap();
        assert_eq!(
            resolve_package_path(&config, None, Some("test.camera".into())).unwrap(),
            package
        );
        assert_eq!(
            resolve_package_path_for_start(&config, "test.camera").unwrap(),
            package
        );
    }

    /// A failing clone must exhaust its attempts, name the exit status, and
    /// leave no partial checkout behind. The stale directory seeded here
    /// stands in for the tree a network-interrupted clone leaves: without the
    /// cleanup between attempts, git refuses to clone into a non-empty
    /// directory and every retry fails for the wrong reason.
    ///
    /// The URL is a local path that does not exist, so git fails immediately
    /// and the test needs no network.
    #[test]
    fn git_clone_with_retry_cleans_partial_checkouts_and_reports_the_last_status() {
        let root = temp_root("clone-retry");
        let dest = root.join("pkg");
        fs::create_dir_all(&dest).expect("dest");
        fs::write(dest.join("leftover.txt"), b"partial clone").expect("seed leftover");

        let missing = root.join("no-such-repo.git");
        let err = git_clone_with_retry(&missing.to_string_lossy(), None, &dest)
            .expect_err("clone of a nonexistent repo must fail");

        let msg = format!("{err:#}");
        assert!(msg.contains("after 3 attempts"), "unexpected error: {msg}");
        assert!(
            !dest.exists(),
            "a failed clone must not leave a partial checkout at {}",
            dest.display()
        );
        let _ = fs::remove_dir_all(&root);
    }

    fn temp_root(label: &str) -> PathBuf {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("rbnx-start-{label}-{}-{nonce}", std::process::id()))
    }

    #[test]
    fn generated_pythonpath_is_injected_without_a_setup_stub() {
        let root = temp_root("pythonpath");
        let proto = root.join("rbnx-build/codegen/proto_gen");
        let mcp = root.join("rbnx-build/codegen/robonix_mcp_types");
        fs::create_dir_all(&proto).unwrap();
        fs::create_dir_all(&mcp).unwrap();

        let export = generated_pythonpath_export(&root);

        assert!(export.contains(&root.display().to_string()));
        assert!(export.contains(&proto.display().to_string()));
        assert!(export.contains(&mcp.display().to_string()));
        assert!(export.ends_with(":${PYTHONPATH:-}"));
        assert!(!root.join("rbnx-build/ws/install/setup.bash").exists());
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn start_without_config_still_materializes_empty_init_config() {
        let config = build_start_config_json(None, &[]).unwrap();
        assert_eq!(config.as_deref(), Some("{}"));
    }

    #[test]
    fn standalone_start_activates_primitive_and_service_but_not_skill() {
        assert!(should_activate_standalone_provider(
            atlas_pb::Kind::Primitive as i32
        ));
        assert!(should_activate_standalone_provider(
            atlas_pb::Kind::Service as i32
        ));
        assert!(!should_activate_standalone_provider(
            atlas_pb::Kind::Skill as i32
        ));
    }

    #[test]
    fn shared_driver_contract_needs_no_migration_warning() {
        assert_eq!(
            lifecycle_driver_migration_warning("test.scene", Some("robonix/lifecycle/driver"),),
            None
        );
    }

    #[test]
    fn omitted_driver_is_the_canonical_shared_selection() {
        assert_eq!(lifecycle_driver_migration_warning("test.scene", None), None);
    }

    #[test]
    fn legacy_driver_contract_gets_one_actionable_migration_warning() {
        let warning = lifecycle_driver_migration_warning(
            "test.camera",
            Some("robonix/primitive/camera/driver"),
        )
        .unwrap();
        assert!(warning.contains("test.camera"));
        assert!(warning.contains("robonix/primitive/camera/driver"));
        assert!(warning.contains("robonix/lifecycle/driver"));
        assert!(warning.contains("is backward-compatible"));
        assert!(warning.contains("exact <provider namespace>/driver"));
        assert!(warning.contains("shared runtime Driver"));
        assert!(warning.contains("do not declare both"));
    }

    #[test]
    fn system_package_uses_the_deploy_selected_manifest() {
        let root = temp_root("system-manifest");
        let source_root = root.join("source");
        let scene_root = source_root.join("system/scene");
        let deploy_root = root.join("deploy");
        fs::create_dir_all(&scene_root).unwrap();
        fs::create_dir_all(&deploy_root).unwrap();
        fs::write(
            scene_root.join("package_manifest.yaml"),
            r#"manifestVersion: 1
package:
  name: test.system.scene
  version: 0.1.0
  vendor: test
  description: default target
  license: Apache-2.0
build: touch default-selected
start: "true"
"#,
        )
        .unwrap();
        fs::write(
            scene_root.join("package_manifest.jetson-native.yaml"),
            r#"manifestVersion: 1
package:
  name: test.system.scene
  version: 0.1.0
  vendor: test
  description: Jetson native target
  license: Apache-2.0
build: touch jetson-selected
start: "true"
"#,
        )
        .unwrap();
        let deploy_manifest = deploy_root.join("robonix_manifest.yaml");
        fs::write(
            &deploy_manifest,
            r#"manifestVersion: 1
name: system-target-test
system:
  scene:
    manifest: package_manifest.jetson-native.yaml
    config:
      camera_provider_id: front_camera
"#,
        )
        .unwrap();
        let config = Config {
            package_storage_path: root.join("packages"),
            robonix_source_path: Some(source_root),
        };

        build_deploy_manifest(&deploy_manifest, &config, false, true, false).unwrap();

        assert!(scene_root.join("jetson-selected").is_file());
        assert!(!scene_root.join("default-selected").exists());
        fs::remove_dir_all(root).unwrap();
    }
}
