// SPDX-License-Identifier: MulanPSL-2.0

use crate::runtime_state::RuntimeStateStore;
use anyhow::{Context, Result};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::pb as atlas_pb;
use robonix_scribe::{info, warn};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::process::Stdio;
use tokio::io::{AsyncBufReadExt, BufReader};
use tokio::process::{Child, Command};
use tokio::time::{Duration, timeout};

const JOINT_STATES: &str = "robonix/primitive/arm/joint_states";
const GRIPPER_STATE: &str = "robonix/primitive/gripper/state";
const CHASSIS_ODOM: &str = "robonix/primitive/chassis/odom";

/// One Atlas-resolved ROS 2 subscription target passed to `soma_runtime_ros.py`.
#[derive(Debug, Serialize)]
struct Source {
    /// Event tag selecting the ROS 2 message type (`joint_state`, `gripper_state`, or `odom`).
    kind: &'static str,
    /// Atlas provider identifier that owns this topic.
    provider_id: String,
    /// Resolved ROS 2 topic name returned by Atlas.
    topic: String,
    /// Requested ROS 2 reliability profile (`reliable` or `best_effort`).
    qos: String,
}

/// Handle to the child ROS 2 reader process and its open Atlas channels.
pub struct RuntimeMonitor {
    /// Background `soma_runtime_ros.py` child process.
    child: Child,
    tasks: Vec<tokio::task::JoinHandle<()>>,
    channel_ids: Vec<String>,
}

#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum StartupEvent {
    Ready { subscriptions: usize },
    Warning { message: String },
}

pub async fn start(
    atlas: &mut AtlasClient,
    consumer_id: &str,
    state: RuntimeStateStore,
    runtime_dir: &Path,
    command_template: &[String],
    package_dirs: &[PathBuf],
) -> Result<Option<RuntimeMonitor>> {
    let mut sources = Vec::new();
    let mut channel_ids = Vec::new();
    for (contract_id, kind) in [
        (JOINT_STATES, "joint_state"),
        (GRIPPER_STATE, "gripper_state"),
        (CHASSIS_ODOM, "odom"),
    ] {
        let providers = atlas
            .query_capabilities("", contract_id, atlas_pb::Transport::Ros2)
            .await
            .with_context(|| format!("discover {contract_id}"))?;
        for provider in providers {
            if provider.state != atlas_pb::LifecycleState::StateActive as i32 {
                continue;
            }
            match atlas
                .connect_capability(
                    consumer_id,
                    &provider.id,
                    contract_id,
                    atlas_pb::Transport::Ros2,
                )
                .await
            {
                Ok((channel_id, topic, params)) if !topic.trim().is_empty() => {
                    let qos = match params.kind {
                        Some(atlas_pb::transport_params::Kind::Ros2(value)) => value.qos_profile,
                        _ => String::new(),
                    };
                    sources.push(Source {
                        kind,
                        provider_id: provider.id,
                        topic,
                        qos,
                    });
                    channel_ids.push(channel_id);
                }
                Ok((channel_id, _, _)) => {
                    let _ = atlas.disconnect_capability(&channel_id).await;
                }
                Err(error) => warn!("[soma/state] connect {contract_id} failed: {error:#}"),
            }
        }
    }
    if sources.is_empty() {
        warn!(
            "[soma/state] no ROS 2 arm joint-state, gripper-state, or chassis odometry sources discovered"
        );
        return Ok(None);
    }

    std::fs::create_dir_all(runtime_dir)
        .with_context(|| format!("create runtime directory {}", runtime_dir.display()))?;
    let script = runtime_dir.join("soma_runtime_ros.py");
    let config = runtime_dir.join("soma_runtime_sources.json");
    std::fs::write(&script, include_str!("runtime_ros.py"))
        .with_context(|| format!("write {}", script.display()))?;
    std::fs::write(
        &config,
        serde_json::to_vec_pretty(&serde_json::json!({ "sources": sources }))?,
    )
    .with_context(|| format!("write {}", config.display()))?;

    let mut command = match build_command(command_template, &script, &config) {
        Ok(command) => command,
        Err(error) => {
            disconnect_channels(atlas, &channel_ids).await;
            return Err(error);
        }
    };
    apply_ros2_overlays(&mut command, package_dirs);
    let mut child = match command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true)
        .spawn()
        .context("spawn Soma ROS 2 runtime reader")
    {
        Ok(child) => child,
        Err(error) => {
            disconnect_channels(atlas, &channel_ids).await;
            return Err(error);
        }
    };
    let stdout = match child.stdout.take().context("capture runtime reader stdout") {
        Ok(stdout) => stdout,
        Err(error) => {
            stop_reader(&mut child).await;
            disconnect_channels(atlas, &channel_ids).await;
            return Err(error);
        }
    };
    let stderr = match child.stderr.take().context("capture runtime reader stderr") {
        Ok(stderr) => stderr,
        Err(error) => {
            stop_reader(&mut child).await;
            disconnect_channels(atlas, &channel_ids).await;
            return Err(error);
        }
    };
    let mut lines = BufReader::new(stdout).lines();
    let readiness: Result<(String, usize)> = async {
        let startup_line = timeout(Duration::from_secs(15), lines.next_line())
            .await
            .context("Soma runtime reader readiness timed out")??
            .context("Soma runtime reader exited before readiness")?;
        let startup: StartupEvent = serde_json::from_str(&startup_line).with_context(|| {
            format!("invalid Soma runtime reader startup event: {startup_line}")
        })?;
        let subscriptions = match startup {
            StartupEvent::Ready { subscriptions } if subscriptions > 0 => subscriptions,
            StartupEvent::Ready { .. } => {
                anyhow::bail!("Soma runtime reader created no subscriptions")
            }
            StartupEvent::Warning { message } => anyhow::bail!(message),
        };
        Ok((startup_line, subscriptions))
    }
    .await;
    let (startup_line, subscriptions) = match readiness {
        Ok(readiness) => readiness,
        Err(error) => {
            stop_reader(&mut child).await;
            disconnect_channels(atlas, &channel_ids).await;
            return Err(error);
        }
    };
    state.apply_line(&startup_line).await?;
    let stdout_task = tokio::spawn({
        let state = state.clone();
        async move {
            while let Ok(Some(line)) = lines.next_line().await {
                if let Err(error) = state.apply_line(&line).await {
                    warn!("[soma/state] invalid runtime event: {error}: {line}");
                }
            }
        }
    });
    let stderr_task = tokio::spawn(async move {
        let mut lines = BufReader::new(stderr).lines();
        while let Ok(Some(line)) = lines.next_line().await {
            warn!("[soma/state/ros] {line}");
        }
    });
    info!("[soma/state] runtime reader ready with {subscriptions} subscription(s)");
    Ok(Some(RuntimeMonitor {
        child,
        tasks: vec![stdout_task, stderr_task],
        channel_ids,
    }))
}

async fn disconnect_channels(atlas: &mut AtlasClient, channel_ids: &[String]) {
    for channel_id in channel_ids {
        let _ = atlas.disconnect_capability(channel_id).await;
    }
}

fn build_command(template: &[String], script: &Path, config: &Path) -> Result<Command> {
    if template.is_empty() {
        let mut command = Command::new("python3");
        command.arg("-u").arg(script).arg(config);
        return Ok(command);
    }
    let expand = |value: &str| {
        value
            .replace("{script}", &script.to_string_lossy())
            .replace("{config}", &config.to_string_lossy())
    };
    let mut parts = template.iter().map(|value| expand(value));
    let program = parts
        .next()
        .filter(|value| !value.trim().is_empty())
        .context("runtime_reader_command must contain a program")?;
    let mut command = Command::new(program);
    command.args(parts);
    Ok(command)
}

/// Expose package-built `ros2_idl/install` overlays (such as `gripper/msg/GripperState`)
/// to the spawned reader before dynamic linker startup.
fn apply_ros2_overlays(command: &mut Command, package_dirs: &[PathBuf]) {
    let (ament_prefixes, lib_dirs, python_dirs) = collect_ros2_overlay_paths(package_dirs);
    prepend_env_paths(command, "AMENT_PREFIX_PATH", &ament_prefixes);
    prepend_env_paths(command, "LD_LIBRARY_PATH", &lib_dirs);
    prepend_env_paths(command, "PYTHONPATH", &python_dirs);
}

fn collect_ros2_overlay_paths(
    package_dirs: &[PathBuf],
) -> (Vec<PathBuf>, Vec<PathBuf>, Vec<PathBuf>) {
    let mut ament_prefixes = Vec::new();
    let mut lib_dirs = Vec::new();
    let mut python_dirs = Vec::new();
    for package_dir in package_dirs {
        let install_root = package_dir.join("rbnx-build/codegen/ros2_idl/install");
        if !install_root.is_dir() {
            continue;
        }
        let mut prefixes = Vec::new();
        if let Ok(entries) = std::fs::read_dir(&install_root) {
            let mut subdirs: Vec<PathBuf> = entries
                .filter_map(|entry| entry.ok().map(|e| e.path()))
                .filter(|path| path.is_dir())
                .collect();
            subdirs.sort();
            prefixes.extend(subdirs);
        }
        prefixes.push(install_root);
        for prefix in prefixes {
            if prefix.join("share/ament_index").is_dir() && !ament_prefixes.contains(&prefix) {
                ament_prefixes.push(prefix.clone());
            }
            let lib = prefix.join("lib");
            if lib.is_dir() && !lib_dirs.contains(&lib) {
                lib_dirs.push(lib.clone());
            }
            for base in [prefix.join("local/lib"), lib] {
                collect_python_site_dirs(&base, &mut python_dirs);
            }
        }
    }
    (ament_prefixes, lib_dirs, python_dirs)
}

fn collect_python_site_dirs(lib_base: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = std::fs::read_dir(lib_base) else {
        return;
    };
    let mut py_dirs: Vec<PathBuf> = entries
        .filter_map(|entry| entry.ok().map(|e| e.path()))
        .filter(|path| {
            path.is_dir()
                && path
                    .file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|n| n.starts_with("python"))
        })
        .collect();
    py_dirs.sort();
    for py_dir in py_dirs {
        for leaf in ["dist-packages", "site-packages"] {
            let candidate = py_dir.join(leaf);
            if candidate.is_dir() && !out.contains(&candidate) {
                out.push(candidate);
            }
        }
    }
}

fn prepend_env_paths(command: &mut Command, key: &str, additions: &[PathBuf]) {
    if additions.is_empty() {
        return;
    }
    let mut combined = additions.to_vec();
    if let Some(existing) = std::env::var_os(key) {
        combined.extend(std::env::split_paths(&existing));
    }
    if let Ok(joined) = std::env::join_paths(combined) {
        command.env(key, joined);
    }
}

async fn stop_reader(child: &mut Child) {
    drop(child.stdin.take());
    match timeout(Duration::from_secs(3), child.wait()).await {
        Ok(Ok(_)) => {}
        Ok(Err(error)) => warn!("[soma/state] wait for runtime reader: {error}"),
        Err(_) => {
            if let Err(error) = child.kill().await {
                warn!("[soma/state] stop runtime reader: {error}");
            }
        }
    }
}

impl RuntimeMonitor {
    pub async fn shutdown(mut self, atlas: &mut AtlasClient) {
        stop_reader(&mut self.child).await;
        for task in self.tasks {
            task.abort();
            let _ = task.await;
        }
        for channel_id in self.channel_ids {
            let _ = atlas.disconnect_capability(&channel_id).await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn expands_runtime_reader_paths_without_a_shell() {
        let command = build_command(
            &[
                "docker".into(),
                "exec".into(),
                "sim".into(),
                "python3".into(),
                "{script}".into(),
                "{config}".into(),
            ],
            Path::new("/tmp/reader.py"),
            Path::new("/tmp/sources.json"),
        )
        .expect("build command");
        let std = command.as_std();
        assert_eq!(std.get_program(), "docker");
        assert_eq!(
            std.get_args().collect::<Vec<_>>(),
            [
                "exec",
                "sim",
                "python3",
                "/tmp/reader.py",
                "/tmp/sources.json"
            ]
        );
    }

    #[test]
    fn collects_isolated_colcon_ros2_idl_overlay_paths() {
        let dir = tempfile::tempdir().expect("tempdir");
        let pkg = dir.path().join("primitive-gripper");
        let prefix = pkg.join("rbnx-build/codegen/ros2_idl/install/gripper");
        std::fs::create_dir_all(prefix.join("share/ament_index")).expect("ament_index");
        std::fs::create_dir_all(prefix.join("local/lib/python3.10/dist-packages"))
            .expect("dist-packages");
        std::fs::create_dir_all(prefix.join("lib")).expect("lib");

        let (ament, libs, python) = collect_ros2_overlay_paths(&[pkg]);
        assert_eq!(ament, vec![prefix.clone()]);
        assert_eq!(libs, vec![prefix.join("lib")]);
        assert_eq!(
            python,
            vec![prefix.join("local/lib/python3.10/dist-packages")]
        );
    }
}
