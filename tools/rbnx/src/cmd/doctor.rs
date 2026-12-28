// SPDX-License-Identifier: MulanPSL-2.0
// `rbnx doctor` — preflight environment, toolchain, Docker, JetPack/GPU, mirror & LLM diagnostics.

use anyhow::Result;
use robonix_cli::Config;
use serde::Serialize;
use std::path::{Path, PathBuf};
use std::process::Command;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Status {
    Ok,
    Warn,
    Fail,
    Skip,
}

#[derive(Debug, Clone, Serialize)]
pub struct CheckItem {
    pub category: String,
    pub name: String,
    pub status: Status,
    pub detail: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hint: Option<String>,
}

#[derive(Debug, Serialize)]
struct DoctorReport {
    platform: PlatformInfo,
    summary: SummaryCounts,
    checks: Vec<CheckItem>,
}

#[derive(Debug, Clone, Serialize)]
struct PlatformInfo {
    os: String,
    arch: String,
    is_jetson: bool,
    jetson_release: Option<String>,
    jetson_model: Option<String>,
}

#[derive(Debug, Serialize)]
struct SummaryCounts {
    ok: usize,
    warn: usize,
    fail: usize,
    skip: usize,
}

fn run_cmd(program: &str, args: &[&str]) -> Option<(bool, String)> {
    let output = Command::new(program).args(args).output().ok()?;
    let stdout = String::from_utf8_lossy(&output.stdout).trim().to_string();
    let stderr = String::from_utf8_lossy(&output.stderr).trim().to_string();
    let combined = if !stdout.is_empty() { stdout } else { stderr };
    Some((output.status.success(), combined))
}

fn which_binary(name: &str) -> Option<PathBuf> {
    let path_var = std::env::var_os("PATH")?;
    for dir in std::env::split_paths(&path_var) {
        let candidate = dir.join(name);
        if candidate.is_file() {
            return Some(candidate);
        }
    }
    None
}

fn detect_platform() -> PlatformInfo {
    let os = std::env::consts::OS.to_string();
    let arch = std::env::consts::ARCH.to_string();
    let tegra = std::fs::read_to_string("/etc/nv_tegra_release")
        .ok()
        .map(|s| s.lines().next().unwrap_or("").trim().to_string())
        .filter(|s| !s.is_empty());
    let model = std::fs::read_to_string("/proc/device-tree/model")
        .ok()
        .map(|s| s.trim_matches(char::from(0)).trim().to_string())
        .filter(|s| !s.is_empty());
    let is_jetson = tegra.is_some()
        || model
            .as_deref()
            .is_some_and(|m| m.to_ascii_lowercase().contains("jetson"));
    PlatformInfo {
        os,
        arch,
        is_jetson,
        jetson_release: tegra,
        jetson_model: model,
    }
}

fn check_robonix_workspace(config: &Config, checks: &mut Vec<CheckItem>) {
    let source_root = config
        .robonix_source_path
        .as_ref()
        .map(PathBuf::from)
        .or_else(|| std::env::var("ROBONIX_SOURCE_PATH").ok().map(PathBuf::from));

    match &source_root {
        Some(root) if root.join("Cargo.toml").is_file() => {
            let submod = root.join("capabilities/lib/common_interfaces/std_msgs");
            if submod.is_dir() {
                checks.push(CheckItem {
                    category: "robonix".into(),
                    name: "source_root".into(),
                    status: Status::Ok,
                    detail: format!("{} (submodules initialized)", root.display()),
                    hint: None,
                });
            } else {
                checks.push(CheckItem {
                    category: "robonix".into(),
                    name: "source_root".into(),
                    status: Status::Fail,
                    detail: format!("{} (git submodules missing)", root.display()),
                    hint: Some(format!(
                        "cd {} && git submodule update --init --recursive",
                        root.display()
                    )),
                });
            }
        }
        Some(root) => {
            checks.push(CheckItem {
                category: "robonix".into(),
                name: "source_root".into(),
                status: Status::Fail,
                detail: format!("{} does not look like a Robonix checkout", root.display()),
                hint: Some("run `rbnx setup /path/to/robonix`".into()),
            });
        }
        None => {
            checks.push(CheckItem {
                category: "robonix".into(),
                name: "source_root".into(),
                status: Status::Warn,
                detail: "robonix_source_path is not configured".into(),
                hint: Some("run `rbnx setup /path/to/robonix`".into()),
            });
        }
    }

    const CORE_BINS: &[&str] = &[
        "rbnx",
        "robonix-atlas",
        "robonix-codegen",
        "robonix-executor",
        "robonix-pilot",
        "robonix-liaison",
        "robonix-soma",
        "robonix-vitals",
        "robonix-chronos",
        "robonix-sentinel",
    ];
    let mut missing = Vec::new();
    let mut stale = Vec::new();
    for bin in CORE_BINS {
        match which_binary(bin) {
            None => missing.push(*bin),
            Some(found) => {
                if let Some(root) = &source_root {
                    let built = root.join("target/release").join(bin);
                    if built.is_file()
                        && found != built
                        && let (Ok(m_found), Ok(m_built)) = (
                            std::fs::metadata(&found).and_then(|m| m.modified()),
                            std::fs::metadata(&built).and_then(|m| m.modified()),
                        )
                        && m_built > m_found
                    {
                        stale.push(format!("{bin} ({})", found.display()));
                    }
                }
            }
        }
    }
    if !missing.is_empty() {
        checks.push(CheckItem {
            category: "robonix".into(),
            name: "core_binaries".into(),
            status: Status::Fail,
            detail: format!("missing on PATH: {}", missing.join(", ")),
            hint: Some(
                "run `make install` in the Robonix repo and ensure ~/.cargo/bin is on PATH".into(),
            ),
        });
    } else if !stale.is_empty() {
        checks.push(CheckItem {
            category: "robonix".into(),
            name: "core_binaries".into(),
            status: Status::Warn,
            detail: format!(
                "PATH binaries are older than target/release: {}",
                stale.join(", ")
            ),
            hint: Some("run `make install` to sync ~/.cargo/bin with target/release".into()),
        });
    } else {
        checks.push(CheckItem {
            category: "robonix".into(),
            name: "core_binaries".into(),
            status: Status::Ok,
            detail: format!(
                "all {} core binaries found and up to date on PATH",
                CORE_BINS.len()
            ),
            hint: None,
        });
    }
}

fn check_toolchain(checks: &mut Vec<CheckItem>) {
    let tools: &[(&str, &[&str], bool, &str)] = &[
        (
            "rustc",
            &["--version"],
            true,
            "install via `bash scripts/install.sh --cn` or rustup",
        ),
        (
            "cargo",
            &["--version"],
            true,
            "install via `bash scripts/install.sh --cn` or rustup",
        ),
        (
            "python3",
            &["--version"],
            true,
            "sudo apt install -y python3 python3-pip",
        ),
        (
            "uv",
            &["--version"],
            true,
            "pip install uv (or bash scripts/install.sh --cn)",
        ),
        ("git", &["--version"], true, "sudo apt install -y git"),
        (
            "make",
            &["--version"],
            false,
            "sudo apt install -y build-essential",
        ),
        (
            "ffmpeg",
            &["-version"],
            false,
            "sudo apt install -y ffmpeg alsa-utils (only needed for audio)",
        ),
    ];
    for &(tool, args, required, hint) in tools {
        match run_cmd(tool, args) {
            Some((true, out)) => {
                let first = out.lines().next().unwrap_or("").to_string();
                checks.push(CheckItem {
                    category: "toolchain".into(),
                    name: tool.into(),
                    status: Status::Ok,
                    detail: first,
                    hint: None,
                });
            }
            _ => {
                checks.push(CheckItem {
                    category: "toolchain".into(),
                    name: tool.into(),
                    status: if required { Status::Fail } else { Status::Warn },
                    detail: format!("{tool} not found on PATH"),
                    hint: Some(hint.into()),
                });
            }
        }
    }

    if let Some(home) = std::env::var_os("HOME") {
        let py = PathBuf::from(home).join(".robonix/codegen-venv/bin/python");
        if py.is_file() {
            let ver = run_cmd(
                py.to_str().unwrap_or("python3"),
                &[
                    "-c",
                    "import google.protobuf as p, grpc as g; print(p.__version__, g.__version__)",
                ],
            );
            match ver {
                Some((true, out)) => checks.push(CheckItem {
                    category: "toolchain".into(),
                    name: "codegen_venv".into(),
                    status: Status::Ok,
                    detail: format!("protobuf/grpcio: {out}"),
                    hint: None,
                }),
                _ => checks.push(CheckItem {
                    category: "toolchain".into(),
                    name: "codegen_venv".into(),
                    status: Status::Warn,
                    detail: "managed codegen-venv exists but imports failed".into(),
                    hint: Some(
                        "rm -rf ~/.robonix/codegen-venv (rbnx codegen will recreate it)".into(),
                    ),
                }),
            }
        } else {
            checks.push(CheckItem {
                category: "toolchain".into(),
                name: "codegen_venv".into(),
                status: Status::Ok,
                detail: "not created yet (auto-bootstrapped on first `rbnx codegen`)".into(),
                hint: None,
            });
        }
    }
}

fn check_docker_and_gpu(platform: &PlatformInfo, checks: &mut Vec<CheckItem>) {
    let docker_ok = match run_cmd("docker", &["info", "--format", "{{.ServerVersion}}"]) {
        Some((true, ver)) => {
            checks.push(CheckItem {
                category: "docker".into(),
                name: "daemon".into(),
                status: Status::Ok,
                detail: format!("Docker Engine {ver} (accessible without sudo)"),
                hint: None,
            });
            true
        }
        Some((false, err)) => {
            checks.push(CheckItem {
                category: "docker".into(),
                name: "daemon".into(),
                status: Status::Fail,
                detail: format!(
                    "docker daemon unavailable: {}",
                    err.lines().next().unwrap_or("")
                ),
                hint: Some(
                    "sudo usermod -aG docker $USER && newgrp docker (or start dockerd)".into(),
                ),
            });
            false
        }
        None => {
            checks.push(CheckItem {
                category: "docker".into(),
                name: "daemon".into(),
                status: Status::Fail,
                detail: "docker CLI not found".into(),
                hint: Some("install Docker Engine (or run `bash scripts/install.sh`)".into()),
            });
            false
        }
    };

    if docker_ok {
        match run_cmd("docker", &["compose", "version", "--short"]) {
            Some((true, v)) => checks.push(CheckItem {
                category: "docker".into(),
                name: "compose".into(),
                status: Status::Ok,
                detail: format!("Compose v{v}"),
                hint: None,
            }),
            _ => checks.push(CheckItem {
                category: "docker".into(),
                name: "compose".into(),
                status: Status::Fail,
                detail: "docker compose v2 plugin missing".into(),
                hint: Some("sudo apt install -y docker-compose-plugin".into()),
            }),
        }

        match run_cmd("docker", &["buildx", "version"]) {
            Some((true, v)) => checks.push(CheckItem {
                category: "docker".into(),
                name: "buildx".into(),
                status: Status::Ok,
                detail: v.lines().next().unwrap_or("ok").to_string(),
                hint: None,
            }),
            _ => checks.push(CheckItem {
                category: "docker".into(),
                name: "buildx".into(),
                status: Status::Warn,
                detail: "docker buildx plugin missing (only needed if building images from source)"
                    .into(),
                hint: Some("sudo apt install -y docker-buildx-plugin (or docker-buildx)".into()),
            }),
        }

        let daemon_json = std::fs::read_to_string("/etc/docker/daemon.json").unwrap_or_default();
        if daemon_json.contains("registry-mirrors") {
            checks.push(CheckItem {
                category: "docker".into(),
                name: "registry_mirrors".into(),
                status: Status::Ok,
                detail: "configured in /etc/docker/daemon.json".into(),
                hint: None,
            });
        } else {
            checks.push(CheckItem {
                category: "docker".into(),
                name: "registry_mirrors".into(),
                status: Status::Warn,
                detail: "no registry-mirrors in /etc/docker/daemon.json (Docker Hub pulls may be slow in China)".into(),
                hint: Some("run `bash scripts/install.sh --cn --configure-docker` or set ROBONIX_DOCKER_MIRRORS".into()),
            });
        }

        let expected_images: &[(&str, &str, bool)] = &[
            (
                "robonix_tiago_sim-sim",
                "webots-sim",
                !platform.is_jetson && platform.arch == "x86_64",
            ),
            ("robonix-mapping", "mapping", true),
            ("robonix-nav2", "nav2", true),
            ("robonix-explore", "explore", true),
            (
                "robonix-scene-dualmap",
                "scene-dualmap",
                !platform.is_jetson && platform.arch == "x86_64",
            ),
        ];
        let mut present = Vec::new();
        let mut absent = Vec::new();
        for &(local_tag, short, relevant) in expected_images {
            if !relevant {
                continue;
            }
            if run_cmd("docker", &["image", "inspect", local_tag]).is_some_and(|(ok, _)| ok) {
                present.push(short);
            } else {
                absent.push(short);
            }
        }
        if absent.is_empty() {
            checks.push(CheckItem {
                category: "docker".into(),
                name: "prebuilt_images".into(),
                status: Status::Ok,
                detail: format!(
                    "all {} standard images cached locally ({})",
                    present.len(),
                    present.join(", ")
                ),
                hint: None,
            });
        } else {
            checks.push(CheckItem {
                category: "docker".into(),
                name: "prebuilt_images".into(),
                status: Status::Warn,
                detail: format!(
                    "cached: [{}] | missing: [{}]",
                    if present.is_empty() {
                        "none".into()
                    } else {
                        present.join(", ")
                    },
                    absent.join(", ")
                ),
                hint: Some(
                    "run `rbnx pull-images` to download prebuilt images quickly via China/GHCR mirrors"
                        .into(),
                ),
            });
        }
    }

    if platform.is_jetson {
        let runtime_ok = run_cmd("docker", &["info", "--format", "{{json .Runtimes}}"])
            .is_some_and(|(ok, out)| ok && out.contains("nvidia"));
        checks.push(CheckItem {
            category: "gpu".into(),
            name: "jetson_jetpack".into(),
            status: if runtime_ok { Status::Ok } else { Status::Warn },
            detail: format!(
                "{} | {} | nvidia-docker={}",
                platform.jetson_model.as_deref().unwrap_or("NVIDIA Jetson"),
                platform.jetson_release.as_deref().unwrap_or("L4T"),
                if runtime_ok { "ready" } else { "missing" }
            ),
            hint: if runtime_ok {
                None
            } else {
                Some("sudo apt install -y nvidia-container-toolkit && sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker".into())
            },
        });
    } else if let Some((true, gpu)) = run_cmd(
        "nvidia-smi",
        &["--query-gpu=name,memory.total", "--format=csv,noheader"],
    ) {
        let runtime_ok = run_cmd("docker", &["info", "--format", "{{json .Runtimes}}"])
            .is_some_and(|(ok, out)| ok && out.contains("nvidia"));
        checks.push(CheckItem {
            category: "gpu".into(),
            name: "nvidia_gpu".into(),
            status: if runtime_ok { Status::Ok } else { Status::Warn },
            detail: format!(
                "{} | nvidia-container-runtime={}",
                gpu.lines().next().unwrap_or("NVIDIA GPU"),
                if runtime_ok { "ready" } else { "not configured" }
            ),
            hint: if runtime_ok {
                None
            } else {
                Some(
                    "install nvidia-container-toolkit and restart docker for GPU-accelerated Webots/Scene"
                        .into(),
                )
            },
        });
    } else {
        checks.push(CheckItem {
            category: "gpu".into(),
            name: "nvidia_gpu".into(),
            status: Status::Skip,
            detail: "no NVIDIA GPU detected (CPU fallback only; Webots/Scene will be slower)"
                .into(),
            hint: None,
        });
    }
}

fn check_disk_space(checks: &mut Vec<CheckItem>) {
    for &(mount, warn_gb) in &[("/", 25u64), ("/tmp", 4u64)] {
        if !Path::new(mount).exists() {
            continue;
        }
        if let Some((true, out)) = run_cmd("df", &["-Pk", mount])
            && let Some(line) = out.lines().nth(1)
            && let Some(avail_kb_str) = line.split_whitespace().nth(3)
            && let Ok(avail_kb) = avail_kb_str.parse::<u64>()
        {
            let avail_gb = avail_kb / (1024 * 1024);
            let status = if avail_gb < warn_gb {
                Status::Warn
            } else {
                Status::Ok
            };
            checks.push(CheckItem {
                category: "system".into(),
                name: format!("disk_{}", if mount == "/" { "root" } else { "tmp" }),
                status,
                detail: format!("{mount} has {avail_gb} GiB free"),
                hint: if status == Status::Warn {
                    Some(format!(
                        "recommended >= {warn_gb} GiB free on {mount} for Docker images and Rust builds"
                    ))
                } else {
                    None
                },
            });
        }
    }
}

fn check_llm_config(checks: &mut Vec<CheckItem>) {
    let catalog_env = std::env::var("ROBONIX_LLM_CATALOG")
        .ok()
        .filter(|s| !s.trim().is_empty());
    let user_catalog = std::env::var_os("HOME")
        .map(|h| PathBuf::from(h).join(".robonix/models.yaml"))
        .filter(|p| p.is_file());
    let has_vlm_url = std::env::var("VLM_BASE_URL")
        .ok()
        .is_some_and(|s| !s.trim().is_empty());
    let has_vlm_key = std::env::var("VLM_API_KEY")
        .ok()
        .is_some_and(|s| !s.trim().is_empty());
    let has_vlm_model = std::env::var("VLM_MODEL")
        .ok()
        .is_some_and(|s| !s.trim().is_empty());

    if let Some(cat) = catalog_env {
        let exists = Path::new(&cat).is_file();
        checks.push(CheckItem {
            category: "llm".into(),
            name: "model_config".into(),
            status: if exists { Status::Ok } else { Status::Fail },
            detail: format!(
                "ROBONIX_LLM_CATALOG={cat} ({})",
                if exists { "exists" } else { "file missing" }
            ),
            hint: if exists {
                None
            } else {
                Some("point ROBONIX_LLM_CATALOG to a valid models YAML file".into())
            },
        });
    } else if has_vlm_url && has_vlm_key && has_vlm_model {
        checks.push(CheckItem {
            category: "llm".into(),
            name: "model_config".into(),
            status: Status::Ok,
            detail: format!(
                "explicit VLM env set (VLM_BASE_URL={}, VLM_MODEL={}, VLM_API_KEY=***)",
                std::env::var("VLM_BASE_URL").unwrap_or_default(),
                std::env::var("VLM_MODEL").unwrap_or_default()
            ),
            hint: None,
        });
    } else if let Some(p) = user_catalog {
        checks.push(CheckItem {
            category: "llm".into(),
            name: "model_config".into(),
            status: Status::Ok,
            detail: format!("user catalog found at {}", p.display()),
            hint: None,
        });
    } else {
        checks.push(CheckItem {
            category: "llm".into(),
            name: "model_config".into(),
            status: Status::Warn,
            detail:
                "no VLM_BASE_URL/VLM_API_KEY/VLM_MODEL or ROBONIX_LLM_CATALOG detected in current shell"
                    .into(),
            hint: Some(
                "export VLM_API_KEY, VLM_BASE_URL, VLM_MODEL (or set ROBONIX_LLM_CATALOG) before `rbnx boot`"
                    .into(),
            ),
        });
    }
}

fn check_network(online: bool, checks: &mut Vec<CheckItem>) {
    let proxy = std::env::var("HTTPS_PROXY")
        .or_else(|_| std::env::var("https_proxy"))
        .or_else(|_| std::env::var("HTTP_PROXY"))
        .or_else(|_| std::env::var("http_proxy"))
        .ok()
        .filter(|s| !s.trim().is_empty());
    let no_proxy = std::env::var("NO_PROXY")
        .or_else(|_| std::env::var("no_proxy"))
        .unwrap_or_default();
    if let Some(p) = proxy {
        let has_local = no_proxy.contains("127.0.0.1") && no_proxy.contains("localhost");
        checks.push(CheckItem {
            category: "network".into(),
            name: "proxy".into(),
            status: if has_local { Status::Ok } else { Status::Warn },
            detail: format!(
                "proxy={p} (NO_PROXY={})",
                if no_proxy.is_empty() {
                    "<unset>"
                } else {
                    &no_proxy
                }
            ),
            hint: if has_local {
                None
            } else {
                Some(
                    "add 127.0.0.1,localhost,::1 to NO_PROXY so local gRPC/MCP calls bypass the proxy"
                        .into(),
                )
            },
        });
    } else {
        checks.push(CheckItem {
            category: "network".into(),
            name: "proxy".into(),
            status: Status::Ok,
            detail: "no HTTP/HTTPS proxy set (direct / mirror mode)".into(),
            hint: None,
        });
    }

    if !online {
        checks.push(CheckItem {
            category: "network".into(),
            name: "mirror_probes".into(),
            status: Status::Skip,
            detail: "skipped (pass `--online` to probe GitHub, GHCR mirrors, rsproxy & TUNA PyPI)"
                .into(),
            hint: None,
        });
        return;
    }

    let endpoints = [
        ("github", "https://github.com/"),
        ("gh_proxy_cn", "https://gh-proxy.com/"),
        ("ghcr_daocloud", "https://ghcr.m.daocloud.io/v2/"),
        ("ghcr_nju", "https://ghcr.nju.edu.cn/v2/"),
        ("rsproxy_cn", "https://rsproxy.cn/"),
        (
            "tuna_pypi",
            "https://mirrors.tuna.tsinghua.edu.cn/pypi/web/simple/",
        ),
    ];
    for (name, url) in endpoints {
        let probe = run_cmd(
            "curl",
            &[
                "-sS",
                "-o",
                "/dev/null",
                "-w",
                "%{http_code} %{time_total}s",
                "--connect-timeout",
                "3",
                "--max-time",
                "5",
                url,
            ],
        );
        match probe {
            Some((true, out)) if !out.starts_with("000") => checks.push(CheckItem {
                category: "network".into(),
                name: format!("probe_{name}"),
                status: Status::Ok,
                detail: format!("{url} -> HTTP {out}"),
                hint: None,
            }),
            _ => checks.push(CheckItem {
                category: "network".into(),
                name: format!("probe_{name}"),
                status: Status::Warn,
                detail: format!("{url} unreachable or timed out"),
                hint: Some(
                    "if in China, use `bash scripts/install.sh --cn` and `rbnx pull-images`".into(),
                ),
            }),
        }
    }
}

pub fn execute(config: &Config, json: bool, online: bool) -> Result<()> {
    let platform = detect_platform();
    let mut checks = Vec::new();

    check_robonix_workspace(config, &mut checks);
    check_toolchain(&mut checks);
    check_docker_and_gpu(&platform, &mut checks);
    check_disk_space(&mut checks);
    check_llm_config(&mut checks);
    check_network(online, &mut checks);

    let summary = SummaryCounts {
        ok: checks.iter().filter(|c| c.status == Status::Ok).count(),
        warn: checks.iter().filter(|c| c.status == Status::Warn).count(),
        fail: checks.iter().filter(|c| c.status == Status::Fail).count(),
        skip: checks.iter().filter(|c| c.status == Status::Skip).count(),
    };

    if json {
        let report = DoctorReport {
            platform,
            summary,
            checks,
        };
        println!("{}", serde_json::to_string_pretty(&report)?);
        return Ok(());
    }

    println!(
        "Robonix Doctor — {}/{} {}",
        platform.os,
        platform.arch,
        if platform.is_jetson {
            format!(
                "(Jetson: {})",
                platform.jetson_model.as_deref().unwrap_or("L4T")
            )
        } else {
            String::new()
        }
    );
    println!();
    for item in &checks {
        let tag = match item.status {
            Status::Ok => "[ OK ]",
            Status::Warn => "[WARN]",
            Status::Fail => "[FAIL]",
            Status::Skip => "[SKIP]",
        };
        println!(
            "{tag} {:<10} {:<18} {}",
            item.category, item.name, item.detail
        );
        if let Some(hint) = &item.hint {
            println!("       -> fix: {hint}");
        }
    }
    println!();
    println!(
        "Summary: {} ok, {} warn, {} fail, {} skip",
        summary.ok, summary.warn, summary.fail, summary.skip
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detect_platform_populates_os_and_arch() {
        let p = detect_platform();
        assert!(!p.os.is_empty());
        assert!(!p.arch.is_empty());
    }

    #[test]
    fn doctor_runs_cleanly_in_json_mode() {
        let cfg = Config::default();
        execute(&cfg, true, false).expect("doctor json should succeed");
    }
}
