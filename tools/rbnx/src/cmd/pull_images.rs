// SPDX-License-Identifier: MulanPSL-2.0
// `rbnx pull-images` — pull prebuilt Robonix Docker images via China/GHCR mirrors
// so developers skip 15-25 minute cold builds.

use anyhow::{Result, bail};
use std::process::Command;

struct ImageSpec {
    short: &'static str,
    remote_name: &'static str,
    local_tag: &'static str,
    x86_only: bool,
    jetson_tag: Option<&'static str>,
}

const STANDARD_IMAGES: &[ImageSpec] = &[
    ImageSpec {
        short: "webots-sim",
        remote_name: "robonix-webots-sim",
        local_tag: "robonix_tiago_sim-sim:latest",
        x86_only: true,
        jetson_tag: None,
    },
    ImageSpec {
        short: "mapping",
        remote_name: "robonix-mapping",
        local_tag: "robonix-mapping:latest",
        x86_only: false,
        jetson_tag: Some("dev-jetpack-arm64"),
    },
    ImageSpec {
        short: "nav2",
        remote_name: "robonix-nav2",
        local_tag: "robonix-nav2:latest",
        x86_only: false,
        jetson_tag: None,
    },
    ImageSpec {
        short: "explore",
        remote_name: "robonix-explore",
        local_tag: "robonix-explore:latest",
        x86_only: false,
        jetson_tag: None,
    },
    ImageSpec {
        short: "scene",
        remote_name: "robonix-scene",
        local_tag: "robonix-scene:latest",
        x86_only: false,
        jetson_tag: None,
    },
    ImageSpec {
        short: "scene-dualmap",
        remote_name: "robonix-scene-dualmap",
        local_tag: "robonix-scene-dualmap:latest",
        x86_only: true,
        jetson_tag: None,
    },
];

fn arch_suffix() -> &'static str {
    match std::env::consts::ARCH {
        "x86_64" => "amd64",
        "aarch64" => "arm64",
        other => other,
    }
}

fn is_jetson() -> bool {
    std::path::Path::new("/etc/nv_tegra_release").is_file()
}

fn docker_has_image(tag: &str) -> bool {
    Command::new("docker")
        .args(["image", "inspect", tag])
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .status()
        .is_ok_and(|s| s.success())
}

pub fn execute(
    tag: Option<String>,
    only: Option<String>,
    mirrors: Option<String>,
    namespace: Option<String>,
    force: bool,
) -> Result<()> {
    let ns = namespace
        .or_else(|| std::env::var("ROBONIX_IMAGE_NAMESPACE").ok())
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "robonix-os".to_string());

    let mirrors_raw = mirrors
        .or_else(|| std::env::var("ROBONIX_GHCR_MIRRORS").ok())
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "ghcr.nju.edu.cn,ghcr.m.daocloud.io,ghcr.io".to_string());
    let mirror_list: Vec<String> = mirrors_raw
        .split(',')
        .map(|s| s.trim().trim_end_matches('/').to_string())
        .filter(|s| !s.is_empty())
        .collect();
    if mirror_list.is_empty() {
        bail!("no container registries configured (set --mirrors or ROBONIX_GHCR_MIRRORS)");
    }

    let filter: Option<Vec<String>> = only.map(|csv| {
        csv.split(',')
            .map(|s| s.trim().to_ascii_lowercase())
            .filter(|s| !s.is_empty())
            .collect()
    });
    let jetson = is_jetson();
    let arch = arch_suffix();

    let mut pulled = 0usize;
    let mut cached = 0usize;
    let mut failed = Vec::new();

    for spec in STANDARD_IMAGES {
        if let Some(f) = &filter {
            if !f
                .iter()
                .any(|item| item == spec.short || item == spec.remote_name)
            {
                continue;
            }
        } else if spec.x86_only && (arch != "amd64" || jetson) {
            println!(
                "[pull-images] skipping {} (x86_64 desktop/sim image)",
                spec.short
            );
            continue;
        }

        if !force && docker_has_image(spec.local_tag) {
            println!("[pull-images] [CACHED] {} ({})", spec.short, spec.local_tag);
            cached += 1;
            continue;
        }

        let effective_tag = if let Some(t) = &tag {
            t.clone()
        } else if jetson && let Some(jt) = spec.jetson_tag {
            jt.to_string()
        } else {
            format!("dev-{arch}")
        };

        let mut ok = false;
        for reg in &mirror_list {
            let remote = format!("{reg}/{ns}/{}:{effective_tag}", spec.remote_name);
            println!("[pull-images] pulling {remote} ...");
            let status = Command::new("docker").args(["pull", &remote]).status();
            if status.is_ok_and(|s| s.success()) {
                let tag_status = Command::new("docker")
                    .args(["tag", &remote, spec.local_tag])
                    .status();
                if tag_status.is_ok_and(|s| s.success()) {
                    println!("[pull-images] [  OK  ] {} -> {}", remote, spec.local_tag);
                    pulled += 1;
                    ok = true;
                    break;
                }
            }
        }
        if !ok {
            eprintln!(
                "[pull-images] [FAILED] {} (tag={effective_tag}) — you can still build locally with `RBNX_BUILD_FROM_SOURCE=1 rbnx build`",
                spec.short
            );
            failed.push(spec.short);
        }
    }

    println!(
        "\nSummary: {pulled} pulled, {cached} already cached, {} failed",
        failed.len()
    );
    if !failed.is_empty() {
        bail!(
            "failed to pull {} image(s): {} (images may not be published for this tag yet, or check network)",
            failed.len(),
            failed.join(", ")
        );
    }
    Ok(())
}
