// SPDX-License-Identifier: MulanPSL-2.0

use std::{fs, process::Command};

use robonix_cli::manifest::{KEYSTONE_BOOTSTRAP_PASSWORD_ENV, SESSION_TOKEN_ENV};

#[test]
fn deployment_build_scripts_cannot_inherit_keystone_credentials() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    let config = robonix_cli::Config {
        robonix_source_path: Some(root.to_owned()),
        package_storage_path: root.join("packages"),
    };
    fs::write(
        root.join("config.yaml"),
        serde_yaml::to_string(&config).unwrap(),
    )
    .unwrap();
    fs::write(
        root.join("package_manifest.yaml"),
        r#"
manifestVersion: 1
package: {name: probe, version: "1", description: Probe, license: MIT}
start: "true"
build: |
  test -z "${ROBONIX_KEYSTONE_BOOTSTRAP_ADMIN_PASSWORD+x}" &&
  test -z "${ROBONIX_SESSION_TOKEN+x}" &&
  test -z "$COPIED_PASSWORD$COPIED_TOKEN" &&
  test "$PACKAGE_SETTING" = kept
"#,
    )
    .unwrap();
    let deployment = root.join("deployment.yaml");
    fs::write(
        &deployment,
        r#"
env:
  ROBONIX_KEYSTONE_BOOTSTRAP_ADMIN_PASSWORD: manifest-bootstrap
  ROBONIX_SESSION_TOKEN: manifest-token
  COPIED_PASSWORD: ${ROBONIX_KEYSTONE_BOOTSTRAP_ADMIN_PASSWORD}
  COPIED_TOKEN: ${ROBONIX_SESSION_TOKEN}
  PACKAGE_SETTING: kept
service: [{name: probe, path: .}]
"#,
    )
    .unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_rbnx"))
        .args(["build", "--no-update-check", "-f"])
        .arg(deployment)
        .env("ROBONIX_HOME", root)
        .env(KEYSTONE_BOOTSTRAP_PASSWORD_ENV, "operator-bootstrap")
        .env(SESSION_TOKEN_ENV, "operator-token")
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    assert!(root.join("rbnx-build/.rbnx-built").exists());
}

#[test]
fn build_expands_manifest_env_before_checking_status() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    fs::write(
        root.join("config.yaml"),
        "robonix_source_path: .\npackage_storage_path: packages\n",
    )
    .unwrap();
    fs::write(
        root.join("robonix_manifest.yaml"),
        r#"
name: env-disabled-check
env:
  FEATURE_STATE: disabled
system:
  scene:
    status: ${FEATURE_STATE}
primitive:
  - name: probe
    path: probe
    status: $FEATURE_STATE
"#,
    )
    .unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_rbnx"))
        .current_dir(root)
        .env("ROBONIX_HOME", root)
        .env_remove("FEATURE_STATE")
        .env("NO_COLOR", "1")
        .args(["build", "--no-update-check", "-f", "robonix_manifest.yaml"])
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let stdout = String::from_utf8_lossy(&result.stdout);
    for entry in ["system scene", "primitive probe"] {
        assert!(
            stdout
                .lines()
                .any(|line| line.contains(entry) && line.ends_with("disabled")),
            "{stdout}"
        );
    }
}
