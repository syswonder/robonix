// SPDX-License-Identifier: MulanPSL-2.0
use std::{fs, path::Path, process::Command};

fn run(root: &Path, args: &[&str], success: bool) -> String {
    let out = Command::new(env!("CARGO_BIN_EXE_rbnx"))
        .current_dir(root)
        .env("ID_TEST_SECRET", "private-example-value")
        .env("ROBONIX_HOME", root)
        .env("ROBONIX_SOURCE_PATH", root)
        .args(args)
        .args(["-f", "deployment.yaml"])
        .output()
        .unwrap();
    let error = String::from_utf8_lossy(&out.stderr).to_string();
    assert_eq!(out.status.success(), success, "{error}");
    error
}

fn fixture() -> tempfile::TempDir {
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path();
    fs::write(
        dir.join("config.yaml"),
        format!(
            "robonix_source_path: {}\npackage_storage_path: ./packages\n",
            dir.display()
        ),
    )
    .unwrap();
    fs::write(dir.join("package_manifest.yaml"),"manifestVersion: 1\npackage: {name: test.camera, version: 0.1.0, description: Camera, license: MIT}\nstart: 'true'\nbuild: 'true'\n").unwrap();
    tmp
}

#[test]
fn fills_only_enabled_instances_and_preserves_source_text() {
    let tmp = fixture();
    let root = tmp.path();
    let path = root.join("deployment.yaml");
    let raw = "# \u{524d}\u{7f6e}\u{6ce8}\u{91ca}\r\nprimitive:\r\n  - {name: old, path: absent, status: disabled}\r\n  - name: left # preserve\r\n    path: ${ROBONIX_SOURCE_PATH}\r\n  - {name: right, path: .}\r\n";
    fs::write(&path, raw).unwrap();
    run(root, &["validate", "--no-fill-pkgid"], true);
    run(
        root,
        &["build", "--no-update-check", "--no-fill-pkgid"],
        true,
    );
    assert_eq!(fs::read_to_string(&path).unwrap(), raw);
    run(root, &["validate"], true);
    let patched = fs::read_to_string(&path).unwrap();
    assert_eq!(patched.matches("package_id").count(), 2);
    assert!(patched.contains("name: left # preserve\r\n    path: ${ROBONIX_SOURCE_PATH}"));
    fs::write(&path, raw).unwrap();
    run(root, &["build", "--no-update-check"], true);
    assert_eq!(fs::read_to_string(&path).unwrap(), patched);
    run(root, &["validate"], true);
    assert_eq!(fs::read_to_string(path).unwrap(), patched);
}

#[test]
fn mismatch_prevents_partial_write_even_when_filling_is_disabled() {
    let tmp = fixture();
    let path = tmp.path().join("deployment.yaml");
    let raw =
        "service: [{name: one, path: .}, {name: two, path: ., package_id: '$ID_TEST_SECRET'}]";
    fs::write(&path, raw).unwrap();
    for args in [
        &["build", "--no-update-check"][..],
        &["validate"],
        &["validate", "--no-fill-pkgid"],
    ] {
        let err = run(tmp.path(), args, false);
        assert!(err.contains("package_id"));
        assert!(!err.contains("private-example-value"));
        assert_eq!(fs::read_to_string(&path).unwrap(), raw);
    }
}

#[test]
fn offline_validation_uses_cached_subdirectory_and_legacy_identity() {
    let tmp = fixture();
    let root = tmp.path();
    let path = root.join("deployment.yaml");
    fs::write(
        &path,
        "skill: [{name: grab, url: https://example.invalid/tools.git, pkgpath: grab}]",
    )
    .unwrap();
    run(root, &["validate"], false);
    let cache = root.join("rbnx-boot/cache/tools/grab");
    assert!(!root.join("rbnx-boot/cache").exists());
    fs::create_dir_all(&cache).unwrap();
    fs::write(cache.join("package_manifest.yaml"),"manifestVersion: 1\npackage: {id: test.grab, version: 0.1.0, description: Grab, license: MIT}\nstart: 'true'\n").unwrap();
    run(root, &["validate"], true);
    assert!(fs::read_to_string(path).unwrap().contains("test.grab"));
}
