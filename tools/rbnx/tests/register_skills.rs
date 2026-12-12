// SPDX-License-Identifier: MulanPSL-2.0
use nix::sys::signal::{Signal, kill};
use nix::unistd::Pid;
use robonix_atlas::client::AtlasClient;
use robonix_atlas::contract_registry::ContractRegistry;
use robonix_atlas::pb::{Kind, Transport, atlas_server::AtlasServer};
use robonix_atlas::service::{AtlasRegistry, AtlasService};
use robonix_cli::launch::{CMD_INIT, CMD_SHUTDOWN, call_driver_cmd, wait_for_registration_core};
use robonix_cli::manifest::SHARED_LIFECYCLE_DRIVER_CONTRACT as DRIVER;
use std::{fs, os::unix::fs::symlink, sync::Arc, time::Duration};
use tokio::{
    net::TcpListener,
    process::Command,
    time::{sleep, timeout},
};
use tokio_stream::wrappers::TcpListenerStream;

#[tokio::test]
async fn rejects_invalid_manual_trees_before_contacting_atlas() -> anyhow::Result<()> {
    async fn reject(dir: &std::path::Path, reason: &str) -> anyhow::Result<()> {
        let mut command = Command::new(env!("CARGO_BIN_EXE_rbnx"));
        command
            .arg("register-skills")
            .arg(dir)
            .args(["--server", "127.0.0.1:0"])
            .kill_on_drop(true);
        let result = timeout(Duration::from_secs(10), command.output()).await??;
        assert!(!result.status.success());
        assert!(
            String::from_utf8_lossy(&result.stderr).contains(reason),
            "expected {reason}: {result:?}"
        );
        Ok(())
    }

    let temp = tempfile::tempdir()?;
    let root = temp.path().canonicalize()?;
    let skills = root.join("skills");
    for (path, contents, reason) in [
        ("bad.id.md", "doc", "invalid skill id"),
        ("Upper.md", "doc", "invalid skill id"),
        (".md", "doc", "invalid skill id"),
        ("bad-dir/leaf.md", "doc", "invalid skill id"),
        ("a/b/c/d/e/f/g/h/i.md", "doc", "exceeds 8"),
        ("nested/leaf.md", "  \n", "empty skill manual"),
    ] {
        let file = skills.join(path);
        fs::create_dir_all(file.parent().unwrap())?;
        fs::write(file, contents)?;
        reject(&skills, reason).await?;
        fs::remove_dir_all(&skills)?;
    }
    fs::create_dir(&skills)?;
    nix::unistd::mkfifo(&skills.join("pipe.md"), nix::sys::stat::Mode::S_IRUSR)?;
    reject(&skills, "regular file").await?;
    fs::remove_file(skills.join("pipe.md"))?;
    fs::write(root.join("outside.md"), "doc")?;
    for (target, link) in [("../outside.md", "file.md"), ("..", "subdir")] {
        symlink(target, skills.join(link))?;
        reject(&skills, "symlink").await?;
        fs::remove_file(skills.join(link))?;
    }
    reject(&skills, "no .md manuals").await
}

#[tokio::test]
async fn registers_manuals_directly_and_under_a_package_instance() -> anyhow::Result<()> {
    let dir = tempfile::tempdir()?;
    let md = "---\ndescription: Read a camera.\n---\n# Camera";
    let root = dir.path().canonicalize()?;
    fs::create_dir(root.join("code_tools"))?;
    fs::write(root.join("code_tools/sensing.md"), md)?;
    fs::create_dir_all(root.join("a/b/c/d/e/f/g_1"))?;
    fs::write(root.join("a/b/c/d/e/f/g_1/pose.md"), "# Nested pose")?;
    fs::write(root.join("ignore.txt"), "ignored")?;
    fs::write(dir.path().join("pose.md"), "# Pose")?;
    let listener = TcpListener::bind("127.0.0.1:0").await?;
    let address = listener.local_addr()?.to_string();
    let lifecycle =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../capabilities/lifecycle");
    let contracts = ContractRegistry::load_from_capabilities_dir(&lifecycle)?;
    let service = AtlasService::new(Arc::new(AtlasRegistry::with_contracts(contracts)));
    tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(AtlasServer::new(service))
            .serve_with_incoming(TcpListenerStream::new(listener)),
    );
    let mut atlas = AtlasClient::connect(&address).await?;
    let mut command = Command::new(env!("CARGO_BIN_EXE_rbnx"));
    command
        .arg("register-skills")
        .arg(&root)
        .env("ROBONIX_HOME", dir.path())
        .arg("--server")
        .arg(address)
        .env_remove("ROBONIX_DRIVER_CONTRACT_ID")
        .kill_on_drop(true);
    let mut child = command.spawn()?;
    let limit = Duration::from_secs(10);
    let docs = timeout(limit, async {
        loop {
            let docs = atlas
                .query_capabilities("", "", Transport::Unspecified)
                .await?;
            if docs.len() >= 3 {
                return anyhow::Ok(docs);
            }
            anyhow::ensure!(child.try_wait()?.is_none(), "registration exited early");
            sleep(Duration::from_millis(20)).await;
        }
    })
    .await??;
    assert_eq!(docs.len(), 3);
    for (id, text) in [
        ("code_tools/sensing", md),
        ("a/b/c/d/e/f/g_1/pose", "# Nested pose"),
        ("pose", "# Pose"),
    ] {
        let doc = docs.iter().find(|doc| doc.id == id).unwrap();
        assert_eq!(doc.namespace, format!("robonix/skill/{id}"));
        assert_eq!(
            doc.capability_md_path,
            root.join(format!("{id}.md")).to_str().unwrap()
        );
        assert_eq!(doc.kind(), Kind::Skill);
        assert!(doc.capabilities.is_empty());
        assert_eq!(doc.capability_md, text);
    }
    let duplicate = timeout(limit, command.output()).await??;
    assert!(!duplicate.status.success());
    assert!(String::from_utf8_lossy(&duplicate.stderr).contains("already registered"));
    atlas.register_skill("pose", "replacement", "").await?;
    kill(Pid::from_raw(child.id().unwrap() as i32), Signal::SIGTERM)?;
    assert!(timeout(limit, child.wait()).await??.success());
    let remaining = atlas
        .query_capabilities("", "", Transport::Unspecified)
        .await?;
    assert_eq!(remaining.len(), 1);
    assert_eq!(remaining[0].namespace, "replacement");
    atlas.unregister("pose").await?;

    let mut child = command
        .env("ROBONIX_DRIVER_CONTRACT_ID", DRIVER)
        .env("RBNX_INSTANCE_NAME", "manuals")
        .spawn()?;
    let before = Default::default();
    let ready = wait_for_registration_core(&mut atlas, &before, "manuals", "test");
    assert_eq!(timeout(limit, ready).await??.driver_contracts, [DRIVER]);
    for cmd in [CMD_INIT, CMD_SHUTDOWN] {
        call_driver_cmd(&mut atlas, "manuals", DRIVER, cmd, "{}".into(), "test").await?;
    }
    assert!(timeout(limit, child.wait()).await??.success());
    assert!(
        atlas
            .query_capabilities("", "", Transport::Unspecified)
            .await?
            .is_empty()
    );
    Ok(())
}
