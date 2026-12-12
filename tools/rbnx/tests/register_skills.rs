// SPDX-License-Identifier: MulanPSL-2.0
use nix::sys::signal::{Signal, kill};
use nix::unistd::Pid;
use robonix_atlas::client::AtlasClient;
use robonix_atlas::contract_registry::ContractRegistry;
use robonix_atlas::pb::{Kind, Transport, atlas_server::AtlasServer};
use robonix_atlas::service::{AtlasRegistry, AtlasService};
use robonix_cli::launch::{CMD_INIT, CMD_SHUTDOWN, call_driver_cmd, wait_for_registration_core};
use robonix_cli::manifest::SHARED_LIFECYCLE_DRIVER_CONTRACT as DRIVER;
use std::{fs, sync::Arc, time::Duration};
use tokio::{
    net::TcpListener,
    process::Command,
    time::{sleep, timeout},
};
use tokio_stream::wrappers::TcpListenerStream;

#[tokio::test]
async fn registers_manuals_directly_and_under_a_package_instance() -> anyhow::Result<()> {
    let dir = tempfile::tempdir()?;
    let md = "---\ndescription: Read a camera.\n---\n# Camera";
    fs::write(dir.path().join("code_tools.sensing.md"), md)?;
    fs::write(dir.path().join("pose.md"), "# Pose")?;
    let listener = TcpListener::bind("127.0.0.1:0").await?;
    let address = listener.local_addr()?.to_string();
    let root =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../capabilities/lifecycle");
    let contracts = ContractRegistry::load_from_capabilities_dir(&root)?;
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
        .arg(dir.path())
        .env("ROBONIX_HOME", dir.path())
        .arg("--server")
        .arg(address)
        .env_remove("ROBONIX_DRIVER_CONTRACT_ID")
        .kill_on_drop(true);
    std::os::unix::fs::symlink("code_tools.sensing.md", dir.path().join("link.md"))?;
    let invalid = command.output().await?;
    assert!(!invalid.status.success());
    assert!(String::from_utf8_lossy(&invalid.stderr).contains("regular file"));
    fs::remove_file(dir.path().join("link.md"))?;
    let mut child = command.spawn()?;
    let limit = Duration::from_secs(10);
    let docs = timeout(limit, async {
        loop {
            let docs = atlas
                .query_capabilities("", "", Transport::Unspecified)
                .await?;
            if docs.len() >= 2 {
                return anyhow::Ok(docs);
            }
            anyhow::ensure!(child.try_wait()?.is_none(), "registration exited early");
            sleep(Duration::from_millis(20)).await;
        }
    })
    .await??;
    assert_eq!(docs.len(), 2);
    for (id, text) in [("code_tools.sensing", md), ("pose", "# Pose")] {
        let doc = docs.iter().find(|doc| doc.id == id).unwrap();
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
