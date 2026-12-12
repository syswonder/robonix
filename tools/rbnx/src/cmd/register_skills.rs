// SPDX-License-Identifier: MulanPSL-2.0

use anyhow::{Context, Result, ensure};
use robonix_atlas::client::{AtlasClient, grpc_params};
use robonix_atlas::pb::{LifecycleState, RegisterRequest, Transport};
use robonix_cli::launch::{
    CMD_ACTIVATE, CMD_DEACTIVATE, CMD_INIT, CMD_SHUTDOWN, snapshot_provider_ids,
};
use robonix_cli::manifest::{self, SHARED_LIFECYCLE_DRIVER_CONTRACT};
use robonix_cli::pb::lifecycle::{DriverRequest, DriverResponse};
use robonix_lifecycle_driver_server::{RobonixLifecycleDriver, RobonixLifecycleDriverServer};
use std::{env, fs, os::unix::fs::OpenOptionsExt, path::Path, sync::Arc, time::Duration};
use tokio::{
    net::TcpListener,
    signal::unix::{SignalKind, signal},
    sync::Notify,
};
use tokio_stream::wrappers::TcpListenerStream;
use tonic::{Request, Response, Status};

include!(concat!(env!("OUT_DIR"), "/driver/robonix.contracts.rs"));

const MAX_SEGMENTS: usize = 8;

fn manuals(dir: &Path) -> Result<Vec<RegisterRequest>> {
    let mut docs = Vec::new();
    collect_manuals(&dir.canonicalize()?, Path::new(""), &mut docs)?;
    ensure!(!docs.is_empty(), "no .md manuals in {}", dir.display());
    docs.sort_unstable_by(|a, b| a.id.cmp(&b.id));
    for pair in docs.windows(2) {
        ensure!(
            pair[0].id != pair[1].id,
            "duplicate skill id '{}'",
            pair[0].id
        );
    }
    Ok(docs)
}

fn collect_manuals(dir: &Path, prefix: &Path, docs: &mut Vec<RegisterRequest>) -> Result<()> {
    for entry in fs::read_dir(dir)? {
        let entry = entry?;
        let path = entry.path();
        let meta = fs::symlink_metadata(&path)?;
        ensure!(
            !meta.is_symlink(),
            "symlink in skill directory: {}",
            path.display()
        );
        let name = entry.file_name();
        let name = name.as_encoded_bytes();
        let segment = if meta.is_dir() {
            name
        } else if let Some(stem) = name.strip_suffix(b".md") {
            stem
        } else {
            continue;
        };
        let segment = std::str::from_utf8(segment).context("invalid skill filename")?;
        ensure!(
            !segment.is_empty()
                && segment
                    .bytes()
                    .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == b'_'),
            "invalid skill id segment '{segment}'"
        );
        let id = prefix.join(segment);
        if meta.is_dir() {
            ensure!(
                id.components().count() < MAX_SEGMENTS,
                "skill id exceeds {MAX_SEGMENTS} segments"
            );
            collect_manuals(&path, &id, docs)?;
            continue;
        }
        let id = id.display().to_string();
        ensure!(meta.is_file(), "expected a regular file: {id}");
        let file = fs::File::options()
            .read(true)
            .custom_flags(nix::libc::O_NOFOLLOW | nix::libc::O_NONBLOCK)
            .open(&path)
            .with_context(|| format!("open regular file {}", path.display()))?;
        let md = std::io::read_to_string(file).with_context(|| format!("read {id}"))?;
        ensure!(!md.trim().is_empty(), "empty skill manual {id}");
        docs.push(RegisterRequest {
            namespace: format!("robonix/skill/{id}"),
            id,
            capability_md_path: path.display().to_string(),
            capability_md: md,
        });
    }
    Ok(())
}

pub(super) async fn execute(dir: &Path, server: &str) -> Result<()> {
    let mut docs = manuals(dir)?;
    let instance = if env::var_os("ROBONIX_DRIVER_CONTRACT_ID").is_some() {
        let id = match env::var("RBNX_INSTANCE_NAME") {
            Ok(name) => name,
            Err(_) => {
                manifest::load_from_path(Path::new(manifest::MANIFEST_FILE))?
                    .package
                    .name
            }
        };
        ensure!(
            docs.iter().all(|doc| doc.id != id),
            "skill id '{id}' matches package instance"
        );
        docs.push(RegisterRequest {
            id: id.clone(),
            namespace: "robonix/lifecycle".into(),
            ..Default::default()
        });
        Some(id)
    } else {
        None
    };
    let mut atlas = AtlasClient::connect(super::canonical_endpoint(server)).await?;
    // Atlas permits same-kind takeover. Serialize the check and registration
    // across commands sharing this Robonix home.
    let lock = fs::File::open(robonix_cli::Config::robonix_home_dir()?)?;
    tokio::task::block_in_place(|| lock.lock())?;
    let existing = snapshot_provider_ids(&mut atlas).await?;
    for doc in &docs {
        ensure!(
            !existing.contains_key(&doc.id),
            "'{}' already registered",
            doc.id
        );
    }
    let mut registered = Vec::new();
    let result = async {
        let mut interrupt = signal(SignalKind::interrupt())?;
        let mut terminate = signal(SignalKind::terminate())?;
        for doc in docs {
            // RegisterSkill returns only the ID. Track each generation even on partial failure.
            let path = doc.capability_md_path.clone();
            let id = atlas.inner().register_skill(doc).await?.into_inner().id;
            let record = atlas
                .query_skills(&id, "", "", Transport::Unspecified)
                .await?
                .into_iter()
                .find(|r| r.capability_md_path == path)
                .with_context(|| format!("lost registration for '{id}'"))?;
            registered.push((id, record.registration_id));
        }
        drop(lock);
        let driver = serve(atlas.clone(), instance);
        tokio::select! {
            result = driver => result,
            result = heartbeat(&mut atlas, &registered) => result,
            _ = interrupt.recv() => Ok(()),
            _ = terminate.recv() => Ok(()),
        }
    }
    .await;
    // Unregister is id-only. Leave any later registration of the same id alone.
    let current = match snapshot_provider_ids(&mut atlas).await {
        Ok(current) => current,
        Err(error) => return result.and(Err(error.context("check registrations before cleanup"))),
    };
    for (id, generation) in registered {
        if current.get(&id) != Some(&generation) {
            continue;
        }
        if let Err(error) = atlas.unregister(&id).await {
            robonix_scribe::warn!("unregister {id}: {error:#}");
        }
    }
    result
}

async fn heartbeat(atlas: &mut AtlasClient, registered: &[(String, String)]) -> Result<()> {
    loop {
        tokio::time::sleep(Duration::from_secs(20)).await;
        for (id, _) in registered {
            atlas.heartbeat(id).await?;
        }
    }
}

async fn serve(mut atlas: AtlasClient, instance: Option<String>) -> Result<()> {
    let Some(id) = instance else {
        return std::future::pending().await;
    };
    let listener = TcpListener::bind("127.0.0.1:0").await?;
    atlas
        .declare_capability(
            &id,
            SHARED_LIFECYCLE_DRIVER_CONTRACT,
            Transport::Grpc,
            &listener.local_addr()?.to_string(),
            grpc_params(
                "capabilities/lifecycle/driver.v1.toml",
                "robonix.contracts.RobonixLifecycleDriver",
                "/robonix.contracts.RobonixLifecycleDriver/Driver",
            ),
        )
        .await?;
    let driver = Arc::new(Driver {
        atlas,
        id,
        stop: Notify::new(),
    });
    tonic::transport::Server::builder()
        .add_service(RobonixLifecycleDriverServer::from_arc(driver.clone()))
        .serve_with_incoming_shutdown(TcpListenerStream::new(listener), driver.stop.notified())
        .await?;
    Ok(())
}

/// The launcher's shared Driver keeps lifecycle traffic separate from the manuals.
struct Driver {
    /// Connection for publishing the launcher's state.
    atlas: AtlasClient,
    /// Deployment instance awaited by the parent process.
    id: String,
    /// Drain the server after replying to shutdown.
    stop: Notify,
}

#[tonic::async_trait]
impl RobonixLifecycleDriver for Driver {
    async fn driver(
        &self,
        request: Request<DriverRequest>,
    ) -> Result<Response<DriverResponse>, Status> {
        let (state, label) = match request.into_inner().command {
            CMD_INIT | CMD_DEACTIVATE => (LifecycleState::StateInactive, "inactive"),
            CMD_ACTIVATE => (LifecycleState::StateActive, "active"),
            CMD_SHUTDOWN => (LifecycleState::StateTerminated, "terminated"),
            _ => return Err(Status::invalid_argument("unknown lifecycle command")),
        };
        self.atlas
            .clone()
            .set_lifecycle_state(&self.id, state, "")
            .await
            .map_err(|e| Status::internal(format!("{e:#}")))?;
        if state == LifecycleState::StateTerminated {
            self.stop.notify_one();
        }
        Ok(Response::new(DriverResponse {
            ok: true,
            state: label.into(),
            error: String::new(),
        }))
    }
}

#[test]
fn accepts_symlinked_parent_but_rejects_symlinks_inside_skills() -> Result<()> {
    use std::os::unix::{ffi::OsStrExt, fs::symlink};

    let temp = tempfile::tempdir()?;
    let root = temp.path();
    fs::create_dir_all(root.join("repo/skills"))?;
    symlink("repo", root.join("checkout"))?;
    let skills = root.join("checkout/skills");
    fs::write(skills.join("pose.md"), "# Pose")?;
    fs::write(skills.join(std::ffi::OsStr::from_bytes(b"\xff.txt")), "")?;
    assert_eq!(manuals(&skills)?[0].id, "pose");
    symlink("pose.md", skills.join("link.txt"))?;
    let error = manuals(&skills).unwrap_err();
    assert!(error.to_string().contains("symlink"));
    Ok(())
}
