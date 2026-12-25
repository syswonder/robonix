// SPDX-License-Identifier: MulanPSL-2.0
//! Standalone JSON Sentinel, registered before Executor starts.

mod config;
mod pb;
mod service;

use anyhow::{Context, Result};
use clap::Parser;
use config::{Args, Config};
use pb::contracts::robonix_lifecycle_driver_client::RobonixLifecycleDriverClient;
use pb::contracts::robonix_lifecycle_driver_server::{
    RobonixLifecycleDriver, RobonixLifecycleDriverServer,
};
use pb::contracts::robonix_system_sentinel_check_call_server::RobonixSystemSentinelCheckCallServer;
use pb::contracts::robonix_system_sentinel_list_rules_server::RobonixSystemSentinelListRulesServer;
use pb::contracts::robonix_system_sentinel_replace_rules_server::RobonixSystemSentinelReplaceRulesServer;
use pb::lifecycle::{DriverRequest, DriverResponse, driver_request::DriverRequestEnum};
use robonix_atlas::client::{self as atlas_client, AtlasClient};
use robonix_atlas::pb as atlas_pb;
use robonix_scribe::{info, warn};
use service::{SentinelRuntime, SentinelServiceImpl};
use std::time::Duration;
use tokio::sync::{Mutex, watch};
use tonic::{Request, Response, Status};

/// Serialize Atlas transitions and gate checks on the published lifecycle.
struct Driver {
    /// One command at a time, including its local state update.
    atlas: Mutex<AtlasClient>,
    /// Atlas service controlled by this Driver.
    id: String,
    /// Lets all RPCs observe activation.
    active: watch::Sender<bool>,
    /// Retains a shutdown request until the gRPC server drains.
    shutdown: watch::Sender<bool>,
}

#[tonic::async_trait]
impl RobonixLifecycleDriver for Driver {
    async fn driver(
        &self,
        request: Request<DriverRequest>,
    ) -> Result<Response<DriverResponse>, Status> {
        use DriverRequestEnum::*;
        use atlas_pb::LifecycleState::*;
        let (state, label) = match DriverRequestEnum::try_from(request.into_inner().command as i32)
        {
            Ok(CmdInit | CmdDeactivate) => (StateInactive, "inactive"),
            Ok(CmdActivate) => (StateActive, "active"),
            Ok(CmdShutdown) => (StateTerminated, "terminated"),
            Err(_) => return Err(Status::invalid_argument("unknown lifecycle command")),
        };
        let mut atlas = self.atlas.lock().await;
        // Existing connections can still call us if Atlas loses the acknowledgement.
        if state != StateActive {
            self.active.send_replace(false);
        }
        if let Err(error) = atlas.set_lifecycle_state(&self.id, state, "").await {
            return Ok(Response::new(DriverResponse {
                error: format!("{error:#}"),
                ..Default::default()
            }));
        }
        if state == StateActive {
            self.active.send_replace(true);
        } else if state == StateTerminated {
            self.shutdown.send_replace(true);
        }
        Ok(Response::new(DriverResponse {
            ok: true,
            state: label.into(),
            error: String::new(),
        }))
    }
}

/// Call our own Driver so Atlas sees ACTIVE only once the server accepts RPCs.
async fn initialize_and_activate(endpoint: &str) -> Result<()> {
    tokio::time::timeout(Duration::from_secs(5), async {
        let mut client = RobonixLifecycleDriverClient::connect(format!("http://{endpoint}"))
            .await
            .context("connect startup lifecycle Driver")?;
        for command in [DriverRequestEnum::CmdInit, DriverRequestEnum::CmdActivate] {
            let response = client
                .driver(DriverRequest {
                    command: command as u32,
                    config_json: "{}".into(),
                })
                .await
                .context("call startup lifecycle Driver")?
                .into_inner();
            if !response.ok {
                anyhow::bail!("startup lifecycle Driver failed: {}", response.error);
            }
        }
        Ok(())
    })
    .await
    .context("startup lifecycle Driver timed out")?
}

#[tokio::main]
async fn main() -> Result<()> {
    let args = Args::parse();
    robonix_scribe::init_from_config("sentinel", args.config_json.as_deref());
    let cfg = Config::resolve(args)?;
    let listener = tonic::transport::server::TcpIncoming::bind(cfg.listen)
        .with_context(|| format!("bind Sentinel gRPC at {}", cfg.listen))?
        .with_nodelay(Some(true));
    let address = listener.local_addr()?.to_string();
    let runtime = SentinelRuntime::load(cfg.rules, cfg.rules_seed.as_deref())?;
    let mut atlas = AtlasClient::connect_with_retry(&cfg.atlas, 10, Duration::from_secs(2)).await?;
    atlas
        .register_service(&cfg.id, "robonix/system/sentinel", "")
        .await?;
    declare_sentinel(&mut atlas, &cfg.id, &address).await?;
    let (active, ready) = watch::channel(false);
    let (shutdown, mut rx) = watch::channel(false);
    let driver = Driver {
        atlas: Mutex::new(atlas.clone()),
        id: cfg.id.clone(),
        active,
        shutdown,
    };
    let service = SentinelServiceImpl {
        atlas: atlas.clone(),
        id: cfg.id.clone(),
        runtime,
        active: ready,
    };
    let mut server = tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(RobonixLifecycleDriverServer::new(driver))
            .add_service(RobonixSystemSentinelCheckCallServer::new(service.clone()))
            .add_service(RobonixSystemSentinelListRulesServer::new(service.clone()))
            .add_service(RobonixSystemSentinelReplaceRulesServer::new(service))
            .serve_with_incoming_shutdown(listener, async move {
                let _ = rx.wait_for(|stop| *stop).await;
            }),
    );
    tokio::select! {
        result = &mut server => {
            result??;
            anyhow::bail!("Sentinel stopped before activation");
        }
        result = initialize_and_activate(&address) => result?,
    }
    info!("Sentinel '{}' ready on {address}", cfg.id);
    let mut tick = tokio::time::interval(Duration::from_secs(20));
    loop {
        tokio::select! {
            result = &mut server => return Ok(result??),
            _ = tick.tick() => {
                if let Err(error) = atlas.heartbeat(&cfg.id).await {
                    warn!("Sentinel heartbeat failed: {error:#}");
                }
            }
        }
    }
}

async fn declare_sentinel(atlas: &mut AtlasClient, id: &str, endpoint: &str) -> Result<()> {
    for (contract_id, contract_path, service_name, method_path) in [
        (
            "robonix/lifecycle/driver",
            "capabilities/lifecycle/driver.v1.toml",
            "robonix.contracts.RobonixLifecycleDriver",
            "/robonix.contracts.RobonixLifecycleDriver/Driver",
        ),
        (
            "robonix/system/sentinel/check_call",
            "capabilities/system/sentinel/check_call.v1.toml",
            "robonix.contracts.RobonixSystemSentinelCheckCall",
            "/robonix.contracts.RobonixSystemSentinelCheckCall/CheckCall",
        ),
        (
            "robonix/system/sentinel/list_rules",
            "capabilities/system/sentinel/list_rules.v1.toml",
            "robonix.contracts.RobonixSystemSentinelListRules",
            "/robonix.contracts.RobonixSystemSentinelListRules/ListRules",
        ),
        (
            "robonix/system/sentinel/replace_rules",
            "capabilities/system/sentinel/replace_rules.v1.toml",
            "robonix.contracts.RobonixSystemSentinelReplaceRules",
            "/robonix.contracts.RobonixSystemSentinelReplaceRules/ReplaceRules",
        ),
    ] {
        atlas
            .declare_capability(
                id,
                contract_id,
                atlas_pb::Transport::Grpc,
                endpoint,
                atlas_client::grpc_params(contract_path, service_name, method_path),
            )
            .await?;
    }
    Ok(())
}
