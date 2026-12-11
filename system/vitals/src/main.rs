// SPDX-License-Identifier: MulanPSL-2.0
//
// robonix-vitals — health monitoring: power state, component health, threshold alerts.
// On startup vitals:
//   1. Connects to atlas, registers as `vitals`.
//   2. Declares gRPC capabilities:
//      - robonix/system/vitals/get    (rpc: GetVitals → VitalsSnapshot)
//      - robonix/system/vitals/stream (topic_out: StreamVitals → stream VitalsSnapshot)
//      - robonix/system/vitals/modules/get (rpc: GetModuleHealthSnapshot)
//   3. Consumes Soma's StreamHealth gRPC stream (real or mock), normalizes
//      SomaHealthSnapshot → VitalsSnapshot via threshold rules.
//   4. Serves all gRPC services on `listen`.
//
// Vitals requires Soma.  Use --mock-soma to run an embedded mock, or point
// --soma-endpoint at a real Soma instance.

mod clock;
mod config;
mod mock_soma;
pub mod module_health;
mod module_health_poll;
mod pb;
mod service;
mod soma_ingest;
mod subprocess;

use anyhow::{Context, Result};
use clap::Parser;
use config::{Args, VITALS_NAMESPACE, VitalsConfig};
use log::info;
use pb::contracts::robonix_lifecycle_driver_server::{
    RobonixLifecycleDriver, RobonixLifecycleDriverServer,
};
use pb::contracts::robonix_system_vitals_get_server::RobonixSystemVitalsGetServer;
use pb::contracts::robonix_system_vitals_modules_get_server::RobonixSystemVitalsModulesGetServer;
use pb::contracts::robonix_system_vitals_stream_server::RobonixSystemVitalsStreamServer;
use pb::lifecycle::{DriverRequest, DriverResponse, LifecycleDriver};
use robonix_atlas::client::channel::{Channel, ChannelContract};
use robonix_atlas::client::{self as atlas_client, AtlasClient};
use robonix_atlas::pb as atlas_pb;
use service::VitalsServiceImpl;
use std::sync::OnceLock;
use std::time::Duration;
use tokio_stream::StreamExt;
use tonic::{Request, Response, Status};

pub(crate) const SHARED_DRIVER_CONTRACT: &str = LifecycleDriver::ID;
const CMD_INIT: u32 = 0;
const CMD_ACTIVATE: u32 = 1;
const CMD_DEACTIVATE: u32 = 2;
const CMD_SHUTDOWN: u32 = 3;

#[derive(Clone)]
pub(crate) struct SystemLifecycleDriver {
    atlas: AtlasClient,
    provider_id: String,
    shutdown_tx: tokio::sync::watch::Sender<bool>,
}

impl SystemLifecycleDriver {
    pub(crate) fn new(atlas: AtlasClient, provider_id: String) -> Self {
        let (shutdown_tx, _) = tokio::sync::watch::channel(false);
        Self {
            atlas,
            provider_id,
            shutdown_tx,
        }
    }

    /// Apply one no-op lifecycle callback and publish its authoritative state
    /// to Atlas. Unknown commands and rejected Atlas transitions are errors.
    pub(crate) async fn transition(&self, command: u32) -> Result<&'static str> {
        let (state, label) = lifecycle_target(command)
            .ok_or_else(|| anyhow::anyhow!("unknown lifecycle command code {command}"))?;
        let mut atlas = self.atlas.clone();
        atlas
            .set_lifecycle_state(&self.provider_id, state, "")
            .await
            .with_context(|| format!("publish lifecycle state for '{}'", self.provider_id))?;
        if command == CMD_SHUTDOWN {
            self.shutdown_tx.send_replace(true);
        }
        Ok(label)
    }

    pub(crate) fn subscribe_shutdown(&self) -> tokio::sync::watch::Receiver<bool> {
        self.shutdown_tx.subscribe()
    }
}

#[tonic::async_trait]
impl RobonixLifecycleDriver for SystemLifecycleDriver {
    /// Serve the shared Driver RPC and report callback/transition failures in
    /// the stable DriverResponse envelope used by launchers.
    async fn driver(
        &self,
        request: Request<DriverRequest>,
    ) -> std::result::Result<Response<DriverResponse>, Status> {
        let response = match self.transition(request.into_inner().command).await {
            Ok(state) => DriverResponse {
                ok: true,
                state: state.to_string(),
                error: String::new(),
            },
            Err(error) => DriverResponse {
                ok: false,
                state: "error".to_string(),
                error: format!("{error:#}"),
            },
        };
        Ok(Response::new(response))
    }
}

fn lifecycle_target(command: u32) -> Option<(atlas_pb::LifecycleState, &'static str)> {
    match command {
        CMD_INIT => Some((atlas_pb::LifecycleState::StateInactive, "inactive")),
        CMD_ACTIVATE => Some((atlas_pb::LifecycleState::StateActive, "active")),
        CMD_DEACTIVATE => Some((atlas_pb::LifecycleState::StateInactive, "inactive")),
        CMD_SHUTDOWN => Some((atlas_pb::LifecycleState::StateTerminated, "terminated")),
        _ => None,
    }
}

/// Wait until Driver(CMD_SHUTDOWN) has published TERMINATED. A watch channel
/// preserves a shutdown sent before this particular waiter starts polling.
pub(crate) async fn wait_for_driver_shutdown(mut shutdown: tokio::sync::watch::Receiver<bool>) {
    if *shutdown.borrow() {
        return;
    }
    while shutdown.changed().await.is_ok() {
        if *shutdown.borrow() {
            return;
        }
    }
}

/// Return a loopback endpoint for an unspecified bind address so the process
/// can self-dial without changing the endpoint it advertises through Atlas.
pub(crate) fn startup_driver_endpoint(listen_addr: std::net::SocketAddr) -> String {
    let ip = match listen_addr.ip() {
        std::net::IpAddr::V4(ip) if ip.is_unspecified() => {
            std::net::IpAddr::V4(std::net::Ipv4Addr::LOCALHOST)
        }
        std::net::IpAddr::V6(ip) if ip.is_unspecified() => {
            std::net::IpAddr::V6(std::net::Ipv6Addr::LOCALHOST)
        }
        ip => ip,
    };
    std::net::SocketAddr::new(ip, listen_addr.port()).to_string()
}

/// Retry while the startup Driver's listener is coming up.
async fn connect_startup_driver(
    atlas: &AtlasClient,
    provider_id: &str,
    endpoint: &str,
) -> Result<Channel<LifecycleDriver>> {
    let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    let channel = loop {
        let result = tokio::time::timeout_at(
            deadline,
            atlas.connect_channel::<LifecycleDriver>(
                provider_id,
                provider_id,
                SHARED_DRIVER_CONTRACT,
                atlas_pb::Transport::Grpc,
            ),
        )
        .await
        .context("connect startup lifecycle Driver timed out")?;
        match result {
            Ok(channel) => break channel,
            Err(_) if tokio::time::Instant::now() < deadline => {
                tokio::time::sleep(Duration::from_millis(25)).await;
            }
            Err(error) => return Err(error).context("connect startup lifecycle Driver"),
        }
    };
    if channel.endpoint != endpoint {
        close_startup_driver(&channel).await;
        anyhow::bail!("Atlas Driver endpoint differs from the advertised listener");
    }
    Ok(channel)
}

async fn initialize_and_activate(channel: Channel<LifecycleDriver>) -> Result<()> {
    let result = async {
        for (command, operation) in [(CMD_INIT, "initialize"), (CMD_ACTIVATE, "activate")] {
            let response = channel
                .call(DriverRequest {
                    command,
                    config_json: "{}".into(),
                })
                .await
                .with_context(|| format!("{operation} startup lifecycle Driver"))?;
            anyhow::ensure!(
                response.ok,
                "{operation} startup lifecycle Driver failed: {}",
                response.error
            );
        }
        Ok::<_, anyhow::Error>(())
    }
    .await;
    close_startup_driver(&channel).await;
    result
}

async fn close_startup_driver(channel: &Channel<LifecycleDriver>) {
    if let Err(error) = channel.close().await {
        log::warn!("close startup lifecycle Driver channel: {error:#}");
    }
}

async fn connect_discovered_channel<C: ChannelContract>(
    atlas: &mut AtlasClient,
    consumer_id: &str,
) -> Result<Option<Channel<C>>> {
    let capabilities = atlas.flatten_capabilities(C::ID, "", C::TRANSPORT).await?;
    let Some(first) = capabilities.first() else {
        return Ok(None);
    };
    if capabilities.len() > 1 {
        log::warn!(
            "[vitals] multiple providers for '{}'; using '{}'",
            C::ID,
            first.provider_id
        );
    }
    atlas
        .connect_channel::<C>(consumer_id, &first.provider_id, C::ID, C::TRANSPORT)
        .await
        .map(Some)
}

#[tokio::main]
async fn main() -> Result<()> {
    let parsed = Args::parse();
    let log_filter = parsed
        .log
        .clone()
        .or_else(|| std::env::var("RUST_LOG").ok())
        .unwrap_or_else(|| "robonix_vitals=info".to_string());
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or(log_filter)).init();

    let cfg = VitalsConfig::resolve(parsed)?;
    if cfg.mock_soma {
        return mock_soma::run_mock_soma(
            &cfg.atlas_endpoint,
            &cfg.mock_soma_id,
            &cfg.mock_soma_listen,
            &cfg.mock_soma_scenario,
            cfg.mock_soma_interval_ms,
            cfg.mock_soma_arm.clone(),
        )
        .await;
    }

    info!("connecting to atlas at {}", cfg.atlas_endpoint);
    let mut atlas =
        AtlasClient::connect_with_retry(&cfg.atlas_endpoint, 10, Duration::from_secs(2))
            .await
            .context("connect to atlas")?;

    atlas
        .register_service(&cfg.id, VITALS_NAMESPACE, "")
        .await?;
    info!("registered as '{}' under '{VITALS_NAMESPACE}'", cfg.id);

    let listen_addr: std::net::SocketAddr = cfg
        .listen
        .parse()
        .with_context(|| format!("invalid vitals listen address '{}'", cfg.listen))?;
    let advertised = startup_driver_endpoint(listen_addr);

    atlas
        .declare_capability(
            &cfg.id,
            SHARED_DRIVER_CONTRACT,
            atlas_pb::Transport::Grpc,
            &advertised,
            atlas_client::grpc_params(
                "capabilities/lifecycle/driver.v1.toml",
                "robonix.contracts.RobonixLifecycleDriver",
                "/robonix.contracts.RobonixLifecycleDriver/Driver",
            ),
        )
        .await
        .context("declare Vitals shared lifecycle Driver")?;
    let lifecycle = SystemLifecycleDriver::new(atlas.clone(), cfg.id.clone());

    // Declare GetVitals RPC.
    atlas
        .declare_capability(
            &cfg.id,
            "robonix/system/vitals/get",
            atlas_pb::Transport::Grpc,
            &advertised,
            atlas_client::grpc_params(
                "capabilities/system/vitals/get.v1.toml",
                "robonix.contracts.RobonixSystemVitalsGet",
                "/robonix.contracts.RobonixSystemVitalsGet/GetVitals",
            ),
        )
        .await?;
    info!("declared GetVitals at {advertised}");

    // Declare StreamVitals server_stream.
    atlas
        .declare_capability(
            &cfg.id,
            "robonix/system/vitals/stream",
            atlas_pb::Transport::Grpc,
            &advertised,
            atlas_client::grpc_params(
                "capabilities/system/vitals/stream.v1.toml",
                "robonix.contracts.RobonixSystemVitalsStream",
                "/robonix.contracts.RobonixSystemVitalsStream/StreamVitals",
            ),
        )
        .await?;
    info!("declared StreamVitals at {advertised}");

    // Declare module health aggregate snapshot RPC.
    atlas
        .declare_capability(
            &cfg.id,
            "robonix/system/vitals/modules/get",
            atlas_pb::Transport::Grpc,
            &advertised,
            atlas_client::grpc_params(
                "capabilities/system/vitals/modules/get.toml",
                "robonix.contracts.RobonixSystemVitalsModulesGet",
                "/robonix.contracts.RobonixSystemVitalsModulesGet/GetModuleHealthSnapshot",
            ),
        )
        .await?;
    info!("declared ModuleHealthSnapshot at {advertised}");

    // Build the shared service state.
    let svc = VitalsServiceImpl::new()?;
    svc.update_self_module_health(&cfg.id)
        .await
        .context("initialize Vitals self module health")?;
    svc.apply_expected_module_config(&cfg.expected_modules)
        .await?;

    let server_shutdown = lifecycle.subscribe_shutdown();
    let server_lifecycle = lifecycle.clone();
    let server_svc = svc.clone();
    let mut server_task = tokio::spawn(async move {
        tonic::transport::Server::builder()
            .add_service(RobonixLifecycleDriverServer::new(server_lifecycle))
            .add_service(RobonixSystemVitalsGetServer::new(server_svc.clone()))
            .add_service(RobonixSystemVitalsStreamServer::new(server_svc.clone()))
            .add_service(RobonixSystemVitalsModulesGetServer::new(server_svc))
            .serve_with_shutdown(listen_addr, wait_for_driver_shutdown(server_shutdown))
            .await
    });
    let startup_driver = tokio::select! {
        result = connect_startup_driver(&atlas, &cfg.id, &advertised) => result?,
        result = &mut server_task => {
            result.context("join Vitals gRPC server")?
                .context("Vitals gRPC server failed before readiness")?;
            anyhow::bail!("Vitals gRPC server stopped before readiness");
        }
    };
    initialize_and_activate(startup_driver)
        .await
        .context("start Vitals lifecycle")?;

    // Heartbeat every 20s to prevent Atlas eviction (90s timeout).
    {
        let mut hb = atlas.clone();
        let provider_id = cfg.id.clone();
        let shutdown = lifecycle.subscribe_shutdown();
        tokio::spawn(async move {
            let mut tick = tokio::time::interval(Duration::from_secs(20));
            tick.tick().await;
            let shutdown = wait_for_driver_shutdown(shutdown);
            tokio::pin!(shutdown);
            loop {
                tokio::select! {
                    _ = &mut shutdown => break,
                    _ = tick.tick() => {
                        if let Err(e) = hb.heartbeat(&provider_id).await {
                            log::warn!("heartbeat failed: {e:#}");
                        }
                    }
                }
            }
        });
    }

    module_health_poll::spawn_module_health_poller(
        atlas.clone(),
        cfg.id.clone(),
        svc.clone(),
        cfg.expected_modules.clone(),
    );

    let soma_rules: Vec<soma_ingest::SomaThresholdRule> =
        match std::fs::read_to_string(&cfg.thresholds_path) {
            Ok(yaml_str) => match soma_ingest::load_soma_thresholds(&yaml_str) {
                Ok(r) => {
                    info!(
                        "loaded {} Soma threshold rules from {}",
                        r.len(),
                        cfg.thresholds_path.display()
                    );
                    r
                }
                Err(e) => {
                    log::error!(
                        "failed to parse Soma threshold file '{}': {e:#}; using defaults",
                        cfg.thresholds_path.display()
                    );
                    soma_ingest::default_thresholds()
                }
            },
            Err(_) => soma_ingest::default_thresholds(),
        };

    let soma_shutdown = lifecycle.subscribe_shutdown();
    let soma_task = tokio::spawn(async move {
        let shutdown = wait_for_driver_shutdown(soma_shutdown);
        tokio::pin!(shutdown);
        loop {
            let connection = tokio::select! {
                biased;
                _ = &mut shutdown => return,
                result = soma_ingest::connect_soma(&mut atlas, &cfg.id, cfg.soma_endpoint.as_deref()) => result,
            };
            match connection {
                Ok(Some(connection)) => {
                    let result = tokio::select! {
                        biased;
                        _ = &mut shutdown => None,
                        result = async {
                            let mut stream = connection.stream().await.context("open Soma StreamHealth")?;
                            info!("[vitals] connected to Soma StreamHealth");
                            while let Some(snapshot) = stream.next().await {
                                let snapshot = snapshot?;
                                let now = match monotonic_ns() {
                                    Ok(now) => now,
                                    Err(error) => {
                                        log::error!("[vitals] time read failed: {error}");
                                        continue;
                                    }
                                };
                                let vitals = soma_ingest::snapshot_to_vitals(&snapshot, &soma_rules, now);
                                svc.update_snapshot(vitals).await;
                            }
                            Ok::<_, anyhow::Error>(())
                        } => Some(result),
                    };
                    if let Err(error) = connection.close().await {
                        log::warn!("[vitals] close Soma health channel: {error:#}");
                    }
                    match result {
                        None => return,
                        Some(Ok(())) => {
                            log::error!("[vitals] Soma StreamHealth ended — reconnecting...");
                        }
                        Some(Err(error)) => {
                            log::error!(
                                "[vitals] Soma StreamHealth error: {error:#} — reconnecting..."
                            );
                        }
                    }
                }
                Ok(None) => log::warn!("[vitals] waiting for Soma health stream..."),
                Err(error) => {
                    log::warn!("[vitals] Soma connect failed: {error:#} — retrying in 2s...")
                }
            }
            tokio::select! {
                _ = &mut shutdown => return,
                _ = tokio::time::sleep(Duration::from_secs(2)) => {},
            }
        }
    });

    info!("Vitals gRPC on {listen_addr} (Soma input)");
    eprintln!("robonix-vitals ready on {listen_addr} (Soma input)");

    server_task
        .await
        .context("join Vitals gRPC server")?
        .context("vitals gRPC server failed")?;
    soma_task
        .await
        .context("join Soma health stream consumer")?;

    Ok(())
}

fn monotonic_ns() -> std::io::Result<u64> {
    static START: OnceLock<u64> = OnceLock::new();
    clock::monotonic_ns(&START)
}

#[cfg(test)]
mod lifecycle_tests {
    use super::*;
    use pb::contracts::robonix_lifecycle_driver_client::RobonixLifecycleDriverClient;
    use robonix_atlas::service::{AtlasRegistry, serve_atlas};
    use std::net::SocketAddr;
    use std::sync::Arc;

    fn reserve_address() -> SocketAddr {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("reserve port");
        listener.local_addr().expect("reserved address")
    }

    #[test]
    fn startup_dial_rewrites_unspecified_addresses() {
        assert_eq!(
            startup_driver_endpoint("0.0.0.0:51001".parse().unwrap()),
            "127.0.0.1:51001"
        );
        assert_eq!(
            startup_driver_endpoint("[::]:51001".parse().unwrap()),
            "[::1]:51001"
        );
    }

    /// Dial a just-spawned Driver server, retrying only the short startup race.
    async fn connect_driver(
        endpoint: String,
    ) -> RobonixLifecycleDriverClient<tonic::transport::Channel> {
        let mut last_error = None;
        for _ in 0..50 {
            match RobonixLifecycleDriverClient::connect(endpoint.clone()).await {
                Ok(client) => return client,
                Err(error) => last_error = Some(error),
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        panic!(
            "connect Driver: {:#}",
            last_error.expect("connection error")
        );
    }

    /// Exercise the generated Driver client against the real tonic endpoint
    /// and verify that both RPCs publish their lifecycle states to Atlas.
    #[tokio::test]
    async fn shared_driver_rpc_is_callable() {
        let atlas_addr = reserve_address();
        let registry = Arc::new(AtlasRegistry::default());
        let atlas_server = tokio::spawn(serve_atlas(Arc::clone(&registry), atlas_addr));
        let mut atlas = AtlasClient::connect_with_retry(
            format!("http://{atlas_addr}"),
            50,
            Duration::from_millis(10),
        )
        .await
        .expect("connect test Atlas");
        let provider_id = "vitals-driver-rpc-test";
        atlas
            .register_service(provider_id, VITALS_NAMESPACE, "")
            .await
            .expect("register test Provider");

        let driver_addr = reserve_address();
        atlas
            .declare_capability(
                provider_id,
                SHARED_DRIVER_CONTRACT,
                atlas_pb::Transport::Grpc,
                &driver_addr.to_string(),
                atlas_client::grpc_params(
                    "capabilities/lifecycle/driver.v1.toml",
                    "robonix.contracts.RobonixLifecycleDriver",
                    "/robonix.contracts.RobonixLifecycleDriver/Driver",
                ),
            )
            .await
            .expect("declare shared Driver");
        let lifecycle = SystemLifecycleDriver::new(atlas.clone(), provider_id.to_string());
        let server_shutdown = lifecycle.subscribe_shutdown();
        let driver_server = tokio::spawn(
            tonic::transport::Server::builder()
                .add_service(RobonixLifecycleDriverServer::new(lifecycle))
                .serve_with_shutdown(driver_addr, wait_for_driver_shutdown(server_shutdown)),
        );
        let mut client = connect_driver(format!("http://{driver_addr}")).await;

        let init = client
            .driver(DriverRequest {
                command: CMD_INIT,
                config_json: "{}".to_string(),
            })
            .await
            .expect("Driver INIT RPC")
            .into_inner();
        assert!(init.ok, "{}", init.error);
        assert_eq!(init.state, "inactive");
        let activate = client
            .driver(DriverRequest {
                command: CMD_ACTIVATE,
                config_json: String::new(),
            })
            .await
            .expect("Driver ACTIVATE RPC")
            .into_inner();
        assert!(activate.ok, "{}", activate.error);
        assert_eq!(activate.state, "active");

        let shutdown = client
            .driver(DriverRequest {
                command: CMD_SHUTDOWN,
                config_json: String::new(),
            })
            .await
            .expect("Driver SHUTDOWN RPC")
            .into_inner();
        assert!(shutdown.ok, "{}", shutdown.error);
        assert_eq!(shutdown.state, "terminated");
        tokio::time::timeout(Duration::from_secs(2), driver_server)
            .await
            .expect("Driver server did not stop after SHUTDOWN")
            .expect("join Driver server")
            .expect("graceful Driver server shutdown");

        let provider = atlas
            .query(
                atlas_pb::Kind::Service,
                provider_id,
                "",
                "",
                atlas_pb::Transport::Unspecified,
            )
            .await
            .expect("query test Provider")
            .pop()
            .expect("test Provider");
        assert_eq!(
            provider.state,
            atlas_pb::LifecycleState::StateTerminated as i32
        );

        atlas_server.abort();
    }
}
