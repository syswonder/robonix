// SPDX-License-Identifier: MulanPSL-2.0
//! Shared Driver lifecycle for the Executor service.

use crate::active_plans::PlanRuntime;
use crate::pb::contracts::robonix_lifecycle_driver_server::RobonixLifecycleDriver;
use crate::pb::lifecycle::{DriverRequest, DriverResponse, LifecycleDriver};
use crate::sentinel_runtime::SENTINEL_PROVIDER_ID;
use anyhow::{Context, Result};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::ChannelContract;
use robonix_atlas::pb::{LifecycleState, Transport};
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr};
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::{Mutex, watch};
use tonic::{Request, Response, Status};

const CMD_INIT: u32 = 0;
const CMD_ACTIVATE: u32 = 1;
const CMD_DEACTIVATE: u32 = 2;
const CMD_SHUTDOWN: u32 = 3;

/// Publish lifecycle transitions and request graceful gRPC shutdown.
#[derive(Clone)]
pub struct ExecutorLifecycleDriver {
    /// Registry connection for authoritative provider state.
    atlas: AtlasClient,
    /// Registered Executor provider identity.
    provider_id: String,
    /// Execution admission and active work shared with both Execute RPCs.
    runtime: PlanRuntime,
    /// Serialize lifecycle commands through their Atlas acknowledgement.
    transition_lock: Arc<Mutex<()>>,
    /// Retain shutdown requests until the server and heartbeat observe them.
    shutdown_tx: watch::Sender<bool>,
}

impl ExecutorLifecycleDriver {
    pub fn new(atlas: AtlasClient, provider_id: String, runtime: PlanRuntime) -> Self {
        let (shutdown_tx, _) = watch::channel(false);
        Self {
            atlas,
            provider_id,
            runtime,
            transition_lock: Arc::new(Mutex::new(())),
            shutdown_tx,
        }
    }

    pub fn subscribe_shutdown(&self) -> watch::Receiver<bool> {
        self.shutdown_tx.subscribe()
    }

    async fn transition(&self, command: u32) -> Result<&'static str> {
        let _transition = self.transition_lock.lock().await;
        let (state, label) = match command {
            CMD_INIT | CMD_DEACTIVATE => (LifecycleState::StateInactive, "inactive"),
            CMD_ACTIVATE => (LifecycleState::StateActive, "active"),
            CMD_SHUTDOWN => (LifecycleState::StateTerminated, "terminated"),
            _ => anyhow::bail!("unknown lifecycle command code {command}"),
        };
        if command != CMD_ACTIVATE {
            self.runtime
                .close_admission()
                .await
                .map_err(anyhow::Error::msg)?;
        }
        // Do not reopen admission if publishing a non-active state fails.
        let mut atlas = self.atlas.clone();
        for id in [SENTINEL_PROVIDER_ID, self.provider_id.as_str()] {
            atlas
                .set_lifecycle_state(id, state, "")
                .await
                .with_context(|| format!("publish lifecycle state for '{id}'"))?;
        }
        if command == CMD_ACTIVATE {
            self.runtime.open_admission().await;
        }
        if command == CMD_SHUTDOWN {
            self.shutdown_tx.send_replace(true);
        }
        Ok(label)
    }
}

#[tonic::async_trait]
impl RobonixLifecycleDriver for ExecutorLifecycleDriver {
    async fn driver(
        &self,
        request: Request<DriverRequest>,
    ) -> Result<Response<DriverResponse>, Status> {
        let response = match self.transition(request.into_inner().command).await {
            Ok(state) => DriverResponse {
                ok: true,
                state: state.into(),
                error: String::new(),
            },
            Err(error) => DriverResponse {
                ok: false,
                state: "error".into(),
                error: format!("{error:#}"),
            },
        };
        Ok(Response::new(response))
    }
}

/// Preserve a shutdown sent before a waiter starts polling.
pub async fn wait_for_shutdown(mut shutdown: watch::Receiver<bool>) {
    while !*shutdown.borrow_and_update() {
        if shutdown.changed().await.is_err() {
            break;
        }
    }
}

/// Use a dialable address of the same family when binding all interfaces.
pub fn advertised_endpoint(listen_addr: SocketAddr) -> String {
    let ip = match listen_addr.ip() {
        IpAddr::V4(ip) if ip.is_unspecified() => IpAddr::V4(Ipv4Addr::LOCALHOST),
        IpAddr::V6(ip) if ip.is_unspecified() => IpAddr::V6(Ipv6Addr::LOCALHOST),
        ip => ip,
    };
    SocketAddr::new(ip, listen_addr.port()).to_string()
}

/// Confirm the local Driver is serving before opening admission to plans.
pub async fn initialize_and_activate(
    atlas: &AtlasClient,
    provider_id: &str,
    endpoint: &str,
) -> Result<()> {
    let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    let channel = tokio::time::timeout_at(
        deadline,
        atlas.connect_channel::<LifecycleDriver>(
            provider_id,
            provider_id,
            LifecycleDriver::ID,
            Transport::Grpc,
        ),
    )
    .await
    .context("connect startup lifecycle Driver timed out")?
    .context("connect startup lifecycle Driver")?;
    let result = tokio::time::timeout_at(deadline, async {
        anyhow::ensure!(
            channel.endpoint == endpoint,
            "Atlas Driver endpoint differs from the Executor listener"
        );
        for command in [CMD_INIT, CMD_ACTIVATE] {
            let response = channel
                .call(DriverRequest {
                    command,
                    config_json: "{}".into(),
                })
                .await
                .context("call startup lifecycle Driver")?;
            if !response.ok {
                anyhow::bail!("startup lifecycle Driver failed: {}", response.error);
            }
        }
        Ok(())
    })
    .await;
    let cleanup = channel.close().await;
    result.context("startup lifecycle Driver timed out")??;
    cleanup.context("close startup lifecycle Driver channel")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grpc_server::ExecutorServiceImpl;
    use crate::pb::contracts::robonix_lifecycle_driver_client::RobonixLifecycleDriverClient;
    use crate::pb::contracts::robonix_lifecycle_driver_server::RobonixLifecycleDriverServer;
    use crate::pb::contracts::robonix_system_executor_execute_client::RobonixSystemExecutorExecuteClient;
    use crate::pb::contracts::robonix_system_executor_execute_server::RobonixSystemExecutorExecuteServer;
    use crate::pb::contracts::robonix_system_executor_execute_stream_client::RobonixSystemExecutorExecuteStreamClient;
    use crate::pb::contracts::robonix_system_executor_execute_stream_server::RobonixSystemExecutorExecuteStreamServer;
    use crate::pb::contracts::robonix_system_executor_get_health_client::RobonixSystemExecutorGetHealthClient;
    use crate::pb::contracts::robonix_system_executor_get_health_server::RobonixSystemExecutorGetHealthServer;
    use crate::pb::module_health::GetModuleHealthRequest;
    use crate::pb::pilot::{Plan, RtdlNode};
    use crate::verification::VerificationPolicy;
    use robonix_atlas::client::grpc_params;
    use robonix_atlas::pb::{Kind, Transport};
    use robonix_atlas::service::{AtlasRegistry, serve_atlas};

    #[test]
    fn wildcard_endpoints_keep_the_address_family() {
        for (listen, expected) in [
            ("0.0.0.0:51001", "127.0.0.1:51001"),
            ("[::]:51001", "[::1]:51001"),
            ("127.0.0.2:51001", "127.0.0.2:51001"),
        ] {
            assert_eq!(advertised_endpoint(listen.parse().unwrap()), expected);
        }
    }

    async fn assert_plan_admission(
        execute: &mut RobonixSystemExecutorExecuteClient<tonic::transport::Channel>,
        active: bool,
    ) {
        let result = execute
            .execute(Plan {
                plan_id: "admission-check".into(),
                nodes: vec![RtdlNode {
                    op_id: "root".into(),
                    description: "check lifecycle admission".into(),
                    ..Default::default()
                }],
                ..Default::default()
            })
            .await;
        if !active {
            assert!(
                result
                    .unwrap_err()
                    .message()
                    .contains("not accepting plans")
            );
            return;
        }
        let mut stream = result.unwrap().into_inner();
        let mut completed = false;
        while let Some(event) = stream.message().await.unwrap() {
            if let Some(complete) = event.plan_complete {
                assert!(!complete.any_failed);
                completed = true;
            }
        }
        assert!(completed, "admitted plan must report completion");
    }

    /// Exercise the generated Driver RPC against Atlas, including rejected
    /// transitions and shutdown acknowledgement before server exit.
    #[tokio::test]
    async fn driver_publishes_only_legal_transitions() {
        let atlas_port = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let atlas_addr = atlas_port.local_addr().unwrap();
        drop(atlas_port);
        let atlas_server =
            tokio::spawn(serve_atlas(Arc::new(AtlasRegistry::default()), atlas_addr));
        let mut atlas =
            AtlasClient::connect_with_retry(atlas_addr.to_string(), 50, Duration::from_millis(10))
                .await
                .unwrap();
        let provider_id = "executor-driver-test";
        let incoming =
            tonic::transport::server::TcpIncoming::bind("127.0.0.1:0".parse().unwrap()).unwrap();
        let endpoint = incoming.local_addr().unwrap().to_string();
        let sentinel_incoming =
            tonic::transport::server::TcpIncoming::bind("127.0.0.1:0".parse().unwrap()).unwrap();
        let sentinel_endpoint = sentinel_incoming.local_addr().unwrap().to_string();
        for (id, namespace, address) in [
            (provider_id, crate::config::EXECUTOR_NAMESPACE, &endpoint),
            (
                SENTINEL_PROVIDER_ID,
                crate::sentinel_runtime::SENTINEL_NAMESPACE,
                &sentinel_endpoint,
            ),
        ] {
            atlas.register_service(id, namespace, "").await.unwrap();
            atlas
                .declare_capability(
                    id,
                    LifecycleDriver::ID,
                    Transport::Grpc,
                    address,
                    grpc_params(
                        "capabilities/lifecycle/driver.v1.toml",
                        "robonix.contracts.RobonixLifecycleDriver",
                        "/robonix.contracts.RobonixLifecycleDriver/Driver",
                    ),
                )
                .await
                .unwrap();
        }
        let svc = ExecutorServiceImpl::new(
            atlas.clone(),
            provider_id.into(),
            crate::sentinel_runtime::SentinelRuntime::for_test(),
            false,
            Arc::new(VerificationPolicy::new(false, vec![])),
        );
        let runtime = svc.runtime.clone();
        runtime.close_admission().await.unwrap();
        let driver =
            ExecutorLifecycleDriver::new(atlas.clone(), provider_id.into(), runtime.clone());
        let shutdown = driver.subscribe_shutdown();
        let sentinel_shutdown = driver.subscribe_shutdown();
        let sentinel_server = tokio::spawn(
            tonic::transport::Server::builder()
                .add_service(RobonixLifecycleDriverServer::new(driver.clone()))
                .serve_with_incoming_shutdown(
                    sentinel_incoming,
                    wait_for_shutdown(sentinel_shutdown),
                ),
        );
        let server = tokio::spawn(
            tonic::transport::Server::builder()
                .add_service(RobonixLifecycleDriverServer::new(driver))
                .add_service(RobonixSystemExecutorExecuteServer::new(svc.clone()))
                .add_service(RobonixSystemExecutorExecuteStreamServer::new(svc.clone()))
                .add_service(RobonixSystemExecutorGetHealthServer::new(svc))
                .serve_with_incoming_shutdown(incoming, wait_for_shutdown(shutdown)),
        );
        let mut client =
            RobonixLifecycleDriverClient::connect(format!("http://{sentinel_endpoint}"))
                .await
                .unwrap();
        let mut execute = RobonixSystemExecutorExecuteClient::connect(format!("http://{endpoint}"))
            .await
            .unwrap();
        let mut health =
            RobonixSystemExecutorGetHealthClient::connect(format!("http://{endpoint}"))
                .await
                .unwrap();
        for (command, expected_ok, expected_state, busy) in [
            (CMD_ACTIVATE, false, LifecycleState::StateRegistered, false),
            (CMD_INIT, true, LifecycleState::StateInactive, false),
            (CMD_ACTIVATE, true, LifecycleState::StateActive, false),
            (CMD_INIT, false, LifecycleState::StateActive, true),
            (CMD_DEACTIVATE, false, LifecycleState::StateActive, true),
            (CMD_SHUTDOWN, false, LifecycleState::StateActive, true),
            (99, false, LifecycleState::StateActive, false),
            (CMD_DEACTIVATE, true, LifecycleState::StateInactive, false),
            (CMD_ACTIVATE, true, LifecycleState::StateActive, false),
            (CMD_SHUTDOWN, true, LifecycleState::StateTerminated, false),
        ] {
            if busy {
                runtime
                    .register_plan("busy", Default::default())
                    .await
                    .unwrap();
            }
            let idle_input = if matches!(command, CMD_DEACTIVATE | CMD_SHUTDOWN) && !busy {
                let mut stream_client =
                    RobonixSystemExecutorExecuteStreamClient::connect(format!("http://{endpoint}"))
                        .await
                        .unwrap();
                let (tx, rx) = tokio::sync::mpsc::channel(1);
                let request = tokio::spawn(async move {
                    stream_client
                        .execute_stream(tokio_stream::wrappers::ReceiverStream::new(rx))
                        .await
                });
                tokio::task::yield_now().await;
                Some((tx, request))
            } else {
                None
            };
            let response = client
                .driver(DriverRequest {
                    command,
                    config_json: "{}".into(),
                })
                .await
                .unwrap()
                .into_inner();
            assert_eq!(response.ok, expected_ok, "command {command}: {response:?}");
            assert_eq!(response.error.is_empty(), expected_ok);
            if let Some((_tx, request)) = idle_input {
                let error = tokio::time::timeout(Duration::from_secs(2), request)
                    .await
                    .unwrap()
                    .unwrap()
                    .unwrap_err();
                assert!(
                    error.message().contains("not accepting plans")
                        || (command == CMD_SHUTDOWN && error.code() == tonic::Code::Unavailable)
                );
            }
            if busy {
                assert!(response.error.contains("active plans"));
                runtime.complete_plan("busy").await;
            }
            for id in [provider_id, SENTINEL_PROVIDER_ID] {
                let provider = atlas
                    .query(Kind::Service, id, "", "", Transport::Unspecified)
                    .await
                    .unwrap()
                    .pop()
                    .unwrap();
                assert_eq!(
                    provider.state, expected_state as i32,
                    "{id} command {command}"
                );
            }
            if expected_state != LifecycleState::StateTerminated {
                let active = expected_state == LifecycleState::StateActive;
                let module = health
                    .get_module_health(GetModuleHealthRequest {})
                    .await
                    .unwrap()
                    .into_inner()
                    .report
                    .unwrap()
                    .module
                    .unwrap();
                assert_eq!(module.state, if active { "active" } else { "inactive" });
                assert_plan_admission(&mut execute, active).await;
            }
        }
        drop(client);
        drop(execute);
        drop(health);
        for task in [server, sentinel_server] {
            tokio::time::timeout(Duration::from_secs(2), task)
                .await
                .expect("Driver shutdown must stop both servers")
                .unwrap()
                .unwrap();
        }
        atlas_server.abort();
    }
}
