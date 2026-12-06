// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//
// robonix-executor — capability-call dispatch runtime.
// On startup Executor:
//   1. Registers Executor and any configured Sentinel with Atlas.
//   2. Declares their gRPC capabilities.
//   3. Declares built-in capabilities under `robonix/system/executor/builtin/<op>`
//      so pilot's atlas-driven discovery surfaces them to the LLM as plain
//      capabilities. Calls hitting these contracts short-circuit to in-process
//      handlers in `dispatch::builtin` — no MCP loopback.
//   4. Serves Execute on `listen`. Per-call dispatch resolves provider via
//      `ConnectCapability(provider_id, contract_id, MCP)` on atlas.

mod active_plans;
mod capability_execution;
use robonix_executor::config;
mod dispatch;
mod execution_context;
mod expression;
mod grpc_server;
mod lifecycle;
mod output_view;
mod pb;
mod plan_input;
mod plan_scheduler;
mod rtdl_events;
mod sentinel_runtime;
mod verification;

// Preserve the unchanged dispatch module's imports during this reorganization.
use active_plans as plan_runtime;
use rtdl_events as rtdl_wire;

use anyhow::{Context, Result};
use clap::Parser;
use config::{Args, EXECUTOR_NAMESPACE, ExecutorConfig};
use dispatch::builtin::BUILTINS;
use grpc_server::ExecutorServiceImpl;
use lifecycle::{ExecutorLifecycleDriver, SHARED_DRIVER_CONTRACT};
use pb::contracts::robonix_lifecycle_driver_server::RobonixLifecycleDriverServer;
use pb::contracts::robonix_system_executor_cancel_all_plans_server::RobonixSystemExecutorCancelAllPlansServer;
use pb::contracts::robonix_system_executor_control_plan_server::RobonixSystemExecutorControlPlanServer;
use pb::contracts::robonix_system_executor_execute_server::RobonixSystemExecutorExecuteServer;
use pb::contracts::robonix_system_executor_execute_stream_server::RobonixSystemExecutorExecuteStreamServer;
use pb::contracts::robonix_system_executor_get_health_server::RobonixSystemExecutorGetHealthServer;
use pb::contracts::robonix_system_executor_list_active_plans_server::RobonixSystemExecutorListActivePlansServer;
use pb::contracts::robonix_system_sentinel_list_rules_server::RobonixSystemSentinelListRulesServer;
use pb::contracts::robonix_system_sentinel_replace_rules_server::RobonixSystemSentinelReplaceRulesServer;
use robonix_atlas::client::{self as atlas_client, AtlasClient};
use robonix_atlas::pb as atlas_pb;
use robonix_scribe::{info, warn};
use sentinel_runtime::{
    SENTINEL_NAMESPACE, SENTINEL_PROVIDER_ID, SentinelRuntime, SentinelServiceImpl,
};
use std::sync::Arc;
use std::time::Duration;

#[tokio::main]
async fn main() -> Result<()> {
    run()
        .await
        .inspect_err(|error| robonix_scribe::error!("{error:#}"))
}

async fn run() -> Result<()> {
    let mut parsed = Args::parse();
    let ready_file = parsed.ready_file.take();
    // Apply the manifest's per-component `log:` level (delivered inside
    // --config-json) to scribe's file sink before the first log line.
    robonix_scribe::init_from_config("executor", parsed.config_json.as_deref());
    info!("robonix-executor starting");

    let cfg = ExecutorConfig::resolve(parsed)?;

    info!("connecting to atlas at {}", cfg.atlas_endpoint);
    let mut atlas =
        AtlasClient::connect_with_retry(&cfg.atlas_endpoint, 10, Duration::from_secs(2))
            .await
            .context("connect to atlas")?;
    let (sentinel, sentinel_incoming) = cfg
        .sentinel
        .map(|config| -> Result<_> {
            let runtime = SentinelRuntime::load(&config.rules, atlas.clone(), config.strategies)?;
            let incoming = tonic::transport::server::TcpIncoming::bind(config.listen)
                .with_context(|| format!("bind Sentinel gRPC at {}", config.listen))?
                .with_nodelay(Some(true));
            Ok((runtime, incoming))
        })
        .transpose()?
        .unzip();

    let listen_addr: std::net::SocketAddr = cfg
        .listen
        .parse()
        .with_context(|| format!("invalid executor listen address '{}'", cfg.listen))?;
    // Own the port before self-dialing, so startup cannot reach another server.
    let incoming = tonic::transport::server::TcpIncoming::bind(listen_addr)
        .with_context(|| format!("bind executor gRPC at {listen_addr}"))?
        .with_nodelay(Some(true));
    let listen_addr = incoming.local_addr().context("executor listener address")?;
    let advertised = config::advertised_endpoint(listen_addr).to_string();
    let sentinel_advertised = sentinel_incoming
        .as_ref()
        .map(|incoming| {
            incoming
                .local_addr()
                .map(|addr| config::advertised_endpoint(addr).to_string())
        })
        .transpose()
        .context("Sentinel listener address")?;
    let mut providers = Vec::new();
    if let Some(endpoint) = &sentinel_advertised {
        providers.push((SENTINEL_PROVIDER_ID, SENTINEL_NAMESPACE, endpoint));
    }
    providers.push((cfg.id.as_str(), EXECUTOR_NAMESPACE, &advertised));
    for &(id, namespace, endpoint) in &providers {
        atlas.register_service(id, namespace, "").await?;
        info!("registered as '{id}' under '{namespace}'");
        atlas
            .declare_capability(
                id,
                SHARED_DRIVER_CONTRACT,
                atlas_pb::Transport::Grpc,
                endpoint,
                atlas_client::grpc_params(
                    "capabilities/lifecycle/driver.v1.toml",
                    "robonix.contracts.RobonixLifecycleDriver",
                    "/robonix.contracts.RobonixLifecycleDriver/Driver",
                ),
            )
            .await
            .with_context(|| format!("declare shared lifecycle Driver for '{id}'"))?;
    }

    // Execute RPC: pilot → executor for plan dispatch.
    atlas
        .declare_capability(
            &cfg.id,
            "robonix/system/executor/execute",
            atlas_pb::Transport::Grpc,
            &advertised,
            atlas_client::grpc_params(
                "capabilities/system/executor/execute.v1.toml",
                "robonix.contracts.RobonixSystemExecutorExecute",
                "/robonix.contracts.RobonixSystemExecutorExecute/Execute",
            ),
        )
        .await?;

    atlas
        .declare_capability(
            &cfg.id,
            "robonix/system/executor/execute_stream",
            atlas_pb::Transport::Grpc,
            &advertised,
            atlas_client::grpc_params(
                "capabilities/system/executor/execute_stream.v1.toml",
                "robonix.contracts.RobonixSystemExecutorExecuteStream",
                "/robonix.contracts.RobonixSystemExecutorExecuteStream/ExecuteStream",
            ),
        )
        .await?;

    if let Some(endpoint) = &sentinel_advertised {
        for (contract_id, contract_path, service_name, method_path) in [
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
                    SENTINEL_PROVIDER_ID,
                    contract_id,
                    atlas_pb::Transport::Grpc,
                    endpoint,
                    atlas_client::grpc_params(contract_path, service_name, method_path),
                )
                .await?;
        }
    }

    // Out-of-band RTDL meta operations. These never enter PlanRuntime as a
    // new plan, so canceling work cannot create a self-referential cancel tree.
    atlas
        .declare_capability(
            &cfg.id,
            "robonix/system/executor/control_plan",
            atlas_pb::Transport::Grpc,
            &advertised,
            atlas_client::grpc_params(
                "capabilities/system/executor/control_plan.v1.toml",
                "robonix.contracts.RobonixSystemExecutorControlPlan",
                "/robonix.contracts.RobonixSystemExecutorControlPlan/ControlPlan",
            ),
        )
        .await?;

    // Read-only control path for clients and observability. Polling it must not
    // create an RTDL query plan of its own.
    atlas
        .declare_capability(
            &cfg.id,
            "robonix/system/executor/list_active_plans",
            atlas_pb::Transport::Grpc,
            &advertised,
            atlas_client::grpc_params(
                "capabilities/system/executor/list_active_plans.v1.toml",
                "robonix.contracts.RobonixSystemExecutorListActivePlans",
                "/robonix.contracts.RobonixSystemExecutorListActivePlans/ListActivePlans",
            ),
        )
        .await?;

    // CancelAllPlans RPC: control path for cancelling every active RTDL plan.
    atlas
        .declare_capability(
            &cfg.id,
            "robonix/system/executor/cancel_all_plans",
            atlas_pb::Transport::Grpc,
            &advertised,
            atlas_client::grpc_params(
                "capabilities/system/executor/cancel_all_plans.v1.toml",
                "robonix.contracts.RobonixSystemExecutorCancelAllPlans",
                "/robonix.contracts.RobonixSystemExecutorCancelAllPlans/CancelAll",
            ),
        )
        .await?;

    // Module health RPC: Vitals polls this for system-module health.
    atlas
        .declare_capability(
            &cfg.id,
            "robonix/system/executor/get_health",
            atlas_pb::Transport::Grpc,
            &advertised,
            atlas_client::grpc_params(
                "capabilities/system/executor/get_health.toml",
                "robonix.contracts.RobonixSystemExecutorGetHealth",
                "/robonix.contracts.RobonixSystemExecutorGetHealth/GetModuleHealth",
            ),
        )
        .await?;

    // Built-in capabilities: declared as MCP-transport capabilities so pilot's
    // catalog discovery sees them like any user MCP provider. Dispatch never
    // dials the internal endpoint; calls targeting this provider run in-process.
    let builtin_endpoint = format!("internal://{}/builtin", cfg.id);
    for spec in BUILTINS {
        let contract_id = format!("{EXECUTOR_NAMESPACE}/builtin/{}", spec.op);
        atlas
            .declare_capability_with_description(
                &cfg.id,
                &contract_id,
                atlas_pb::Transport::Mcp,
                &builtin_endpoint,
                atlas_client::mcp_params(spec.input_schema_json),
                spec.description,
            )
            .await
            .with_context(|| format!("declare builtin '{}'", contract_id))?;
    }
    info!(
        "declared executor gRPC capabilities + {} builtin capabilities at {advertised}",
        BUILTINS.len()
    );

    let verification = Arc::new(verification::VerificationPolicy::new(
        cfg.verification.overlap,
        cfg.verification.rules,
    ));
    info!(
        "loaded {} executor verification rule(s)",
        verification.len()
    );
    let provider_ids: Vec<String> = providers
        .iter()
        .map(|(id, _, _)| (*id).to_owned())
        .collect();
    let svc = ExecutorServiceImpl::new(
        atlas.clone(),
        cfg.id.clone(),
        sentinel,
        cfg.require_keystone,
        verification,
    );
    svc.runtime
        .close_admission()
        .await
        .map_err(anyhow::Error::msg)?;
    let lifecycle =
        ExecutorLifecycleDriver::new(atlas.clone(), provider_ids.clone(), svc.runtime.clone());
    let server_shutdown = lifecycle.subscribe_shutdown();
    let sentinel_shutdown = lifecycle.subscribe_shutdown();
    let server_lifecycle = lifecycle.clone();
    let mut server_task = tokio::spawn(async move {
        let executor_server = tonic::transport::Server::builder()
            .add_service(RobonixLifecycleDriverServer::new(server_lifecycle.clone()))
            .add_service(RobonixSystemExecutorExecuteServer::new(svc.clone()))
            .add_service(RobonixSystemExecutorExecuteStreamServer::new(svc.clone()))
            .add_service(RobonixSystemExecutorCancelAllPlansServer::new(svc.clone()))
            .add_service(RobonixSystemExecutorControlPlanServer::new(svc.clone()))
            .add_service(RobonixSystemExecutorListActivePlansServer::new(svc.clone()))
            .add_service(RobonixSystemExecutorGetHealthServer::new(svc))
            .serve_with_incoming_shutdown(incoming, lifecycle::wait_for_shutdown(server_shutdown));
        let sentinel_server = async move {
            let Some(sentinel_incoming) = sentinel_incoming else {
                return Ok(());
            };
            tonic::transport::Server::builder()
                .add_service(RobonixLifecycleDriverServer::new(server_lifecycle))
                .add_service(RobonixSystemSentinelListRulesServer::new(
                    SentinelServiceImpl,
                ))
                .add_service(RobonixSystemSentinelReplaceRulesServer::new(
                    SentinelServiceImpl,
                ))
                .serve_with_incoming_shutdown(
                    sentinel_incoming,
                    lifecycle::wait_for_shutdown(sentinel_shutdown),
                )
                .await
        };
        tokio::try_join!(executor_server, sentinel_server)?;
        Ok::<(), tonic::transport::Error>(())
    });
    tokio::select! {
        result = lifecycle::initialize_and_activate(&advertised) => result?,
        result = &mut server_task => {
            result.context("join Executor and Sentinel servers")?
                .context("Executor or Sentinel gRPC server failed before readiness")?;
            anyhow::bail!("Executor and Sentinel servers stopped before readiness");
        }
    }

    if let Some(path) = ready_file {
        // The launcher reads this only after rename, including for an ephemeral port.
        let pending = path.with_extension("pending");
        let file = std::fs::File::create_new(&pending).context("create Executor readiness file")?;
        serde_json::to_writer(file, &(&cfg.id, &advertised))?;
        std::fs::rename(pending, path).context("publish Executor readiness")?;
    }

    // Atlas evicts providers after ~60s without a heartbeat. Send one every
    // 20s so we stay registered for the lifetime of the process.
    {
        let mut hb = atlas.clone();
        let shutdown = lifecycle::wait_for_shutdown(lifecycle.subscribe_shutdown());
        tokio::spawn(async move {
            let mut tick = tokio::time::interval(Duration::from_secs(20));
            tick.tick().await;
            tokio::pin!(shutdown);
            loop {
                tokio::select! {
                    _ = &mut shutdown => break,
                    _ = tick.tick() => {
                        for id in &provider_ids {
                            if let Err(e) = hb.heartbeat(id).await {
                                warn!("heartbeat for '{id}' failed: {e:#}");
                            }
                        }
                    }
                }
            }
        });
    }

    info!("executor gRPC on {listen_addr}");
    if let Some(endpoint) = sentinel_advertised {
        info!("sentinel gRPC on {endpoint}");
    }
    info!("robonix-executor ready on {listen_addr}");

    let result = tokio::select! {
        result = &mut server_task => result,
        _ = lifecycle::wait_for_shutdown(lifecycle.subscribe_shutdown()) => {
            // Completed plans can leave unread responses blocked by a client's flow control.
            match tokio::time::timeout(Duration::from_secs(5), &mut server_task).await {
                Ok(result) => result,
                Err(_) => {
                    server_task.abort();
                    let _ = server_task.await;
                    anyhow::bail!("Executor and Sentinel gRPC shutdown timed out draining connections");
                }
            }
        }
    };
    result
        .context("join Executor and Sentinel servers")?
        .context("Executor or Sentinel gRPC server failed")?;

    Ok(())
}
