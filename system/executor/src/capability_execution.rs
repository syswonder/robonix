// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//! Execute one RTDL do node, including async polling and result verification.
use crate::active_plans::PlanRuntime;
use crate::dispatch::async_poll::AsyncPoll;
use crate::dispatch::{self, async_poll};
use crate::grpc_server::ExecutorServiceImpl;
use crate::pb::executor::RtdlEvent;
use crate::pb::pilot::rtdl_node_state::RtdlNodeStateEnum;
use crate::pb::pilot::{CapabilityCall, CapabilityCallResult};
use crate::pb::sentinel::dispatch_state::DispatchStateEnum;
use crate::rtdl_events::{self, NodeEventContext};
use crate::sentinel_runtime::SentinelIdentity;
use crate::verification::{self, VerificationPolicy};
use robonix_atlas::client::AtlasClient;
use robonix_scribe::{info, warn};
use std::sync::Arc;
use tokio::sync::mpsc::Sender;
use tokio::sync::oneshot;
use tokio::task::JoinHandle;
use tonic::Status;

/// Immediate call outcome and its optional background result verification.
pub(crate) struct NodeExecution {
    /// Whether the immediate outcome failed, before any background verification finishes.
    pub(crate) failed: bool,
    /// Pending background verification task, returning true if verification fails.
    pub(crate) verifier: Option<JoinHandle<bool>>,
}

impl NodeExecution {
    /// Build an outcome with no background verification still pending.
    fn finished(failed: bool) -> Self {
        Self {
            failed,
            verifier: None,
        }
    }
}

/// Wait for one verifier, treating a panicked or aborted task as failed verification.
pub(crate) async fn wait_for_verifier(verifier: JoinHandle<bool>) -> bool {
    match verifier.await {
        Ok(failed) => failed,
        Err(error) => {
            warn!("[executor/verification] overlap verifier failed to join: {error}");
            true
        }
    }
}

/// Owned inputs for one background verifier.
struct OverlapVerifier {
    /// Completed capability call whose result is being checked.
    call: CapabilityCall,
    /// Node identity and task description used for verifier input and final events.
    node: NodeEventContext,
    /// Sends the verified final node state to the plan's RPC event stream.
    tx: Sender<Result<RtdlEvent, Status>>,
    /// Atlas connection used to resolve and dispatch the verifier capability.
    atlas: AtlasClient,
    /// Executor's own provider ID used as the verifier call's consumer identity.
    provider_id: String,
    /// Shared plan state used to track verifier calls and record the final node state.
    runtime: PlanRuntime,
    /// Rules selecting the verifier and its configured arguments for this call.
    policy: Arc<VerificationPolicy>,
    /// Successful capability result retained as the basis for the verified result.
    original: CapabilityCallResult,
    /// Already retained output shared by VERIFYING and the final event.
    output_view: Option<String>,
}

fn leaf_terminal_state(success: bool) -> u32 {
    if success {
        RtdlNodeStateEnum::Succeeded as u32
    } else {
        RtdlNodeStateEnum::Failed as u32
    }
}

fn stopped(mut result: CapabilityCallResult, reason: &str) -> (CapabilityCallResult, u32) {
    result.success = false;
    result.output.clear();
    let mut message = format!("Sentinel stopped plan: {reason}");
    if !result.error.is_empty() {
        message.push('\n');
        message.push_str(&result.error);
    }
    result.error = message;
    (result, RtdlNodeStateEnum::Canceled as u32)
}

async fn prepare_call(
    executor: &mut ExecutorServiceImpl,
    call: &CapabilityCall,
    node: &NodeEventContext,
) -> Result<Option<AsyncPoll>, String> {
    let ExecutorServiceImpl {
        atlas,
        provider_id,
        runtime,
        verification,
        ..
    } = executor;
    if runtime.is_cancelled(&node.plan_id).await {
        return Err("plan canceled".into());
    }
    verification::capture_before(verification, call, node, provider_id, atlas, runtime)
        .await
        .map_err(|error| {
            format!("result verification unavailable: capability was not dispatched. {error}")
        })?;
    if runtime.is_cancelled(&node.plan_id).await {
        return Err("plan canceled".into());
    }
    if call.provider_id == *provider_id {
        return Ok(None);
    }
    dispatch::connect_channel(call, provider_id, atlas)
        .await
        .map(|channel| Some(AsyncPoll::new(channel)))
        .map_err(|error| format!("{error:#}"))
}

async fn run_prepared(
    executor: &mut ExecutorServiceImpl,
    call: &CapabilityCall,
    node: &NodeEventContext,
    tx: &Sender<Result<RtdlEvent, Status>>,
    poll: Option<&mut AsyncPoll>,
    dispatch_state: &mut DispatchStateEnum,
) -> (CapabilityCallResult, u32) {
    let ExecutorServiceImpl { atlas, runtime, .. } = executor;
    if runtime.is_cancelled(&node.plan_id).await {
        if let Some(poll) = poll
            && let Err(error) = poll.channel.close().await
        {
            warn!("undispatched channel cleanup failed: {error:#}");
        }
        return (
            dispatch::error_result(call, "plan canceled".into()),
            RtdlNodeStateEnum::Canceled as u32,
        );
    }
    if let Some(poll) = poll {
        return async_poll::run_until_terminal(call, poll, node, runtime, dispatch_state).await;
    }
    let result =
        dispatch::builtin::execute(call, runtime, atlas, &node.plan_id, Some((node, tx))).await;
    *dispatch_state = DispatchStateEnum::TerminationConfirmed;
    let state = leaf_terminal_state(result.success);
    (result, state)
}

/// Keep the provider channel through AFTER so local failure and confirmed
/// termination remain distinguishable even when a plan has been canceled.
async fn run_checked(
    executor: &mut ExecutorServiceImpl,
    call: &CapabilityCall,
    node: &NodeEventContext,
    identity: &SentinelIdentity,
    detail: &mut String,
    tx: &Sender<Result<RtdlEvent, Status>>,
) -> (CapabilityCallResult, u32) {
    let failed = |error| {
        (
            dispatch::error_result(call, error),
            RtdlNodeStateEnum::Failed as u32,
        )
    };
    let mut checks = match &executor.sentinel {
        Some(client) => match client
            .on_arrival(&node.plan_id, call, identity, detail)
            .await
        {
            Ok(checks) => checks,
            Err(error) => return failed(format!("{error:#}")),
        },
        None => None,
    };
    let runtime = executor.runtime.clone();
    let cancel = async || {
        if let Err(status) = runtime
            .cancel_plan_control(identity, &node.plan_id, 0)
            .await
        {
            warn!("Sentinel plan cancellation failed: {status}");
        }
    };
    let mut dispatch_state = DispatchStateEnum::NotDispatched;
    let mut poll = None;
    let (mut result, mut state) = match prepare_call(executor, call, node).await {
        Err(error) => failed(error),
        Ok(prepared) => {
            poll = prepared;
            let execute =
                run_prepared(executor, call, node, tx, poll.as_mut(), &mut dispatch_state);
            tokio::pin!(execute);
            if let Some(checks) = &mut checks
                && !runtime.is_cancelled(&node.plan_id).await
            {
                tokio::select! {
                    biased;
                    Err(error) = checks.on_execution(detail) => {
                        // Let the provider finish cancellation before reporting completion.
                        let (_, (result, _)) = tokio::join!(biased; cancel(), execute);
                        stopped(result, &format!("{error:#}"))
                    }
                    outcome = &mut execute => outcome,
                }
            } else {
                execute.await
            }
        }
    };
    if runtime.is_cancelled(&node.plan_id).await {
        state = RtdlNodeStateEnum::Canceled as u32;
        result.success = false;
    }
    if let (Some(checks), Some(client)) = (checks, &executor.sentinel) {
        let (stop, stopped_rx) = oneshot::channel();
        let (messages, reason) = tokio::join!(
            checks.on_complete(client, &result, state, dispatch_state, poll, stop),
            async {
                let reason = stopped_rx.await.ok()?;
                cancel().await;
                Some(reason)
            }
        );
        if let Some(messages) = messages {
            *detail = messages;
        }
        if let Some(reason) = reason {
            return stopped(result, &reason);
        }
    }
    (result, state)
}

/// Dispatch one RTDL `do` node and stream node_state events.
pub(crate) async fn execute_call(
    call: &CapabilityCall,
    bind: &str,
    node: NodeEventContext,
    tx: Sender<Result<RtdlEvent, Status>>,
    mut executor: ExecutorServiceImpl,
    identity: &SentinelIdentity,
) -> NodeExecution {
    // Log the args too (bounded) so the log shows what each call requested —
    // useful for debugging capability calls. Truncated to keep large payloads
    // (images, file content) from bloating the log.
    let args_preview: String = call.args_json.chars().take(256).collect();
    let args_ellipsis = if call.args_json.len() > 256 {
        "…"
    } else {
        ""
    };
    info!(
        "[executor] evaluating call_id={} provider='{}' contract='{}' args={}{}",
        call.call_id, call.provider_id, call.contract_id, args_preview, args_ellipsis,
    );

    // Mark the op running so get_plan_status shows the in-flight node. Live
    // async states may replace it, then this function records one final state.
    executor
        .runtime
        .record_op_state(
            &node.plan_id,
            &node.op_id,
            RtdlNodeStateEnum::Running as u32,
        )
        .await;

    let mut detail = String::new();
    let (mut result, mut state) =
        run_checked(&mut executor, call, &node, identity, &mut detail, &tx).await;
    let ExecutorServiceImpl {
        mut atlas,
        provider_id,
        runtime,
        verification,
        ..
    } = executor;

    let eligible_for_verification = result.success
        && state == RtdlNodeStateEnum::Succeeded as u32
        && !runtime.is_cancelled(&node.plan_id).await;
    let overlap = bind.is_empty()
        && eligible_for_verification
        && verification.overlap()
        && verification.rule_for(call).is_some();

    if overlap {
        runtime
            .record_op_state(
                &node.plan_id,
                &node.op_id,
                RtdlNodeStateEnum::Verifying as u32,
            )
            .await;
        let view = crate::output_view::prepare(&result).await;
        let output_view = Some(view.output.clone());
        let _ = tx
            .send(Ok(rtdl_events::node_state(
                &node,
                RtdlNodeStateEnum::Verifying as u32,
                detail,
                Some(view),
            )))
            .await;
        log_success(call, &result);

        let verifier = tokio::spawn(
            OverlapVerifier {
                call: call.clone(),
                node,
                tx,
                atlas,
                provider_id,
                runtime,
                policy: verification,
                original: result,
                output_view,
            }
            .run(),
        );
        return NodeExecution {
            failed: false,
            verifier: Some(verifier),
        };
    }

    if eligible_for_verification {
        result = verification::verify_result(
            verification.as_ref(),
            call,
            &node,
            result,
            &provider_id,
            &mut atlas,
            &runtime,
        )
        .await;
        if !result.success {
            state = RtdlNodeStateEnum::Failed as u32;
        }
    }

    if runtime.is_cancelled(&node.plan_id).await {
        state = RtdlNodeStateEnum::Canceled as u32;
    }
    if state == RtdlNodeStateEnum::Succeeded as u32 && !bind.is_empty() {
        runtime
            .context(&node.plan_id)
            .await
            .store(bind, &result.output)
            .await;
        info!(
            "[executor/rtdl] plan_id={} node={} op_id={} kind=do bind stored name='{}' output_bytes={}",
            node.plan_id,
            node.node_index,
            node.op_id,
            bind,
            result.output.len()
        );
    }
    runtime
        .record_op_state(&node.plan_id, &node.op_id, state)
        .await;
    let _ = tx
        .send(Ok(rtdl_events::node_state(
            &node,
            state,
            detail,
            Some(crate::output_view::prepare(&result).await),
        )))
        .await;
    let failed = !result.success;

    if result.success {
        log_success(call, &result);
    } else {
        warn!("[executor] '{}' failed: {}", call.contract_id, result.error);
    }

    NodeExecution::finished(failed)
}

impl OverlapVerifier {
    /// Run the verifier and publish the leaf's final state without side effects.
    async fn run(mut self) -> bool {
        let original_output = self.original.output.clone();
        let verified = verification::verify_result(
            self.policy.as_ref(),
            &self.call,
            &self.node,
            self.original,
            &self.provider_id,
            &mut self.atlas,
            &self.runtime,
        )
        .await;
        // Entering VERIFYING means capability execution already completed.
        // A later plan cancellation therefore cannot replace this leaf's
        // verifier-owned SUCCEEDED/FAILED final state.
        let state = leaf_terminal_state(verified.success);
        self.runtime
            .record_op_state(&self.node.plan_id, &self.node.op_id, state)
            .await;
        let mut view = verified.clone();
        if let Some(output) = self
            .output_view
            .filter(|_| verified.output == original_output)
        {
            view.output = output;
        } else {
            view = crate::output_view::prepare(&verified).await;
        }
        let _ = self
            .tx
            .send(Ok(rtdl_events::node_state_from_result(
                &self.node, view, state,
            )))
            .await;
        if !verified.success {
            warn!(
                "[executor] '{}' verification finalized call_id={} as failed: {}",
                self.call.contract_id, self.call.call_id, verified.error
            );
        }
        !verified.success
    }
}

/// Log one successful capability output with a bounded payload preview.
fn log_success(call: &CapabilityCall, result: &CapabilityCallResult) {
    let preview: String = result.output.chars().take(512).collect();
    let ellipsis = if result.output.len() > 512 { "..." } else { "" };
    info!(
        "[executor] '{}' ok: {}{}",
        call.contract_id, preview, ellipsis
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::VerificationRule;
    use robonix_atlas::service::{AtlasRegistry, serve_atlas};
    use std::net::SocketAddr;
    use std::time::Duration;
    const RTDL_DO: u32 = 2;

    /// Construct a target call with stable provider and contract identity.
    fn call(id: &str) -> CapabilityCall {
        CapabilityCall {
            call_id: id.to_string(),
            provider_id: "provider".to_string(),
            contract_id: "robonix/test/cap".to_string(),
            args_json: "{}".to_string(),
        }
    }

    fn reserve_address() -> SocketAddr {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("reserve port");
        listener.local_addr().expect("reserved address")
    }

    /// Preserve verifier outcomes and fail closed if its background task cannot finish.
    #[tokio::test]
    async fn overlap_verifier_reports_outcome_and_join_failure() {
        assert!(!wait_for_verifier(tokio::spawn(async { false })).await);
        assert!(wait_for_verifier(tokio::spawn(async { true })).await);
        assert!(wait_for_verifier(tokio::spawn(async { panic!("test verifier panic") })).await);
        let verifier = tokio::spawn(std::future::pending::<bool>());
        verifier.abort();
        assert!(wait_for_verifier(verifier).await);
    }

    /// Global overlap=false retains one synchronous verified terminal event.
    #[tokio::test]
    async fn synchronous_verification_never_emits_verifying() {
        let atlas_addr = reserve_address();
        let atlas_server =
            tokio::spawn(serve_atlas(Arc::new(AtlasRegistry::default()), atlas_addr));
        let atlas = AtlasClient::connect_with_retry(
            format!("http://{atlas_addr}"),
            50,
            Duration::from_millis(10),
        )
        .await
        .expect("connect test Atlas");
        let contract_id = "robonix/system/executor/builtin/get_all_plans";
        let call = CapabilityCall {
            call_id: "p:1".into(),
            provider_id: "executor".into(),
            contract_id: contract_id.into(),
            args_json: "{}".into(),
        };
        let (tx, mut rx) = tokio::sync::mpsc::channel(2);
        let executor = ExecutorServiceImpl::new(
            atlas,
            "executor".into(),
            None,
            false,
            Arc::new(VerificationPolicy::new(
                false,
                vec![VerificationRule {
                    target_contract_id: contract_id.into(),
                    target_provider_id: None,
                    verifier_provider_id: "missing_verifier".into(),
                    verifier_args: serde_json::json!({}),
                }],
            )),
        );
        executor
            .runtime
            .register_plan("p", Default::default())
            .await
            .unwrap();
        let execution = execute_call(
            &call,
            "",
            NodeEventContext {
                plan_id: "p".into(),
                node_index: 1,
                node_kind: RTDL_DO,
                op_id: "op_1".into(),
                description: "verify synchronously".into(),
            },
            tx,
            executor,
            &SentinelIdentity::default(),
        )
        .await;

        assert!(execution.failed);
        assert!(execution.verifier.is_none());
        let terminal = rx.recv().await.unwrap().unwrap().node_state.unwrap();
        assert_eq!(terminal.state, RtdlNodeStateEnum::Failed as u32);
        assert!(!terminal.leaf_result.unwrap().output.is_empty());
        assert!(rx.try_recv().is_err());
        atlas_server.abort();
    }

    /// A background verifier emits only its own node's final failure.
    #[tokio::test]
    async fn overlap_verifier_failure_finalizes_only_its_node() {
        let atlas_addr = reserve_address();
        let atlas_server =
            tokio::spawn(serve_atlas(Arc::new(AtlasRegistry::default()), atlas_addr));
        let atlas = AtlasClient::connect_with_retry(
            format!("http://{atlas_addr}"),
            50,
            Duration::from_millis(10),
        )
        .await
        .expect("connect test Atlas");
        let runtime = PlanRuntime::default();
        runtime
            .register_plan("p", Default::default())
            .await
            .unwrap();
        let (tx, mut rx) = tokio::sync::mpsc::channel(1);
        let target_call = call("p:1");
        let verifier = OverlapVerifier {
            // Pilot gets the already-saved reference; the verifier saw the original.
            output_view: Some("saved-reference".into()),
            call: target_call.clone(),
            node: NodeEventContext {
                plan_id: "p".into(),
                node_index: 1,
                node_kind: RTDL_DO,
                op_id: "op_1".into(),
                description: "verify this node only".into(),
            },
            tx,
            atlas,
            provider_id: "executor".into(),
            runtime,
            policy: Arc::new(VerificationPolicy::new(
                true,
                vec![VerificationRule {
                    target_contract_id: target_call.contract_id.clone(),
                    target_provider_id: None,
                    verifier_provider_id: "missing_verifier".into(),
                    verifier_args: serde_json::json!({}),
                }],
            )),
            original: CapabilityCallResult {
                call_id: target_call.call_id,
                provider_id: target_call.provider_id,
                contract_id: target_call.contract_id,
                success: true,
                output: "done".into(),
                error: String::new(),
            },
        };

        assert!(verifier.run().await);
        let event = rx.recv().await.unwrap().unwrap();
        let final_state = event.node_state.unwrap();
        assert_eq!(final_state.node_index, 1);
        assert_eq!(final_state.state, RtdlNodeStateEnum::Failed as u32);
        let leaf = final_state.leaf_result.unwrap();
        assert!(!leaf.success);
        assert_eq!(leaf.output, "saved-reference");
        assert!(rx.try_recv().is_err());
        atlas_server.abort();
    }

    /// Cancellation does not overwrite a leaf that already entered VERIFYING.
    #[tokio::test]
    async fn canceled_plan_keeps_verifying_leaf_success() {
        let atlas_addr = reserve_address();
        let atlas_server =
            tokio::spawn(serve_atlas(Arc::new(AtlasRegistry::default()), atlas_addr));
        let atlas = AtlasClient::connect_with_retry(
            format!("http://{atlas_addr}"),
            50,
            Duration::from_millis(10),
        )
        .await
        .expect("connect test Atlas");
        let runtime = PlanRuntime::default();
        runtime
            .register_plan("p", Default::default())
            .await
            .unwrap();
        runtime
            .cancel_plan_control(&Default::default(), "p", 0)
            .await
            .unwrap();
        assert!(runtime.is_cancelled("p").await);
        let (tx, mut rx) = tokio::sync::mpsc::channel(1);
        let target_call = call("p:1");
        let verifier = OverlapVerifier {
            output_view: None,
            call: target_call.clone(),
            node: NodeEventContext {
                plan_id: "p".into(),
                node_index: 1,
                node_kind: RTDL_DO,
                op_id: "op_1".into(),
                description: "already completed capability".into(),
            },
            tx,
            atlas,
            provider_id: "executor".into(),
            runtime,
            policy: Arc::new(VerificationPolicy::new(true, Vec::new())),
            original: CapabilityCallResult {
                call_id: target_call.call_id,
                provider_id: target_call.provider_id,
                contract_id: target_call.contract_id,
                success: true,
                output: "done".into(),
                error: String::new(),
            },
        };

        assert!(!verifier.run().await);
        let final_state = rx.recv().await.unwrap().unwrap().node_state.unwrap();
        assert_eq!(final_state.state, RtdlNodeStateEnum::Succeeded as u32);
        assert!(final_state.leaf_result.unwrap().success);
        atlas_server.abort();
    }

    /// A canceled command reports cancellation even when its process exits unsuccessfully.
    #[test]
    fn canceled_leaf_is_not_reported_as_failed_provider_work() {
        let failed = dispatch::error_result(&call("c"), "channel cleanup failed".into());
        let (result, state) = stopped(failed, "stop test");
        assert_eq!(state, RtdlNodeStateEnum::Canceled as u32);
        assert!(!result.success);
        assert!(result.error.contains("stop test"));
        assert!(result.error.contains("channel cleanup failed"));
    }
}
