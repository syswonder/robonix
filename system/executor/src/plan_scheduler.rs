// SPDX-License-Identifier: MulanPSL-2.0
//! Schedule RTDL sequence/parallel nodes and drain calls and verifiers before cleanup.
use crate::capability_execution;
use crate::grpc_server::ExecutorServiceImpl;
use crate::pb::executor::{ExecuteStreamInput, RtdlEvent};
use crate::pb::pilot::rtdl_node_state::RtdlNodeStateEnum as State;
use crate::plan_input::{EXECUTE_STREAM_NODE, PlanInput};
use crate::rtdl_events;
use crate::sentinel_runtime::SentinelIdentity;
use robonix_scribe::info;
use tokio::sync::mpsc;
use tokio::task::JoinSet;
use tokio_stream::wrappers::ReceiverStream;
use tokio_stream::{Stream, StreamExt};
use tonic::Status;

/// Scheduling progress for one node, separating immediate and verified outcomes.
#[derive(Default)]
struct Execution {
    /// Whether the node has been started or marked canceled before execution.
    started: bool,
    /// Outcome used to release sequence siblings: `None` is pending, `Some(true)` is failure.
    immediate: Option<bool>,
    /// Outcome including background verification: `None` is pending, `Some(true)` is failure.
    final_failed: Option<bool>,
    /// Whether an operator has emitted VERIFYING while awaiting descendant verification.
    verifying: bool,
    /// Whether the scheduler skipped this node due to cancellation or a failed sibling.
    canceled: bool,
    /// Branch or loop body enabled by this control node, if any.
    active_child: Option<usize>,
    /// Number of times this control node has enabled a child.
    iterations: u32,
}

enum Completion {
    Call(usize, capability_execution::NodeExecution),
    Verified(usize, bool),
}

/// Own one plan's scheduling state and tasks until all work has been drained.
pub(crate) struct PlanScheduler {
    /// Validated plan input and the closure state of its operators.
    input: PlanInput,
    /// Scheduling progress indexed by the corresponding node's arena position.
    execution: Vec<Execution>,
    /// Services and active-plan state shared by both execution RPCs.
    executor: ExecutorServiceImpl,
    /// Keystone identity resolved before this plan was admitted.
    identity: SentinelIdentity,
    /// Sends execution events or a terminal error to the requesting RPC stream.
    tx: mpsc::Sender<Result<RtdlEvent, Status>>,
    /// In-flight capability calls and verification waits drained before plan cleanup.
    tasks: JoinSet<Completion>,
    /// Whether this scheduler has begun cancellation and sealed further input.
    cancelled: bool,
    /// Input, transport, or task error retained for reporting after cleanup.
    error: Option<Status>,
}

impl PlanScheduler {
    /// Reserve active state before returning headers and own all work until cleanup finishes.
    pub(crate) async fn start(
        executor: ExecutorServiceImpl,
        identity: SentinelIdentity,
        input: PlanInput,
        stream: impl Stream<Item = Result<ExecuteStreamInput, Status>> + Unpin + Send + 'static,
    ) -> Result<ReceiverStream<Result<RtdlEvent, Status>>, Status> {
        executor
            .runtime
            .register_plan(&input.plan().plan_id, identity.clone())
            .await
            .map_err(Status::invalid_argument)?;
        let (tx, rx) = mpsc::channel(1024);
        let scheduler = Self {
            execution: (0..input.plan().nodes.len())
                .map(|_| Execution::default())
                .collect(),
            input,
            executor,
            identity,
            tx,
            tasks: JoinSet::new(),
            cancelled: false,
            error: None,
        };
        tokio::spawn(scheduler.run(stream));
        Ok(ReceiverStream::new(rx))
    }

    /// Seal input on cancellation or transport loss and retain ownership until all work drains.
    async fn cancel(&mut self) {
        if self.cancelled {
            return;
        }
        self.cancelled = true;
        self.input.seal();
        self.executor
            .runtime
            .cancel_plan_control(&self.identity, &self.input.plan().plan_id, 0)
            .await
            .expect("a plan may always cancel itself");
    }

    /// Return whether the parent permits execution and whether an earlier sequence child failed.
    fn permitted(&self, index: usize) -> (bool, bool) {
        let Some(parent) = self.input.parent(index) else {
            return (true, false);
        };
        let p = &self.execution[parent];
        let parent_node = &self.input.plan().nodes[parent];
        if !p.started || matches!(parent_node.node_kind, 3..=5) && p.active_child != Some(index) {
            return (false, false);
        }
        if p.canceled || self.cancelled {
            return (false, true);
        }
        if parent_node.node_kind != 0 {
            return (true, false);
        }
        for sibling in &parent_node.children {
            if *sibling as usize == index {
                break;
            }
            match self.execution[*sibling as usize].immediate {
                Some(true) => return (false, true),
                None => return (false, false),
                Some(false) => {}
            }
        }
        (true, false)
    }

    /// Select the next child only after the current one and its verification have finished.
    async fn advance_control(&mut self, index: usize) -> bool {
        let active_child = self.execution[index].active_child;
        let child_failed = match active_child {
            Some(child) => match self.execution[child].final_failed {
                Some(failed) => failed,
                None => return false,
            },
            None => false,
        };
        let node = &self.input.plan().nodes[index];
        let ctx = rtdl_events::node_event_context(self.input.plan(), index);
        let iterations = self.execution[index].iterations;
        let (kind, limit) = match node.node_kind {
            3 => ("if", 1),
            4 => ("repeat", node.repeat_count),
            _ => ("while", node.max_iterations),
        };
        if let Some(child) = active_child {
            info!(
                "[executor/rtdl] plan_id={} node={} op_id={} {kind} iteration={iterations} child={child} complete failed={child_failed}",
                ctx.plan_id, index, ctx.op_id
            );
        } else {
            info!(
                "[executor/rtdl] plan_id={} node={} op_id={} {kind} start limit={limit}",
                ctx.plan_id, index, ctx.op_id
            );
        }

        let selection = if self.cancelled || child_failed || node.node_kind == 3 && iterations > 0 {
            Ok(None)
        } else if node.node_kind == 4 {
            Ok((iterations < limit).then_some(0))
        } else {
            let condition =
                serde_json::from_str(&node.condition_json).expect("validated condition");
            let vars = self
                .executor
                .runtime
                .context(&ctx.plan_id)
                .await
                .snapshot()
                .await;
            crate::expression::eval_condi(&condition, &vars)
                .map_err(|error| format!("condition evaluation: {error}"))
                .and_then(|value| {
                    let selected = if value {
                        Some(0)
                    } else if node.node_kind == 3 && node.children.len() == 2 {
                        Some(1)
                    } else {
                        None
                    };
                    info!(
                        "[executor/rtdl] plan_id={} node={} op_id={} {kind} condition={value} completed_iterations={iterations} selected={selected:?}",
                        ctx.plan_id, index, ctx.op_id
                    );
                    if value && iterations >= limit {
                        Err("while condition remains true at max_iterations".into())
                    } else {
                        Ok(selected)
                    }
                })
        };

        match selection {
            Ok(Some(selected)) => {
                let child = node.children[selected] as usize;
                if active_child.is_some() {
                    // The previous visit has drained all tasks in the body. Keep its bindings.
                    let mut pending = vec![child];
                    while let Some(descendant) = pending.pop() {
                        self.execution[descendant] = Execution::default();
                        pending.extend(
                            self.input.plan().nodes[descendant]
                                .children
                                .iter()
                                .map(|&child| child as usize),
                        );
                    }
                }
                self.execution[index].active_child = Some(child);
                self.execution[index].iterations += 1;
                info!(
                    "[executor/rtdl] plan_id={} node={} op_id={} {kind} iteration={} limit={limit} child={child} start",
                    ctx.plan_id,
                    index,
                    ctx.op_id,
                    iterations + 1
                );
            }
            Ok(None) => {
                self.execution[index].immediate = Some(child_failed || self.cancelled);
                self.finish_operator(index, &ctx, child_failed).await;
            }
            Err(detail) => {
                self.execution[index].immediate = Some(true);
                self.execution[index].final_failed = Some(true);
                rtdl_events::send_node_failure(&self.tx, &ctx, detail, &self.executor.runtime)
                    .await;
            }
        }
        true
    }

    async fn finish_operator(
        &mut self,
        index: usize,
        ctx: &rtdl_events::NodeEventContext,
        failed: bool,
    ) {
        let canceled = self.cancelled || self.execution[index].canceled;
        self.execution[index].final_failed = Some(failed || canceled);
        rtdl_events::send_operator_final(&self.tx, ctx, failed, canceled, &self.executor.runtime)
            .await;
        if self.executor.runtime.is_cancelled(&ctx.plan_id).await {
            self.cancel().await;
        }
    }

    /// Advance runnable nodes and closed operators; report transitions that may unlock more work.
    async fn schedule(&mut self) -> bool {
        let mut progressed = false;
        for position in 0..self.input.order().len() {
            let index = self.input.order()[position];
            if self.execution[index].started {
                continue;
            }
            if matches!(self.input.plan().nodes[index].node_kind, 3..=5)
                && !self.input.is_closed(index)
            {
                continue;
            }
            let (ready, blocked) = self.permitted(index);
            if !ready && !blocked {
                continue;
            }
            progressed = true;
            let ctx = rtdl_events::node_event_context(self.input.plan(), index);
            if self.cancelled || blocked {
                let leaf = ctx.node_kind == 2;
                let controlled = matches!(ctx.node_kind, 3..=5);
                self.execution[index] = Execution {
                    started: true,
                    immediate: (leaf || controlled).then_some(true),
                    final_failed: (leaf || controlled).then_some(true),
                    canceled: true,
                    ..Execution::default()
                };
                if !leaf && !controlled {
                    continue;
                }
                self.executor
                    .runtime
                    .record_op_state(&ctx.plan_id, &ctx.op_id, State::Canceled as u32)
                    .await;
                let _ = self
                    .tx
                    .send(Ok(rtdl_events::node_state(
                        &ctx,
                        State::Canceled as u32,
                        "canceled before execution".into(),
                        None,
                    )))
                    .await;
                continue;
            }
            self.execution[index].started = true;
            let node = &self.input.plan().nodes[index];
            if let Some(call) = node.call.clone() {
                let bind = node.bind.clone();
                let executor = self.executor.clone();
                let identity = self.identity.clone();
                let tx = self.tx.clone();
                self.tasks.spawn(async move {
                    // Cancellation can race with task spawning. Check again before dispatch.
                    if executor.runtime.is_cancelled(&ctx.plan_id).await {
                        executor
                            .runtime
                            .record_op_state(&ctx.plan_id, &ctx.op_id, State::Canceled as u32)
                            .await;
                        let _ = tx
                            .send(Ok(rtdl_events::node_state(
                                &ctx,
                                State::Canceled as u32,
                                "canceled before execution".into(),
                                None,
                            )))
                            .await;
                        return Completion::Call(
                            index,
                            capability_execution::NodeExecution {
                                failed: true,
                                verifier: None,
                            },
                        );
                    }
                    let mut call = call;
                    let args: serde_json::Value =
                        serde_json::from_str(&call.args_json).expect("validated args");
                    let vars = executor
                        .runtime
                        .context(&ctx.plan_id)
                        .await
                        .snapshot()
                        .await;
                    match crate::expression::eval_value(&args, &vars) {
                        Ok(value) => call.args_json = value.to_string(),
                        Err(error) => {
                            rtdl_events::send_node_failure(
                                &tx,
                                &ctx,
                                format!("argument evaluation: {error}"),
                                &executor.runtime,
                            )
                            .await;
                            return Completion::Call(
                                index,
                                capability_execution::NodeExecution {
                                    failed: true,
                                    verifier: None,
                                },
                            );
                        }
                    }
                    inject_memory_user_id(&mut call, &identity);
                    let result = capability_execution::execute_call(
                        &call, &bind, ctx, tx, executor, &identity,
                    )
                    .await;
                    Completion::Call(index, result)
                });
            } else {
                rtdl_events::send_operator_state(
                    &self.tx,
                    &ctx,
                    State::Running as u32,
                    "running",
                    &self.executor.runtime,
                )
                .await;
            }
        }
        for position in (0..self.input.order().len()).rev() {
            let index = self.input.order()[position];
            let node = &self.input.plan().nodes[index];
            if node.node_kind == 2
                || !self.execution[index].started
                || self.execution[index].final_failed.is_some()
                || !self.input.is_closed(index)
            {
                continue;
            }
            if matches!(node.node_kind, 3..=5) {
                progressed |= self.advance_control(index).await;
                continue;
            }
            let children = &node.children;
            if children
                .iter()
                .all(|c| self.execution[*c as usize].immediate.is_some())
            {
                let failed = self.cancelled
                    || self.execution[index].canceled
                    || children
                        .iter()
                        .any(|c| self.execution[*c as usize].immediate == Some(true));
                progressed |= self.execution[index].immediate != Some(failed);
                self.execution[index].immediate = Some(failed);
            }
            let ctx = rtdl_events::node_event_context(self.input.plan(), index);
            if children
                .iter()
                .all(|c| self.execution[*c as usize].final_failed.is_some())
            {
                let failed = children
                    .iter()
                    .any(|c| self.execution[*c as usize].final_failed == Some(true));
                progressed = true;
                self.finish_operator(index, &ctx, failed).await;
            } else if self.execution[index].immediate.is_some() && !self.execution[index].verifying
            {
                self.execution[index].verifying = true;
                progressed = true;
                rtdl_events::send_operator_state(
                    &self.tx,
                    &ctx,
                    State::Verifying as u32,
                    "waiting for descendant verification",
                    &self.executor.runtime,
                )
                .await;
            }
        }
        progressed
    }

    /// Consume input and task results concurrently, cleaning up on EOF, cancellation, and errors.
    async fn run(
        mut self,
        mut stream: impl Stream<Item = Result<ExecuteStreamInput, Status>> + Unpin,
    ) {
        let started_at = std::time::Instant::now();
        info!(
            "[executor/rtdl] plan_id={} session_id={} round={} plan start",
            self.input.plan().plan_id,
            self.input.plan().session_id,
            self.input.plan().round
        );
        self.executor
            .runtime
            .record_plan_ops(self.input.plan())
            .await;
        let _ = self
            .tx
            .send(Ok(rtdl_events::plan_started(
                self.input.plan().plan_id.clone(),
            )))
            .await;
        let mut input_eof = false;
        // Poll external cancellation while idle; locally runnable work never waits for this tick.
        let mut tick = tokio::time::interval(std::time::Duration::from_millis(10));
        loop {
            if self
                .executor
                .runtime
                .is_cancelled(&self.input.plan().plan_id)
                .await
            {
                self.cancel().await;
            }
            let progressed = self.schedule().await;
            if !self.cancelled
                && self
                    .executor
                    .runtime
                    .is_cancelled(&self.input.plan().plan_id)
                    .await
            {
                self.cancel().await;
                continue;
            }
            if self.input.ended()
                && self.tasks.is_empty()
                && self
                    .execution
                    .get(self.input.plan().root_index as usize)
                    .is_none_or(|root| root.final_failed.is_some())
            {
                break;
            }
            if progressed {
                continue;
            }
            tokio::select! {
                biased;
                _ = self.tx.closed(), if !self.cancelled => { self.cancel().await; }
                result = self.tasks.join_next(), if !self.tasks.is_empty() => {
                    match result {
                        Some(Ok(Completion::Call(index, outcome))) => {
                            self.execution[index].immediate = Some(outcome.failed);
                            if let Some(verifier) = outcome.verifier {
                                self.tasks.spawn(async move { Completion::Verified(index, capability_execution::wait_for_verifier(verifier).await) });
                            } else {
                                self.execution[index].final_failed = Some(outcome.failed);
                            }
                        }
                        Some(Ok(Completion::Verified(index, failed))) => { self.execution[index].final_failed = Some(failed || self.execution[index].immediate == Some(true)); }
                        Some(Err(error)) => {
                            self.error = Some(Status::internal(format!("execution task failed: {error}")));
                            self.cancel().await;
                            // A panicking task has no index; mark unresolved leaves after draining survivors.
                        }
                        None => {},
                    }
                }
                incoming = stream.next(), if !input_eof && !self.cancelled => {
                    match incoming {
                        Some(Ok(msg)) => {
                            let is_node = msg.message_kind == EXECUTE_STREAM_NODE;
                            match self.input.accept(msg) {
                                Ok(()) => {
                                    if is_node {
                                        let node = self.input.plan().nodes.last().expect("accepted NODE");
                                        if self.executor.runtime.record_stream_node(&self.input.plan().plan_id, node).await {
                                            self.execution.push(Execution::default());
                                        } else {
                                            self.input.discard_last_node();
                                            self.cancel().await;
                                        }
                                    }
                                }
                                Err(error) => { self.error = Some(Status::invalid_argument(error)); self.cancel().await; }
                            }
                        }
                        None => {
                            input_eof = true;
                            if !self.input.ended() { self.error = Some(Status::invalid_argument("EOF before END")); self.cancel().await; }
                        }
                        Some(Err(error)) => { self.error = Some(error); self.cancel().await; }
                    }
                }
                _ = tick.tick() => {},
            }
            if self.error.is_some() && self.tasks.is_empty() {
                for e in &mut self.execution {
                    e.immediate.get_or_insert(true);
                    e.final_failed.get_or_insert(true);
                }
            }
        }
        self.cancelled |= self
            .executor
            .runtime
            .complete_plan(&self.input.plan().plan_id)
            .await;
        let failed = self.cancelled
            || self
                .execution
                .get(self.input.plan().root_index as usize)
                .is_some_and(|e| e.final_failed == Some(true));
        info!(
            "[executor/rtdl] plan_id={} plan end state={} nodes={} calls={} duration_ms={}",
            self.input.plan().plan_id,
            if self.cancelled {
                "Canceled"
            } else if failed || self.error.is_some() {
                "Failed"
            } else {
                "Succeeded"
            },
            self.input.plan().nodes.len(),
            self.input
                .plan()
                .nodes
                .iter()
                .filter(|node| node.call.is_some())
                .count(),
            started_at.elapsed().as_millis()
        );
        if let Some(error) = self.error {
            let _ = self.tx.send(Err(error)).await;
        } else {
            let _ = self
                .tx
                .send(Ok(rtdl_events::plan_complete(
                    self.input.plan().plan_id.clone(),
                    failed,
                )))
                .await;
        }
    }
}

/// Scope memory service calls to the verified Keystone user identity.
/// When Keystone is active, overwrites any caller-provided `user_id` with the
/// verified account ID; when anonymous, strips any forged `user_id`.
fn inject_memory_user_id(
    call: &mut crate::pb::pilot::CapabilityCall,
    identity: &crate::sentinel_runtime::SentinelIdentity,
) {
    if !matches!(
        call.contract_id.as_str(),
        "robonix/service/memory/remember" | "robonix/service/memory/hybrid_search"
    ) {
        return;
    }
    let Ok(mut outer) = serde_json::from_str::<serde_json::Value>(&call.args_json) else {
        return;
    };
    let Some(obj) = outer.as_object_mut() else {
        return;
    };
    let verified_user = identity
        .known
        .then_some(identity.user_id.trim())
        .filter(|uid| !uid.is_empty());

    let apply_user = |target: &mut serde_json::Map<String, serde_json::Value>| match verified_user {
        Some(uid) => {
            target.insert(
                "user_id".to_string(),
                serde_json::Value::String(uid.to_string()),
            );
        }
        None => {
            target.remove("user_id");
        }
    };

    if let Some(raw_data) = obj.get("data").and_then(|v| v.as_str()) {
        if let Ok(mut inner) = serde_json::from_str::<serde_json::Value>(raw_data)
            && let Some(inner_obj) = inner.as_object_mut()
        {
            apply_user(inner_obj);
            obj.insert(
                "data".to_string(),
                serde_json::Value::String(inner.to_string()),
            );
            call.args_json = outer.to_string();
        }
    } else {
        apply_user(obj);
        call.args_json = outer.to_string();
    }
}

#[cfg(test)]
mod scheduling_tests {
    use super::*;
    use crate::config::VerificationRule;
    use crate::grpc_server::ExecutorServiceImpl;
    use crate::pb::contracts::robonix_system_executor_execute_client::RobonixSystemExecutorExecuteClient;
    use crate::pb::contracts::robonix_system_executor_execute_server::RobonixSystemExecutorExecute;
    use crate::pb::contracts::robonix_system_executor_execute_server::RobonixSystemExecutorExecuteServer;
    use crate::pb::contracts::robonix_system_executor_execute_stream_client::RobonixSystemExecutorExecuteStreamClient;
    use crate::pb::contracts::robonix_system_executor_execute_stream_server::RobonixSystemExecutorExecuteStreamServer;
    use crate::pb::pilot::Plan;
    use crate::pb::pilot::rtdl_node_state::RtdlNodeStateEnum;
    use crate::pb::pilot::{CapabilityCall, RtdlNode};
    use crate::plan_input::{EXECUTE_STREAM_CLOSE, EXECUTE_STREAM_END, EXECUTE_STREAM_START};
    use crate::verification::VerificationPolicy;
    use robonix_atlas::{
        client::AtlasClient,
        service::{AtlasRegistry, serve_atlas},
    };
    use std::net::SocketAddr;
    use std::sync::Arc;
    use std::time::Duration;
    use tonic::Request;
    const RTDL_SEQUENCE: u32 = 0;
    const RTDL_DO: u32 = 2;

    fn reserve_address() -> SocketAddr {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("reserve port");
        listener.local_addr().expect("reserved address")
    }

    #[tokio::test]
    async fn execution_and_control_check_keystone_before_accepting_requests() {
        use crate::pb::contracts::robonix_system_executor_cancel_all_plans_server::RobonixSystemExecutorCancelAllPlans;
        use crate::pb::contracts::robonix_system_executor_control_plan_server::RobonixSystemExecutorControlPlan;
        use crate::pb::executor::{CancelAllRequest, ControlPlanRequest};

        let addr = reserve_address();
        let atlas_server = tokio::spawn(serve_atlas(Arc::new(AtlasRegistry::default()), addr));
        let atlas =
            AtlasClient::connect_with_retry(addr.to_string(), 50, Duration::from_millis(10))
                .await
                .unwrap();
        // Atlas has no Keystone provider. Any supplied token must therefore fail lookup.
        for (required, token, expected) in [
            (true, "", tonic::Code::Unauthenticated),
            (true, "test-token", tonic::Code::Unavailable),
            (false, "test-token", tonic::Code::Unavailable),
        ] {
            let svc = ExecutorServiceImpl::new(
                atlas.clone(),
                "executor".into(),
                None,
                required,
                Arc::new(VerificationPolicy::new(false, vec![])),
            );
            let plan = Plan {
                plan_id: "protected".into(),
                auth_session_token: token.into(),
                nodes: vec![RtdlNode {
                    op_id: "root".into(),
                    description: "sequence".into(),
                    ..Default::default()
                }],
                ..Default::default()
            };
            let error = svc.execute(Request::new(plan)).await.unwrap_err();
            assert_eq!(error.code(), expected, "execute");
            let control = ControlPlanRequest {
                session_token: token.into(),
                action: "cancel_all".into(),
                ..Default::default()
            };
            let error = svc.control_plan(Request::new(control)).await.unwrap_err();
            assert_eq!(error.code(), expected, "control_plan");
            let cancel = CancelAllRequest {
                session_token: token.into(),
            };
            let error = svc.cancel_all(Request::new(cancel)).await.unwrap_err();
            assert_eq!(error.code(), expected, "cancel_all_plans");

            let incoming =
                tonic::transport::server::TcpIncoming::bind("127.0.0.1:0".parse().unwrap())
                    .unwrap();
            let url = format!("http://{}", incoming.local_addr().unwrap());
            let server = tokio::spawn(
                tonic::transport::Server::builder()
                    .add_service(RobonixSystemExecutorExecuteStreamServer::new(svc))
                    .serve_with_incoming(incoming),
            );
            let mut client = RobonixSystemExecutorExecuteStreamClient::connect(url)
                .await
                .unwrap();
            let start = ExecuteStreamInput {
                message_kind: EXECUTE_STREAM_START,
                plan_id: "stream".into(),
                auth_session_token: token.into(),
                ..Default::default()
            };
            let error = client
                .execute_stream(tokio_stream::iter([start]))
                .await
                .unwrap_err();
            assert_eq!(error.code(), expected, "execute_stream");
            server.abort();
        }
        atlas_server.abort();
    }

    /// Reject the expired session through Keystone's profile RPC.
    struct TestProfiles;

    #[tonic::async_trait]
    impl crate::pb::contracts::robonix_system_keystone_get_profile_server::RobonixSystemKeystoneGetProfile for TestProfiles {
        async fn get_profile(
            &self,
            request: Request<crate::pb::keystone::GetProfileRequest>,
        ) -> Result<tonic::Response<crate::pb::keystone::GetProfileResponse>, Status> {
            assert_eq!(request.into_inner().session_token, "test-expired");
            Err(Status::unauthenticated("invalid session"))
        }
    }

    #[tokio::test]
    async fn keystone_controls_executor_admission() {
        use crate::pb::contracts::robonix_system_keystone_get_profile_server::RobonixSystemKeystoneGetProfileServer;
        use robonix_atlas::contract_registry::ContractRegistry;

        let addr = reserve_address();
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../capabilities");
        let registry = Arc::new(AtlasRegistry::with_contracts(
            ContractRegistry::load_from_capabilities_dir(&root).unwrap(),
        ));
        let atlas_server = tokio::spawn(serve_atlas(registry.clone(), addr));
        let mut atlas =
            AtlasClient::connect_with_retry(addr.to_string(), 50, Duration::from_millis(10))
                .await
                .unwrap();
        let incoming =
            tonic::transport::server::TcpIncoming::bind("127.0.0.1:0".parse().unwrap()).unwrap();
        let profile_addr = incoming.local_addr().unwrap().to_string();
        let keystone = tokio::spawn(
            tonic::transport::Server::builder()
                .add_service(RobonixSystemKeystoneGetProfileServer::new(TestProfiles))
                .serve_with_incoming(incoming),
        );
        let provider_id =
            std::env::var("ROBONIX_KEYSTONE_PROVIDER_ID").unwrap_or_else(|_| "keystone".into());
        atlas
            .register_service(&provider_id, "robonix/system/keystone", "")
            .await
            .unwrap();
        atlas
            .declare_capability(
                &provider_id,
                "robonix/system/keystone/get_profile",
                robonix_atlas::pb::Transport::Grpc,
                &profile_addr,
                robonix_atlas::client::grpc_params(
                    "capabilities/system/keystone/get_profile.v1.toml",
                    "robonix.contracts.RobonixSystemKeystoneGetProfile",
                    "/robonix.contracts.RobonixSystemKeystoneGetProfile/GetProfile",
                ),
            )
            .await
            .unwrap();

        let executor = ExecutorServiceImpl::new(
            atlas,
            "executor".into(),
            None,
            true,
            Arc::new(VerificationPolicy::new(false, vec![])),
        );
        let plan = Plan {
            plan_id: "admission".into(),
            auth_session_token: "test-expired".into(),
            nodes: vec![RtdlNode {
                op_id: "root".into(),
                description: "sequence".into(),
                ..Default::default()
            }],
            ..Default::default()
        };
        let status = executor.execute(Request::new(plan)).await.unwrap_err();
        assert_eq!(status.code(), tonic::Code::Unauthenticated, "{status}");
        let inspect: serde_json::Value =
            serde_json::from_str(&registry.inspect_json().await.unwrap()).unwrap();
        assert!(inspect["channels"].as_object().unwrap().is_empty());
        keystone.abort();
        atlas_server.abort();
    }

    #[tokio::test]
    async fn sentinel_denial_stops_dispatch_after_argument_evaluation() {
        let addr = reserve_address();
        let server = tokio::spawn(serve_atlas(Arc::new(AtlasRegistry::default()), addr));
        let atlas =
            AtlasClient::connect_with_retry(addr.to_string(), 50, Duration::from_millis(10))
                .await
                .unwrap();
        let executor = ExecutorServiceImpl::new(
            atlas,
            "executor".into(),
            Some(crate::sentinel_runtime::test_client()),
            false,
            Arc::new(VerificationPolicy::new(false, vec![])),
        );
        executor
            .runtime
            .register_plan("protected", Default::default())
            .await
            .unwrap();

        let node = |op: &str, bind: &str, args: &str| RtdlNode {
            node_kind: RTDL_DO,
            op_id: op.into(),
            description: op.into(),
            bind: bind.into(),
            call: Some(CapabilityCall {
                call_id: op.into(),
                provider_id: "executor".into(),
                contract_id: format!("robonix/system/executor/builtin/{op}"),
                args_json: args.into(),
            }),
            ..Default::default()
        };
        let plan = Plan {
            plan_id: "check-policy".into(),
            nodes: vec![
                RtdlNode {
                    node_kind: RTDL_SEQUENCE,
                    op_id: "root".into(),
                    description: "read then cancel".into(),
                    children: vec![1, 2],
                    ..Default::default()
                },
                node("get_plan_status", "status", r#"{"plan_id":"protected"}"#),
                node(
                    "cancel_plan",
                    "",
                    r#"{"plan_id":{"var":"status","path":["plan_id"]},"wait_ms":1}"#,
                ),
            ],
            ..Default::default()
        };
        let mut events = executor
            .execute(Request::new(plan))
            .await
            .unwrap()
            .into_inner();
        let mut denial = None;
        while let Some(event) = events.next().await {
            if let Some(result) = event
                .unwrap()
                .node_state
                .and_then(|state| state.leaf_result)
                && result.call_id == "cancel_plan"
            {
                assert!(!result.success);
                denial = Some(result.error);
            }
        }
        assert_eq!(
            denial.as_deref(),
            Some("Sentinel denied capability call by rule 'protect-plan': matched protected plan")
        );
        assert!(!executor.runtime.is_cancelled("protected").await);
        server.abort();
    }

    /// A sequence uses the same verification policy inside and outside a loop.
    #[tokio::test]
    async fn overlap_preserves_immediate_sequence_result() {
        for (overlap, incremental, repeat) in [
            (false, false, false),
            (false, true, false),
            (true, false, false),
            (true, true, false),
            (false, false, true),
            (true, false, true),
            (true, true, true),
        ] {
            let sequence_index = u32::from(repeat);
            let verified = sequence_index + 1;
            let next = sequence_index + 2;
            let atlas_addr = std::net::TcpListener::bind("127.0.0.1:0")
                .unwrap()
                .local_addr()
                .unwrap();
            let registry = Arc::new(AtlasRegistry::default());
            let mut release_verifier = None;
            let verifier = if repeat && overlap {
                // Hold the verification connection open until the next call has finished.
                use robonix_atlas::pb::{
                    Kind, McpParams, Transport, TransportParams, transport_params,
                };
                let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
                let endpoint = format!("http://{}/mcp", listener.local_addr().unwrap());
                let verifier_id = "held_verifier";
                registry
                    .register(
                        verifier_id,
                        Kind::Service,
                        "robonix/service/verifier",
                        "",
                        "",
                    )
                    .await
                    .unwrap();
                registry
                    .declare(
                        verifier_id,
                        crate::verification::VERIFY_CONTRACT_ID,
                        Transport::Mcp,
                        &endpoint,
                        TransportParams {
                            kind: Some(transport_params::Kind::Mcp(McpParams {
                                input_schema_json: r#"{"type":"object"}"#.into(),
                            })),
                        },
                        "Verify the call",
                    )
                    .await
                    .unwrap();
                let (release, wait) = tokio::sync::oneshot::channel();
                release_verifier = Some(release);
                tokio::spawn(async move {
                    let _connection = listener.accept().await.unwrap();
                    let _ = wait.await;
                });
                verifier_id
            } else {
                "missing_verifier"
            };
            let atlas_task = tokio::spawn(serve_atlas(registry, atlas_addr));
            let atlas = AtlasClient::connect_with_retry(
                format!("http://{atlas_addr}"),
                50,
                Duration::from_millis(10),
            )
            .await
            .unwrap();
            let contract = "robonix/system/executor/builtin/get_all_plans";
            let svc = ExecutorServiceImpl::new(
                atlas,
                "executor".into(),
                None,
                false,
                Arc::new(VerificationPolicy::new(
                    overlap,
                    vec![VerificationRule {
                        target_contract_id: contract.into(),
                        target_provider_id: None,
                        verifier_provider_id: verifier.into(),
                        verifier_args: serde_json::json!({}),
                    }],
                )),
            );
            let addr = std::net::TcpListener::bind("127.0.0.1:0")
                .unwrap()
                .local_addr()
                .unwrap();
            let server = tokio::spawn(
                tonic::transport::Server::builder()
                    .add_service(RobonixSystemExecutorExecuteServer::new(svc.clone()))
                    .add_service(RobonixSystemExecutorExecuteStreamServer::new(svc.clone()))
                    .serve(addr),
            );
            let channel = AtlasClient::connect_with_retry(
                format!("http://{addr}"),
                50,
                Duration::from_millis(10),
            )
            .await
            .unwrap();
            drop(channel);
            let mut nodes = vec![
                RtdlNode {
                    node_kind: 0,
                    children: vec![verified, next],
                    op_id: "root".into(),
                    description: "sequence".into(),
                    ..Default::default()
                },
                RtdlNode {
                    node_kind: 2,
                    op_id: "verified".into(),
                    description: "verify".into(),
                    call: Some(CapabilityCall {
                        call_id: "c1".into(),
                        provider_id: "executor".into(),
                        contract_id: contract.into(),
                        args_json: "{}".into(),
                    }),
                    ..Default::default()
                },
                RtdlNode {
                    node_kind: 2,
                    op_id: "next".into(),
                    description: "next".into(),
                    call: Some(CapabilityCall {
                        call_id: "c2".into(),
                        provider_id: "executor".into(),
                        contract_id: "robonix/system/executor/builtin/list_dir".into(),
                        args_json: r#"{"path":"."}"#.into(),
                    }),
                    ..Default::default()
                },
            ];
            if repeat {
                nodes.insert(
                    0,
                    RtdlNode {
                        node_kind: 4,
                        children: vec![sequence_index],
                        op_id: "repeat".into(),
                        description: "run the sequence twice".into(),
                        repeat_count: 2,
                        ..Default::default()
                    },
                );
            }
            let mut response = if incremental {
                let mut client =
                    RobonixSystemExecutorExecuteStreamClient::connect(format!("http://{addr}"))
                        .await
                        .unwrap();
                let mut messages = vec![ExecuteStreamInput {
                    message_kind: EXECUTE_STREAM_START,
                    plan_id: "verify".into(),
                    ..Default::default()
                }];
                for (index, mut node) in nodes.into_iter().enumerate() {
                    node.children.clear();
                    messages.push(ExecuteStreamInput {
                        message_kind: EXECUTE_STREAM_NODE,
                        node_index: index as u32,
                        has_parent: index != 0,
                        parent_index: if index as u32 > sequence_index {
                            sequence_index
                        } else {
                            0
                        },
                        node: Some(node),
                        ..Default::default()
                    });
                }
                for node_index in (0..=sequence_index).rev() {
                    messages.push(ExecuteStreamInput {
                        message_kind: EXECUTE_STREAM_CLOSE,
                        node_index,
                        ..Default::default()
                    });
                }
                messages.push(ExecuteStreamInput {
                    message_kind: EXECUTE_STREAM_END,
                    ..Default::default()
                });
                client
                    .execute_stream(tokio_stream::iter(messages))
                    .await
                    .unwrap()
                    .into_inner()
            } else {
                let mut client =
                    RobonixSystemExecutorExecuteClient::connect(format!("http://{addr}"))
                        .await
                        .unwrap();
                client
                    .execute(Plan {
                        plan_id: "verify".into(),
                        nodes,
                        ..Default::default()
                    })
                    .await
                    .unwrap()
                    .into_inner()
            };
            let events = tokio::time::timeout(Duration::from_secs(5), async {
                let mut events = Vec::new();
                while let Some(event) = response.message().await.unwrap() {
                    if let Some(state) = event.node_state.as_ref() {
                        if state.node_index == next
                            && state.state == State::Succeeded as u32
                            && let Some(release) = release_verifier.take()
                        {
                            release.send(()).unwrap();
                        }
                        if state.node_index == verified && state.state == State::Failed as u32 {
                            assert!(
                                release_verifier.is_none(),
                                "verification failed before the sibling ran"
                            );
                        }
                    }
                    events.push(event);
                }
                events
            })
            .await
            .unwrap();
            assert_eq!(
                events.iter().filter(|e| e.plan_complete.is_some()).count(),
                1
            );
            assert!(
                events
                    .last()
                    .unwrap()
                    .plan_complete
                    .as_ref()
                    .unwrap()
                    .any_failed
            );
            let states: Vec<_> = events
                .iter()
                .filter_map(|e| e.node_state.as_ref())
                .map(|s| (s.node_index, s.state))
                .collect();
            assert_eq!(
                states
                    .iter()
                    .filter(|state| **state == (verified, State::Failed as u32))
                    .count(),
                1,
                "verification failure must prevent a second iteration"
            );
            assert!(states.contains(&(
                next,
                if overlap {
                    State::Succeeded
                } else {
                    State::Canceled
                } as u32
            )));
            assert_eq!(states.last(), Some(&(0, State::Failed as u32)));
            assert_eq!(
                serde_json::from_str::<serde_json::Value>(&svc.runtime.active_plans_json().await)
                    .unwrap()["count"],
                0
            );
            server.abort();
            atlas_task.abort();
        }
    }

    /// A sequence reports verification in progress before its final failed state.
    #[tokio::test]
    async fn overlap_stream_finalizes_the_leaf_before_failing_its_sequence() {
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
        let service = ExecutorServiceImpl::new(
            atlas,
            "executor".into(),
            None,
            false,
            Arc::new(VerificationPolicy::new(
                true,
                vec![VerificationRule {
                    target_contract_id: contract_id.into(),
                    target_provider_id: None,
                    verifier_provider_id: "missing_verifier".into(),
                    verifier_args: serde_json::json!({}),
                }],
            )),
        );
        let plan = Plan {
            plan_id: "overlap-plan".into(),
            session_id: "test".into(),
            round: 0,
            auth_session_token: String::new(),
            nodes: vec![
                RtdlNode {
                    node_kind: RTDL_SEQUENCE,
                    children: vec![1, 2],
                    call: None,
                    op_id: "sequence".into(),
                    description: "run the verified sequence".into(),
                    ..Default::default()
                },
                RtdlNode {
                    node_kind: RTDL_DO,
                    children: Vec::new(),
                    call: Some(CapabilityCall {
                        call_id: "overlap-plan:1".into(),
                        provider_id: "executor".into(),
                        contract_id: contract_id.into(),
                        args_json: "{}".into(),
                    }),
                    op_id: "op_1".into(),
                    description: "list active plans".into(),
                    ..Default::default()
                },
                RtdlNode {
                    node_kind: RTDL_DO,
                    children: Vec::new(),
                    call: Some(CapabilityCall {
                        call_id: "overlap-plan:2".into(),
                        provider_id: "executor".into(),
                        contract_id: "robonix/system/executor/builtin/list_dir".into(),
                        args_json: r#"{"path":"."}"#.into(),
                    }),
                    op_id: "op_2".into(),
                    description: "continue with the next node".into(),
                    ..Default::default()
                },
            ],
            root_index: 0,
        };
        let mut stream = service
            .execute(Request::new(plan))
            .await
            .unwrap()
            .into_inner();
        let mut states = Vec::new();
        let mut plan_failed = None;
        while let Some(event) = stream.next().await {
            let event = event.unwrap();
            if let Some(state) = event.node_state {
                states.push((state.node_index, state.state));
            }
            if let Some(complete) = event.plan_complete {
                plan_failed = Some(complete.any_failed);
            }
        }

        assert_eq!(
            states.first(),
            Some(&(0, RtdlNodeStateEnum::Running as u32))
        );
        assert!(states.contains(&(1, RtdlNodeStateEnum::Verifying as u32)));
        assert!(states.contains(&(0, RtdlNodeStateEnum::Verifying as u32)));
        assert!(states.contains(&(1, RtdlNodeStateEnum::Failed as u32)));
        assert!(states.contains(&(2, RtdlNodeStateEnum::Succeeded as u32)));
        assert_eq!(states.last(), Some(&(0, RtdlNodeStateEnum::Failed as u32)));
        assert_eq!(plan_failed, Some(true));
        atlas_server.abort();
    }

    #[test]
    fn memory_calls_inherit_verified_user_id_and_strip_forged_ids() {
        let mut call = CapabilityCall {
            call_id: "c1".into(),
            provider_id: "memgraph".into(),
            contract_id: "robonix/service/memory/hybrid_search".into(),
            args_json: serde_json::json!({
                "data": serde_json::json!({"query": "coffee", "user_id": "forged_other"}).to_string()
            })
            .to_string(),
        };
        let alice = crate::sentinel_runtime::SentinelIdentity {
            known: true,
            user_id: "user_alice".into(),
            roles: vec!["user".into()],
        };
        inject_memory_user_id(&mut call, &alice);
        let outer: serde_json::Value = serde_json::from_str(&call.args_json).unwrap();
        let inner: serde_json::Value =
            serde_json::from_str(outer["data"].as_str().unwrap()).unwrap();
        assert_eq!(inner["user_id"], "user_alice");

        let anon = crate::sentinel_runtime::SentinelIdentity {
            known: false,
            user_id: String::new(),
            roles: Vec::new(),
        };
        inject_memory_user_id(&mut call, &anon);
        let outer: serde_json::Value = serde_json::from_str(&call.args_json).unwrap();
        let inner: serde_json::Value =
            serde_json::from_str(outer["data"].as_str().unwrap()).unwrap();
        assert!(inner.get("user_id").is_none());
    }
}
