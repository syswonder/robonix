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

    // A notification observes an existing stop. Sending another cancellation interrupts its corrective calls.
    fn seal_cancelled(&mut self) {
        self.cancelled = true;
        self.input.seal();
    }

    /// Seal input on cancellation or transport loss and retain ownership until all work drains.
    async fn cancel(&mut self) {
        if self.cancelled {
            return;
        }
        self.seal_cancelled();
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
            self.seal_cancelled();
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
                self.seal_cancelled();
            }
            let progressed = self.schedule().await;
            if !self.cancelled
                && self
                    .executor
                    .runtime
                    .is_cancelled(&self.input.plan().plan_id)
                    .await
            {
                self.seal_cancelled();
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
                            if let Some(sentinel) = &self.executor.sentinel {
                                sentinel.release_failed_task(&self.input.plan().plan_id, error.id());
                            }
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
                                            self.seal_cancelled();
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

    use crate::sentinel_runtime::SentinelRuntime;

    const CARRY_CONTRACTS: [&str; 5] = [
        "test/carry",
        "test/carry/status",
        "test/carry/cancel",
        "test/observe",
        "test/finish",
    ];

    /// Records simulated capability calls and returns the observation selected by the test.
    #[derive(Clone)]
    struct CarryProvider {
        /// An absent reply keeps the start request in flight until the test supplies a run ID.
        start: tokio::sync::watch::Receiver<Option<&'static str>>,
        /// Async state returned by the status tool, or "unavailable" for a failed read.
        status: tokio::sync::watch::Sender<&'static str>,
        /// Status observed after a cancellation request.
        on_cancel: &'static str,
        /// Scene state returned by each new observation request.
        observation: tokio::sync::watch::Receiver<&'static str>,
        /// Capability names and arguments received by the provider.
        calls: tokio::sync::mpsc::UnboundedSender<(String, serde_json::Value)>,
    }

    impl rmcp::ServerHandler for CarryProvider {
        fn get_info(&self) -> rmcp::model::ServerInfo {
            rmcp::model::ServerInfo::new(
                rmcp::model::ServerCapabilities::builder()
                    .enable_tools()
                    .build(),
            )
        }

        async fn call_tool(
            &self,
            request: rmcp::model::CallToolRequestParams,
            _: rmcp::service::RequestContext<rmcp::RoleServer>,
        ) -> Result<rmcp::model::CallToolResult, rmcp::ErrorData> {
            use serde_json::{Value, json};

            let name = request.name.into_owned();
            self.calls
                .send((
                    name.clone(),
                    Value::Object(request.arguments.unwrap_or_default()),
                ))
                .unwrap();
            let result = match name.as_str() {
                "carry" => {
                    let mut start = self.start.clone();
                    let id = *start.wait_for(Option::is_some).await.unwrap();
                    match id {
                        Some("tool-error") => {
                            return Ok(rmcp::model::CallToolResult::error(vec![
                                rmcp::model::Content::text("could not produce start response"),
                            ]));
                        }
                        Some("rejected") => json!({"accepted": false}),
                        _ => json!({"run_id": id}),
                    }
                }
                "status" => {
                    let mut status = self.status.subscribe();
                    let state = *status.wait_for(|s| *s != "stalled").await.unwrap();
                    if state == "unavailable" {
                        return Err(rmcp::ErrorData::internal_error("status unavailable", None));
                    }
                    if state == "unknown" {
                        json!({"known":false,"state":"FAILED"})
                    } else {
                        json!({"state": state})
                    }
                }
                "observe" => json!({"observation": *self.observation.borrow()}),
                "cancel" => {
                    self.status.send_replace(self.on_cancel);
                    json!({"ok": true})
                }
                "finish" => json!({"ok": true}),
                _ => {
                    return Err(rmcp::ErrorData::invalid_params(
                        "unexpected capability",
                        None,
                    ));
                }
            };
            Ok(rmcp::model::CallToolResult::structured(result))
        }
    }

    fn carry_registry() -> Arc<AtlasRegistry> {
        let directory = tempfile::tempdir().unwrap();
        for id in CARRY_CONTRACTS {
            std::fs::write(
                directory
                    .path()
                    .join(format!("{}.toml", id.replace('/', "_"))),
                format!("[contract]\nid = {id:?}\n[mode]\ntype = \"rpc\""),
            )
            .unwrap();
        }
        let contracts =
            robonix_atlas::contract_registry::ContractRegistry::load_from_capabilities_dir(
                directory.path(),
            )
            .unwrap();
        Arc::new(AtlasRegistry::with_contracts(contracts))
    }

    async fn start_carry_atlas() -> (
        Arc<AtlasRegistry>,
        AtlasClient,
        tokio::task::JoinHandle<anyhow::Result<()>>,
    ) {
        let registry = carry_registry();
        let atlas_addr = reserve_address();
        let atlas_server = tokio::spawn(serve_atlas(registry.clone(), atlas_addr));
        let atlas = AtlasClient::connect_with_retry(
            format!("http://{atlas_addr}"),
            50,
            Duration::from_millis(10),
        )
        .await
        .unwrap();
        (registry, atlas, atlas_server)
    }

    /// Start a simulated provider and model on the same loopback listener.
    async fn start_carry_provider(
        registry: &AtlasRegistry,
        provider: CarryProvider,
        model_calls: tokio::sync::mpsc::UnboundedSender<String>,
    ) -> (String, tokio::task::JoinHandle<()>) {
        use axum::{
            Router,
            body::Bytes,
            http::{StatusCode, header},
            routing::post,
        };
        use rmcp::transport::streamable_http_server::{
            StreamableHttpService, session::local::LocalSessionManager,
        };
        use robonix_atlas::pb;
        use serde_json::{Value, json};

        let mcp: StreamableHttpService<CarryProvider, LocalSessionManager> =
            StreamableHttpService::new(
                move || Ok(provider.clone()),
                Default::default(),
                Default::default(),
            );
        let router = Router::new().nest_service("/mcp", mcp).route(
            "/v1/chat/completions",
            post(move |body: Bytes| {
                let model_calls = model_calls.clone();
                async move {
                    let request: Value = serde_json::from_slice(&body).unwrap();
                    let input: Value =
                        serde_json::from_str(request["messages"][1]["content"].as_str().unwrap())
                            .unwrap();
                    assert_eq!(input["hint"], "Is red-cup still held?");
                    let observation = input["input"]["observation"].as_str().unwrap();
                    model_calls.send(observation.to_owned()).unwrap();
                    let content_type = [(header::CONTENT_TYPE, "application/json")];
                    let held = match observation {
                        "held" => json!("held"),
                        "occluded" => Value::Null,
                        "dropped" => json!("dropped"),
                        "model-error" => {
                            return (StatusCode::BAD_GATEWAY, content_type, "{}".to_owned());
                        }
                        _ => panic!("unexpected observation {observation}"),
                    };
                    (
                        StatusCode::OK,
                        content_type,
                        json!({
                            "choices": [{
                                "finish_reason": "stop",
                                "message": {"content": json!({"held": held}).to_string()}
                            }]
                        })
                        .to_string(),
                    )
                }
            }),
        );
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let endpoint = format!("http://{}", listener.local_addr().unwrap());
        let server = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

        registry
            .register("carry-test", pb::Kind::Service, "test", "", "")
            .await
            .unwrap();
        let driver = "robonix.contracts.RobonixLifecycleDriver";
        registry
            .declare(
                "carry-test",
                "robonix/lifecycle/driver",
                pb::Transport::Grpc,
                "127.0.0.1:1",
                pb::TransportParams {
                    kind: Some(pb::transport_params::Kind::Grpc(pb::GrpcParams {
                        proto_file: "robonix_contracts.proto".into(),
                        service_name: driver.into(),
                        method: format!("/{driver}/Driver"),
                    })),
                },
                "",
            )
            .await
            .unwrap();
        for contract in CARRY_CONTRACTS {
            registry
                .declare(
                    "carry-test",
                    contract,
                    pb::Transport::Mcp,
                    &format!("{endpoint}/mcp"),
                    pb::TransportParams {
                        kind: Some(pb::transport_params::Kind::Mcp(pb::McpParams {
                            input_schema_json: "{}".into(),
                        })),
                    },
                    "",
                )
                .await
                .unwrap();
        }
        for state in [
            pb::LifecycleState::StateInactive,
            pb::LifecycleState::StateActive,
        ] {
            registry
                .set_lifecycle_state("carry-test", state, "")
                .await
                .unwrap();
        }
        (endpoint, server)
    }

    fn carry_leaf(name: &str, provider: &str, contract: &str, args: serde_json::Value) -> RtdlNode {
        RtdlNode {
            node_kind: RTDL_DO,
            op_id: name.into(),
            description: name.into(),
            call: Some(CapabilityCall {
                call_id: name.into(),
                provider_id: provider.into(),
                contract_id: contract.into(),
                args_json: args.to_string(),
            }),
            ..Default::default()
        }
    }

    #[tokio::test]
    async fn nested_corrective_failure_exposes_only_policy_and_execution_facts() {
        use tokio::sync::{mpsc, watch};
        let (registry, atlas, atlas_server) = start_carry_atlas().await;
        let (calls, mut received) = mpsc::unbounded_channel();
        let (_, provider) = start_carry_provider(
            &registry,
            CarryProvider {
                start: watch::channel(Some("tool-error")).1,
                status: watch::channel("FAILED").0,
                on_cancel: "CANCELED",
                observation: watch::channel("held").1,
                calls,
            },
            mpsc::unbounded_channel().0,
        )
        .await;
        for timing in ["before", "after"] {
            let policy = format!(
                r#"trigger outer {timing} "test/finish";
                rule outer {{ require false; enforce [call "test/observe", report "check load"]; }}
                trigger inner before "test/observe";
                rule inner {{ require false; enforce call "test/carry"; }}"#
            );
            let sentinel = SentinelRuntime::new(&policy, atlas.clone()).unwrap();
            let service = ExecutorServiceImpl::new(
                atlas.clone(),
                "executor".into(),
                Some(sentinel),
                false,
                Arc::new(VerificationPolicy::new(false, Vec::new())),
            );
            let plan = Plan {
                plan_id: timing.into(),
                nodes: vec![carry_leaf(
                    "op",
                    "carry-test",
                    "test/finish",
                    serde_json::json!({}),
                )],
                ..Default::default()
            };
            let mut events = service
                .execute(Request::new(plan))
                .await
                .unwrap()
                .into_inner();
            let mut terminal = None;
            while let Some(event) = events.next().await {
                let event = event.unwrap();
                assert!(!format!("{event:?}").contains("could not produce start response"));
                if let Some(node) = event.node_state
                    && node.leaf_result.is_some()
                {
                    terminal = Some(node);
                }
            }
            let node = terminal.unwrap();
            let result = node.leaf_result.unwrap();
            assert_eq!(result.success, timing == "after");
            let detail: serde_json::Value = serde_json::from_str(&node.operator_detail).unwrap();
            assert_eq!(detail["messages"], serde_json::json!(["check load"]));
            let call = &detail["calls"][0];
            assert_eq!(call["rule"], "outer");
            assert_eq!(call["capability"], "test/observe");
            assert_eq!(
                call["error"],
                "hook capability 'test/observe': denied: rule 'inner': hook capability 'test/carry': execution failed"
            );
            assert_eq!(detail["reports"][0]["enforcement_error"], call["error"]);
            if timing == "before" {
                assert!(result.error.contains("test/carry"));
            } else {
                assert_eq!(received.recv().await.unwrap().0, "finish");
            }
            assert_eq!(received.recv().await.unwrap().0, "carry");
        }
        provider.abort();
        atlas_server.abort();
    }

    #[tokio::test]
    async fn exclusions_outlive_status_failure_and_corrective_timeout() {
        use tokio::sync::{mpsc, watch};
        let builtin = "robonix/system/executor/builtin/run_command";
        for initial_id in [
            Some("carry-run"),
            Some("tool-error"),
            Some("rejected"),
            None,
            Some(""),
        ] {
            let corrective = initial_id.is_none();
            let (start_id, start) = watch::channel(initial_id);
            let (registry, atlas, atlas_server) = start_carry_atlas().await;
            let (status, _) = watch::channel(if corrective { "RUNNING" } else { "unavailable" });
            let (calls, mut received) = mpsc::unbounded_channel();
            let (_, provider_server) = start_carry_provider(
                &registry,
                CarryProvider {
                    start,
                    status: status.clone(),
                    on_cancel: "unavailable",
                    observation: watch::channel("held").1,
                    calls,
                },
                mpsc::unbounded_channel().0,
            )
            .await;
            let policy = format!(
                r#"exclude "test/carry" "test/finish";
                trigger guard while "{builtin}";
                rule guard {{ require false; enforce [stop, call "test/carry"]; }}"#
            );
            let sentinel = SentinelRuntime::new(&policy, atlas.clone()).unwrap();
            let service = ExecutorServiceImpl::new(
                atlas,
                "executor".into(),
                Some(sentinel),
                false,
                Arc::new(VerificationPolicy::new(false, Vec::new())),
            );
            let execute = |plan: String, contract: &str| {
                let local = contract == builtin;
                let request = Plan {
                    plan_id: plan,
                    nodes: vec![carry_leaf(
                        "op",
                        if local { "executor" } else { "carry-test" },
                        contract,
                        if local {
                            serde_json::json!({"command":"sleep 30"})
                        } else {
                            serde_json::json!({})
                        },
                    )],
                    ..Default::default()
                };
                let service = &service;
                async move {
                    let mut stream = service
                        .execute(Request::new(request))
                        .await
                        .unwrap()
                        .into_inner();
                    let mut result = None;
                    while let Some(event) = stream.next().await {
                        if let Some(leaf) =
                            event.unwrap().node_state.and_then(|node| node.leaf_result)
                        {
                            result = Some(leaf);
                        }
                    }
                    result.expect("terminal call result")
                }
            };
            tokio::time::timeout(Duration::from_secs(25), async {
                let failed = execute(
                    "first".into(),
                    if corrective { builtin } else { "test/carry" },
                )
                .await;
                assert!(!failed.success, "{failed:?}");
                assert_eq!(received.recv().await.unwrap().0, "carry");
                if initial_id == Some("rejected") {
                    assert!(
                        execute("after-rejection".into(), "test/finish")
                            .await
                            .success
                    );
                    return;
                }
                let blocked = execute("second".into(), "test/finish").await;
                assert!(
                    !blocked.success && blocked.error.contains("test/carry"),
                    "{blocked:?}"
                );
                if matches!(initial_id, Some("" | "tool-error")) {
                    let reason = if initial_id == Some("") {
                        "empty run ID"
                    } else {
                        "MCP tool error"
                    };
                    assert!(failed.error.contains(reason), "{failed:?}");
                    start_id.send_replace(Some("new-run"));
                    status.send_replace("SUCCEEDED");
                    assert!(execute("new".into(), "test/carry").await.success);
                    // Even a terminal reply for the latest run cannot release the earlier one.
                    tokio::time::sleep(Duration::from_millis(2200)).await;
                    assert!(!execute("third".into(), "test/finish").await.success);
                    while let Ok((name, args)) = received.try_recv() {
                        if name == "status" {
                            assert_eq!(args["run_id"], "new-run");
                        }
                        assert_ne!(name, "finish");
                    }
                    return;
                }
                if corrective {
                    start_id.send_replace(Some("late-run"));
                    let (name, args) = received.recv().await.unwrap();
                    assert_eq!(name, "cancel");
                    assert_eq!(args["run_id"], "late-run");
                    assert_eq!(received.recv().await.unwrap().0, "status");
                } else {
                    let snapshot: serde_json::Value =
                        serde_json::from_str(&registry.inspect_json().await.unwrap()).unwrap();
                    assert_eq!(snapshot["channels"].as_object().unwrap().len(), 1);
                    assert!(failed.error.contains("status unavailable"), "{failed:?}");
                    assert_eq!(received.recv().await.unwrap().0, "status");
                }
                status.send_replace("unknown");
                assert_eq!(received.recv().await.unwrap().0, "status");
                assert!(!execute("unknown".into(), "test/finish").await.success);
                status.send_replace("CANCELED");
                for attempt in 0.. {
                    if execute(format!("retry-{attempt}"), "test/finish")
                        .await
                        .success
                    {
                        break;
                    }
                    tokio::time::sleep(Duration::from_millis(400)).await;
                }
                assert!(
                    std::iter::from_fn(|| received.try_recv().ok())
                        .any(|(name, _)| name == "finish")
                );
            })
            .await
            .expect("exclusion should clear after provider termination");
            provider_server.abort();
            atlas_server.abort();
        }
    }

    #[tokio::test]
    async fn closing_an_excluded_sync_call_waits_for_the_provider_reply() {
        use robonix_atlas::{client::channel::Mcp, pb::Transport};
        use tokio::sync::{mpsc, watch};

        let (registry, atlas, atlas_server) = start_carry_atlas().await;
        let (calls, mut received) = mpsc::unbounded_channel();
        let (status, _) = watch::channel("stalled");
        let (_, provider) = start_carry_provider(
            &registry,
            CarryProvider {
                start: watch::channel(None).1,
                status: status.clone(),
                on_cancel: "CANCELED",
                observation: watch::channel("held").1,
                calls,
            },
            mpsc::unbounded_channel().0,
        )
        .await;
        // The status tool is a synchronous RPC whose reply the fixture can delay.
        let channel = atlas
            .connect_channel::<Mcp>(
                "executor",
                "carry-test",
                "test/carry/status",
                Transport::Mcp,
            )
            .await
            .unwrap();
        assert!(!channel.is_async());
        channel.require_run_id();
        let call = tokio::spawn({
            let channel = channel.clone();
            async move { channel.call(serde_json::json!({})).await }
        });
        assert_eq!(received.recv().await.unwrap().0, "status");
        call.abort();
        assert!(
            channel
                .close_with_timeout(Duration::from_millis(20))
                .await
                .is_err()
        );
        assert!(channel.is_active());
        assert!(!channel.is_closed());
        status.send_replace("RUNNING");
        channel.close().await.unwrap();
        assert!(!channel.is_active());
        assert!(channel.is_closed());
        provider.abort();
        atlas_server.abort();
    }

    #[tokio::test]
    async fn status_retries_bound_waiters_and_retained_companions() {
        use axum::{
            extract::Request as HttpRequest,
            middleware::{Next, from_fn},
        };
        use robonix_atlas::{client::channel::Mcp, pb, service::AtlasService};
        use std::sync::atomic::{AtomicBool, Ordering};
        use tokio::sync::{mpsc, watch};

        let registry = carry_registry();
        let refuse_disconnect = Arc::new(AtomicBool::new(false));
        let failure = refuse_disconnect.clone();
        let lose_connect_reply = Arc::new(AtomicBool::new(false));
        let lose_reply = lose_connect_reply.clone();
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let service = pb::atlas_server::AtlasServer::new(AtlasService::new(registry.clone()));
        let router = tonic::service::Routes::new(service)
            .into_axum_router()
            .layer(from_fn(move |req: HttpRequest, next: Next| {
                let refuse = failure.load(Ordering::Acquire)
                    && req.uri().path().ends_with("/DisconnectCapability");
                let lose = lose_reply.load(Ordering::Acquire)
                    && req.uri().path().ends_with("/ConnectCapability");
                async move {
                    if refuse {
                        return tonic::Status::unavailable("disconnect unavailable").into_http();
                    }
                    let response = next.run(req).await;
                    if lose {
                        return tonic::Status::unavailable("lost connect reply").into_http();
                    }
                    response
                }
            }));
        let atlas_server =
            tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
        let atlas = AtlasClient::connect_with_retry(
            format!("http://{addr}"),
            50,
            Duration::from_millis(10),
        )
        .await
        .unwrap();
        let (calls, mut received) = mpsc::unbounded_channel();
        let (status, _) = watch::channel("stalled");
        let (_, provider) = start_carry_provider(
            &registry,
            CarryProvider {
                start: watch::channel(Some("carry-run")).1,
                status: status.clone(),
                on_cancel: "CANCELED",
                observation: watch::channel("held").1,
                calls,
            },
            mpsc::unbounded_channel().0,
        )
        .await;
        let channel = atlas
            .connect_channel::<Mcp>("executor", "carry-test", "test/carry", pb::Transport::Mcp)
            .await
            .unwrap();
        channel.require_run_id();
        channel.call(serde_json::json!({})).await.unwrap();
        assert_eq!(received.recv().await.unwrap().0, "carry");
        let first = tokio::spawn({
            let channel = channel.clone();
            async move { channel.status().await }
        });
        assert_eq!(received.recv().await.unwrap().0, "status");
        for _ in 0..3 {
            assert!(
                tokio::time::timeout(Duration::from_millis(20), channel.status())
                    .await
                    .is_err()
            );
        }
        status.send_replace("RUNNING");
        first.await.unwrap().unwrap();
        channel.status().await.unwrap();
        assert_eq!(received.recv().await.unwrap().0, "status");
        assert!(
            received.try_recv().is_err(),
            "expired waiters issued extra reads"
        );

        let live = || async {
            let snapshot: serde_json::Value =
                serde_json::from_str(&registry.inspect_json().await.unwrap()).unwrap();
            snapshot["channels"].as_object().unwrap().len()
        };

        // A terminal execution can release its exclusion while Atlas disconnect is down.
        refuse_disconnect.store(true, Ordering::Release);
        let sentinel =
            SentinelRuntime::new(r#"exclude "test/finish" "test/carry";"#, atlas.clone()).unwrap();
        let executor = ExecutorServiceImpl::new(
            atlas.clone(),
            "executor".into(),
            Some(sentinel),
            false,
            Arc::new(VerificationPolicy::new(false, Vec::new())),
        );
        let mut events = executor
            .execute(Request::new(Plan {
                plan_id: "cleanup".into(),
                nodes: vec![carry_leaf(
                    "op",
                    "carry-test",
                    "test/finish",
                    serde_json::json!({}),
                )],
                ..Default::default()
            }))
            .await
            .unwrap()
            .into_inner();
        while let Some(event) = events.next().await {
            event.unwrap();
        }
        assert_eq!(received.recv().await.unwrap().0, "finish");
        assert_eq!(live().await, 2);
        refuse_disconnect.store(false, Ordering::Release);
        tokio::time::timeout(Duration::from_secs(10), async {
            while live().await != 1 {
                tokio::time::sleep(Duration::from_millis(50)).await;
            }
        })
        .await
        .expect("terminal channel should retry its failed disconnect");

        provider.abort();
        let _ = provider.await;
        refuse_disconnect.store(true, Ordering::Release);
        for _ in 0..3 {
            let error = channel.status().await.unwrap_err();
            assert!(
                format!("{error:#}").contains("disconnect unavailable"),
                "{error:#}"
            );
            assert_eq!(
                live().await,
                2,
                "one execution and one retained status allocation"
            );
        }
        refuse_disconnect.store(false, Ordering::Release);
        assert!(channel.status().await.is_err(), "provider is still offline");
        assert_eq!(live().await, 1);
        lose_connect_reply.store(true, Ordering::Release);
        assert!(
            format!("{:#}", channel.status().await.unwrap_err()).contains("lost connect reply")
        );
        lose_connect_reply.store(false, Ordering::Release);
        assert!(
            channel
                .status()
                .await
                .unwrap_err()
                .to_string()
                .contains("allocation is unconfirmed")
        );
        assert_eq!(
            live().await,
            2,
            "a lost allocation reply must not allocate twice"
        );
        atlas_server.abort();
    }

    /// An allowed unknown observation keeps an async call running until SRDL detects a stop.
    #[tokio::test]
    async fn srdl_summarize_stops_a_running_async_call() {
        use RtdlNodeStateEnum as State;
        use robonix_sentinel::interpreter::adapter::strategy::{StrategyConfig, SummarizeConfig};
        use serde_json::{Value, json};
        use tokio::sync::{mpsc, watch};

        for final_observation in ["dropped", "model-error"] {
            let (registry, atlas, atlas_server) = start_carry_atlas().await;

            let (observation, observations) = watch::channel("held");
            let (calls, mut tool_calls) = mpsc::unbounded_channel();
            let (model_calls, mut queries) = mpsc::unbounded_channel();
            let (endpoint, provider_server) = start_carry_provider(
                &registry,
                CarryProvider {
                    start: watch::channel(Some("carry-run")).1,
                    observation: observations,
                    status: watch::channel("RUNNING").0,
                    on_cancel: "CANCELED",
                    calls,
                },
                model_calls,
            )
            .await;
            let policy = tempfile::NamedTempFile::new().unwrap();
            std::fs::write(
                policy.path(),
                r#"
                trigger hold_target while "test/carry" interval 2;
                rule hold_target {
                    context string target = arguments.target_id;
                    input from "test/observe"
                        yield option<{ "held", "dropped" }> held = "Whether the cup is held"
                            using Summarize("Is {target} still held?");
                    require match held { some(state) => state = "held", none => true };
                    enforce stop;
                }
            "#,
            )
            .unwrap();
            let sentinel = SentinelRuntime::load(
                policy.path(),
                atlas.clone(),
                StrategyConfig {
                    summarize: Some(SummarizeConfig {
                        api_base: format!("{endpoint}/v1"),
                        model: "test-model".into(),
                        api_key: "test-only".into(),
                    }),
                },
            )
            .unwrap();
            let service = ExecutorServiceImpl::new(
                atlas,
                "executor".into(),
                Some(sentinel),
                false,
                Arc::new(VerificationPolicy::new(false, Vec::new())),
            );
            let plan = Plan {
                plan_id: "srdl-test".into(),
                nodes: vec![
                    RtdlNode {
                        node_kind: RTDL_SEQUENCE,
                        children: vec![1, 2],
                        op_id: "sequence".into(),
                        description: "Carry the cup and then finish".into(),
                        ..Default::default()
                    },
                    carry_leaf(
                        "carry",
                        "carry-test",
                        "test/carry",
                        json!({"target_id": "red-cup"}),
                    ),
                    carry_leaf("finish", "carry-test", "test/finish", json!({})),
                ],
                ..Default::default()
            };

            tokio::time::timeout(Duration::from_secs(15), async {
                let mut stream = service
                    .execute(Request::new(plan))
                    .await
                    .unwrap()
                    .into_inner();
                assert_eq!(queries.recv().await.as_deref(), Some("held"));
                while let Some((name, args)) = tool_calls.recv().await {
                    assert_ne!(name, "cancel", "canceled while the cup was held");
                    assert_ne!(
                        name, "finish",
                        "successor dispatched while carry was running"
                    );
                    if name == "status" {
                        assert_eq!(args, json!({"run_id": "carry-run"}));
                        break;
                    }
                }

                observation.send_replace("occluded");
                // A second evaluation proves the first null result did not stop monitoring.
                let mut occluded = 0;
                while occluded < 2 {
                    let observed = queries.recv().await.expect("another while check");
                    occluded += usize::from(observed == "occluded");
                }
                observation.send_replace(final_observation);

                let mut target = None;
                let mut successor_canceled = false;
                while let Some(event) = stream.next().await {
                    let Some(node) = event.unwrap().node_state else {
                        continue;
                    };
                    if node.op_id == "carry" && node.leaf_result.is_some() {
                        assert!(target.replace(node).is_none(), "duplicate terminal result");
                    } else if node.op_id == "finish" && node.state == State::Canceled as u32 {
                        successor_canceled = true;
                    }
                }
                assert!(
                    std::iter::from_fn(|| queries.try_recv().ok())
                        .any(|observation| observation == final_observation)
                );
                let target = target.expect("carry terminal result");
                assert_eq!(target.state, State::Canceled as u32);
                assert!(successor_canceled, "the plan must skip the successor");
                let feedback: Value = serde_json::from_str(&target.operator_detail).unwrap();
                assert_eq!(feedback["effect"], "stop");
                let report = &feedback["reports"][0];
                assert_eq!(report["rule"], "hold_target");
                assert_eq!(report["timing"], "while");
                if final_observation == "dropped" {
                    assert_eq!(report["violations"], json!([1]));
                    assert!(report["evaluation_error"].is_null());
                } else {
                    assert_eq!(report["violations"], json!([]));
                    assert!(
                        report["evaluation_error"]
                            .as_str()
                            .unwrap()
                            .contains("HTTP 502")
                    );
                }

                let mut cancel_calls = Vec::new();
                while let Ok((name, args)) = tool_calls.try_recv() {
                    assert_ne!(name, "finish", "the successor was dispatched");
                    if name == "cancel" {
                        cancel_calls.push(args);
                    }
                }
                assert_eq!(cancel_calls, [json!({"run_id": "carry-run"})]);
            })
            .await
            .unwrap_or_else(|_| panic!("no terminal result for {final_observation}"));
            provider_server.abort();
            atlas_server.abort();
        }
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

    /// Supplies authenticated account roles over Keystone's profile RPC.
    struct TestProfiles;

    #[tonic::async_trait]
    impl crate::pb::contracts::robonix_system_keystone_get_profile_server::RobonixSystemKeystoneGetProfile for TestProfiles {
        async fn get_profile(
            &self,
            request: Request<crate::pb::keystone::GetProfileRequest>,
        ) -> Result<tonic::Response<crate::pb::keystone::GetProfileResponse>, Status> {
            let token = request.into_inner().session_token;
            let role = match token.as_str() {
                "test-admin" => "admin",
                "test-operator" => "user",
                _ => return Err(Status::unauthenticated("invalid session")),
            };
            Ok(tonic::Response::new(crate::pb::keystone::GetProfileResponse {
                user: Some(crate::pb::keystone::User {
                    user_id: role.into(),
                    roles: vec![role.into()],
                    ..Default::default()
                }),
            }))
        }
    }

    #[tokio::test]
    async fn keystone_controls_executor_admission() {
        use crate::pb::contracts::robonix_system_keystone_get_profile_server::RobonixSystemKeystoneGetProfileServer;

        let addr = reserve_address();
        let atlas_server = tokio::spawn(serve_atlas(Arc::new(AtlasRegistry::default()), addr));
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
            atlas.clone(),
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
        assert_eq!(status.code(), tonic::Code::Unauthenticated);
        keystone.abort();
        atlas_server.abort();
    }

    #[tokio::test]
    async fn builtin_sequences_complete_without_matching_while_rules() {
        let (_, atlas, server) = start_carry_atlas().await;
        for source in [
            "",
            "trigger guard while other; rule guard { require false; enforce stop; }",
        ] {
            let sentinel = SentinelRuntime::new(source, atlas.clone()).unwrap();
            let executor = ExecutorServiceImpl::new(
                atlas.clone(),
                "executor".into(),
                Some(sentinel),
                false,
                Arc::new(VerificationPolicy::new(false, vec![])),
            );
            for count in [50, 1] {
                let mut nodes = vec![RtdlNode {
                    op_id: "root".into(),
                    description: "list active plans".into(),
                    node_kind: RTDL_SEQUENCE,
                    children: (1..=count).collect(),
                    ..Default::default()
                }];
                nodes.extend((1..=count).map(|i| {
                    carry_leaf(
                        &format!("list-{i}"),
                        "executor",
                        "robonix/system/executor/builtin/get_all_plans",
                        serde_json::json!({}),
                    )
                }));
                let plan = Plan {
                    plan_id: format!("list-{count}"),
                    nodes,
                    ..Default::default()
                };
                tokio::time::timeout(Duration::from_secs(5), async {
                    let mut events = executor
                        .execute(Request::new(plan))
                        .await
                        .unwrap()
                        .into_inner();
                    let mut calls = 0;
                    let mut completed = false;
                    while let Some(event) = events.next().await {
                        let event = event.unwrap();
                        if let Some(result) = event.node_state.and_then(|node| node.leaf_result) {
                            assert!(result.success, "{}", result.error);
                            calls += 1;
                        }
                        if let Some(done) = event.plan_complete {
                            assert!(!done.any_failed);
                            completed = true;
                        }
                    }
                    assert!(completed);
                    assert_eq!(calls, count);
                })
                .await
                .expect("unmonitored plan should finish");
            }
        }
        server.abort();
    }

    #[tokio::test]
    async fn sentinel_denial_stops_dispatch_after_argument_evaluation() {
        let addr = reserve_address();
        let server = tokio::spawn(serve_atlas(Arc::new(AtlasRegistry::default()), addr));
        let atlas =
            AtlasClient::connect_with_retry(addr.to_string(), 50, Duration::from_millis(10))
                .await
                .unwrap();
        let sentinel = SentinelRuntime::new(
            r#"
trigger protect_plan before "robonix/system/executor/builtin/cancel_plan";
rule protect_plan {
    context string target = arguments.plan_id;
    require target != "protected";
    enforce deny;
}
"#,
            atlas.clone(),
        )
        .unwrap();
        let executor = ExecutorServiceImpl::new(
            atlas,
            "executor".into(),
            Some(sentinel),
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
        assert!(denial.unwrap().contains("protect_plan"));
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
                atlas.clone(),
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
            atlas.clone(),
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
}
