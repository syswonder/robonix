// SPDX-License-Identifier: MulanPSL-2.0
//! Ownership of a single Pilot → Executor input/output stream during generation.
use crate::channel::ResponseStream;
use crate::pb::executor::{ControlPlanRequest, ExecuteStreamInput, RtdlEvent};
use crate::pb::pilot::Plan;
use crate::planner::ExecutorConn;
use crate::rtdl_stream::{
    EXECUTE_STREAM_CLOSE, EXECUTE_STREAM_END, EXECUTE_STREAM_NODE, EXECUTE_STREAM_START,
};
use anyhow::{Result, ensure};
use futures_util::StreamExt;
use std::collections::{HashSet, VecDeque};
use std::sync::atomic::{AtomicU64, Ordering};
use tokio::sync::mpsc;
use tokio_stream::wrappers::ReceiverStream;

pub(crate) enum SubmissionInterrupt {
    Stale,
    Failed,
    Blocked,
}

/// Admission context checked before each streamed node is submitted.
pub(crate) struct SubmissionGuard<'a> {
    /// Executor selected for the turn.
    pub executor: &'a ExecutorConn,
    /// Calls already running in other trees and unavailable for redispatch.
    pub forbidden: &'a HashSet<String>,
    /// Execution changes that can invalidate a reply before submission.
    pub revision: &'a AtomicU64,
    /// Execution revision observed when this planning request began.
    pub expected_revision: u64,
    /// Require navigation targets to match coordinates supplied by the user.
    pub require_user_coordinates: bool,
    /// Current conversation, used to verify navigation targets.
    pub history: &'a [crate::vlm::Message],
}

/// One submitted tree's input, observed output, and exact accepted node arena.
#[derive(Default)]
pub(crate) struct StreamExecution {
    /// Open incremental input; dropped after sealing or requesting cancellation.
    input: Option<mpsc::Sender<ExecuteStreamInput>>,
    /// Execution output retained for the session driver after generation ends.
    pub(crate) output: Option<ResponseStream<RtdlEvent>>,
    /// Events received during generation and awaiting session processing.
    pub(crate) events: VecDeque<RtdlEvent>,
    /// Only the nodes actually submitted to Executor, with their assigned ids.
    pub(crate) plan: Plan,
    /// Operators already closed, indexed by their accepted arena position.
    closed: Vec<bool>,
    /// Whether Executor has reported plan_complete.
    pub(crate) complete: bool,
    /// Whether output was lost before terminal execution evidence arrived.
    pub(crate) transport_failed: bool,
}

impl StreamExecution {
    /// Recheck execution failure and revision at each submission boundary.
    /// Steering and cancellation are handled by the generation loop after submission returns.
    pub(crate) async fn submit(
        &mut self,
        messages: Vec<ExecuteStreamInput>,
        guard: SubmissionGuard<'_>,
    ) -> Result<Option<SubmissionInterrupt>> {
        for message in messages {
            if guard.require_user_coordinates
                && let Some(call) = message.node.as_ref().and_then(|node| node.call.as_ref())
                && call.contract_id == "robonix/service/navigation/navigate"
                && !crate::corrections::navigation_uses_user_coordinates(
                    guard.history,
                    &call.args_json,
                )
            {
                return Ok(Some(SubmissionInterrupt::Blocked));
            }
            if self.plan.nodes.is_empty()
                && guard.revision.load(Ordering::Acquire) != guard.expected_revision
            {
                return Ok(Some(SubmissionInterrupt::Stale));
            }
            // Poll ready Executor events before sending the next node in a large text delta.
            loop {
                tokio::select! {
                    biased;
                    event = self.next(), if self.output.is_some() => {
                        match event? {
                            Some(event) => { if self.remember(event) { return Ok(Some(SubmissionInterrupt::Failed)); } },
                            None => anyhow::bail!("Executor EOF while submitting nodes"),
                        }
                    }
                    _ = std::future::ready(()) => break,
                }
            }
            if message.message_kind == EXECUTE_STREAM_START {
                self.start(message, guard.executor).await?;
            } else {
                self.send(message, guard.forbidden).await?;
            }
        }
        Ok(None)
    }

    async fn start(&mut self, message: ExecuteStreamInput, executor: &ExecutorConn) -> Result<()> {
        ensure!(self.input.is_none(), "stream already started");
        let (tx, rx) = mpsc::channel(1024);
        tx.send(message.clone()).await?;
        let output = tokio::time::timeout(std::time::Duration::from_secs(5), async {
            executor
                .execute_stream(Box::pin(ReceiverStream::new(rx)))
                .await
        })
        .await??;
        self.output = Some(output);
        self.input = Some(tx);
        self.plan = Plan {
            plan_id: message.plan_id,
            session_id: message.session_id,
            round: message.round,
            ..Default::default()
        };
        Ok(())
    }

    /// Mirror only messages accepted by the open request stream.
    async fn send(
        &mut self,
        message: ExecuteStreamInput,
        forbidden: &HashSet<String>,
    ) -> Result<()> {
        if message.message_kind == EXECUTE_STREAM_NODE {
            let node = message.node.as_ref().expect("parser NODE");
            if let Some(call) = &node.call {
                ensure!(
                    !forbidden.contains(&crate::planner::call_signature(call)),
                    "capability call is already in flight"
                );
            }
        }
        self.input
            .as_ref()
            .ok_or_else(|| anyhow::anyhow!("stream is closed"))?
            .send(message.clone())
            .await?;
        match message.message_kind {
            EXECUTE_STREAM_NODE => {
                let node = message.node.expect("parser NODE");
                if message.has_parent {
                    self.plan.nodes[message.parent_index as usize]
                        .children
                        .push(message.node_index);
                }
                self.closed.push(node.node_kind == 2);
                self.plan.nodes.push(node);
            }
            EXECUTE_STREAM_CLOSE => self.closed[message.node_index as usize] = true,
            _ => {}
        }
        Ok(())
    }

    /// Receive one execution event while token generation is still active.
    pub(crate) async fn next(&mut self) -> Result<Option<RtdlEvent>> {
        match &mut self.output {
            Some(stream) => stream.next().await.transpose(),
            None if self.plan.plan_id.is_empty() => std::future::pending().await,
            None => Ok(None),
        }
    }

    /// Remember events until the final prefix Plan has been published to the forest.
    pub(crate) fn remember(&mut self, event: RtdlEvent) -> bool {
        let failed = event
            .node_state
            .as_ref()
            .is_some_and(|n| matches!(n.state, 3..=5));
        if event.plan_complete.is_some() {
            self.complete = true;
        }
        self.events.push_back(event);
        failed
    }

    /// Close only submitted operators, then END and half-close the request transport.
    pub(crate) async fn seal(&mut self) -> Result<()> {
        let Some(input) = self.input.take() else {
            return Ok(());
        };
        for index in (0..self.closed.len()).rev() {
            if !self.closed[index] {
                input
                    .send(ExecuteStreamInput {
                        message_kind: EXECUTE_STREAM_CLOSE,
                        node_index: index as u32,
                        ..Default::default()
                    })
                    .await?;
                self.closed[index] = true;
            }
        }
        input
            .send(ExecuteStreamInput {
                message_kind: EXECUTE_STREAM_END,
                ..Default::default()
            })
            .await?;
        Ok(())
    }

    /// Drain terminal events after an invalid response or execution failure, never resending input.
    pub(crate) async fn drain(&mut self) -> Result<()> {
        while self.output.is_some() && !self.complete {
            match self.next().await {
                Ok(Some(event)) => {
                    self.remember(event);
                }
                Ok(None) => {
                    self.transport_failed = true;
                    anyhow::bail!("Executor EOF before plan_complete");
                }
                Err(error) => {
                    self.transport_failed = true;
                    return Err(error);
                }
            }
        }
        Ok(())
    }

    /// Request cancellation before closing input, without sending CLOSE or END
    /// that could release more execution. Retain observed results for history.
    pub(crate) async fn cancel(&mut self, executor: &ExecutorConn) -> Result<()> {
        if self.plan.plan_id.is_empty() {
            return Ok(());
        }
        let response = tokio::time::timeout(
            std::time::Duration::from_secs(6),
            executor.control_plan(ControlPlanRequest {
                action: "cancel".into(),
                plan_id: self.plan.plan_id.clone(),
                wait_ms: 5000,
                session_token: executor.auth_session_token.clone(),
            }),
        )
        .await;
        // Also close input when the control RPC fails, so Executor observes EOF.
        self.input.take();
        let response = response??;
        ensure!(
            response.success,
            "Executor cancellation failed: {}",
            response.error
        );
        if !response.completed {
            robonix_scribe::warn!(
                "[pilot/stream] cancellation wait timed out: {}",
                response.message
            );
        }
        // Read already produced events; synchronous calls may still be finishing after timeout.
        match tokio::time::timeout(std::time::Duration::from_secs(1), self.drain()).await {
            Ok(Ok(())) => {}
            Ok(Err(error)) => {
                robonix_scribe::warn!("[pilot/stream] cancellation drain failed: {error:#}")
            }
            Err(error) => {
                robonix_scribe::warn!("[pilot/stream] cancellation drain timed out: {error}")
            }
        }
        if self.complete || self.transport_failed {
            self.output.take();
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::channel::test_support::{declare_executor, executor_conn, executor_registry};
    use crate::pb::contracts::robonix_system_executor_control_plan_server::{
        RobonixSystemExecutorControlPlan, RobonixSystemExecutorControlPlanServer,
    };
    use crate::pb::contracts::robonix_system_executor_execute_stream_server::{
        RobonixSystemExecutorExecuteStream, RobonixSystemExecutorExecuteStreamServer,
    };
    use crate::pb::executor::{ControlPlanResponse, RtdlPlanComplete};
    use crate::pb::executor::{SystemExecutorControlPlan, SystemExecutorExecuteStream};
    use robonix_atlas::{
        client::AtlasClient, pb::atlas_server::AtlasServer, service::AtlasService,
    };
    use std::sync::Arc;
    use tokio::sync::Mutex;

    #[tokio::test]
    async fn navigation_without_explicit_coordinates_is_not_submitted() {
        let (input, mut rx) = mpsc::channel(8);
        let mut live = StreamExecution {
            input: Some(input),
            ..Default::default()
        };
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let server = tokio::spawn(
            tonic::transport::Server::builder()
                .add_service(AtlasServer::new(AtlasService::new(
                    executor_registry().await,
                )))
                .serve_with_incoming(tokio_stream::wrappers::TcpListenerStream::new(listener)),
        );
        let atlas = AtlasClient::connect(address.to_string()).await.unwrap();
        let executor = executor_conn(atlas, "executor", "").await;
        let message = ExecuteStreamInput {
            message_kind: EXECUTE_STREAM_NODE,
            node: Some(crate::pb::pilot::RtdlNode {
                node_kind: 2,
                call: Some(crate::pb::pilot::CapabilityCall {
                    contract_id: "robonix/service/navigation/navigate".into(),
                    args_json: r#"{"goal":{"pose":{"position":{"x":1.0,"y":2.0}}}}"#.into(),
                    ..Default::default()
                }),
                ..Default::default()
            }),
            ..Default::default()
        };
        let revision = AtomicU64::new(0);
        let forbidden = HashSet::new();
        let no_coordinates = [crate::vlm::Message::user(
            "User message m1 (filed under T1): 去客厅", // i18n-ok
        )];
        let result = live
            .submit(
                vec![message.clone()],
                SubmissionGuard {
                    executor: &executor,
                    forbidden: &forbidden,
                    revision: &revision,
                    expected_revision: 0,
                    require_user_coordinates: true,
                    history: &no_coordinates,
                },
            )
            .await
            .unwrap();
        assert!(matches!(result, Some(SubmissionInterrupt::Blocked)));
        assert!(matches!(
            rx.try_recv(),
            Err(mpsc::error::TryRecvError::Empty)
        ));

        let coordinates = [crate::vlm::Message::user(
            "User message m2 (filed under T1): 去客厅 x=1, y=2", // i18n-ok
        )];
        let result = live
            .submit(
                vec![message],
                SubmissionGuard {
                    executor: &executor,
                    forbidden: &forbidden,
                    revision: &revision,
                    expected_revision: 0,
                    require_user_coordinates: true,
                    history: &coordinates,
                },
            )
            .await
            .unwrap();
        assert!(result.is_none());
        assert_eq!(rx.try_recv().unwrap().message_kind, EXECUTE_STREAM_NODE);
        server.abort();
    }

    #[tokio::test]
    async fn identical_active_call_is_rejected_before_dispatch() {
        let call = crate::pb::pilot::CapabilityCall {
            provider_id: "navigation".into(),
            contract_id: "navigate".into(),
            args_json: r#"{"x":1}"#.into(),
            ..Default::default()
        };
        let forbidden = HashSet::from([crate::planner::call_signature(&call)]);
        let (input, mut rx) = mpsc::channel(8);
        let mut live = StreamExecution {
            input: Some(input),
            ..Default::default()
        };
        let message = ExecuteStreamInput {
            message_kind: EXECUTE_STREAM_NODE,
            node: Some(crate::pb::pilot::RtdlNode {
                node_kind: 2,
                call: Some(crate::pb::pilot::CapabilityCall {
                    call_id: "different-plan:0".into(),
                    args_json: r#"{ "x": 1 }"#.into(),
                    ..call
                }),
                ..Default::default()
            }),
            ..Default::default()
        };
        let error = live.send(message.clone(), &forbidden).await.unwrap_err();
        assert_eq!(error.to_string(), "capability call is already in flight");
        assert!(matches!(
            rx.try_recv(),
            Err(mpsc::error::TryRecvError::Empty)
        ));
        assert!(live.plan.nodes.is_empty());
        live.send(message, &HashSet::new()).await.unwrap();
        assert_eq!(rx.try_recv().unwrap().message_kind, EXECUTE_STREAM_NODE);
        assert_eq!(live.plan.nodes.len(), 1);
    }

    /// Control endpoint that verifies input stays open until cancellation arrives.
    struct CancelControl {
        /// Input receiver used to detect premature CLOSE, END, or EOF.
        input: Arc<Mutex<mpsc::Receiver<ExecuteStreamInput>>>,
        /// Whether to simulate a failed cancellation RPC.
        reject: bool,
        /// Whether cancellation has already finished all accepted work.
        completed: bool,
    }

    #[tonic::async_trait]
    impl RobonixSystemExecutorControlPlan for CancelControl {
        /// Check ordering at the RPC boundary, then accept or reject cancellation.
        async fn control_plan(
            &self,
            request: tonic::Request<ControlPlanRequest>,
        ) -> Result<tonic::Response<ControlPlanResponse>, tonic::Status> {
            let request = request.into_inner();
            assert_eq!(request.action, "cancel");
            assert_eq!(request.plan_id, "partial");
            assert_eq!(request.session_token, "cleanup-test-token");
            assert!(matches!(
                self.input.lock().await.try_recv(),
                Err(mpsc::error::TryRecvError::Empty)
            ));
            if self.reject {
                return Err(tonic::Status::unavailable("control unavailable"));
            }
            Ok(tonic::Response::new(ControlPlanResponse {
                success: true,
                completed: self.completed,
                ..Default::default()
            }))
        }
    }

    /// Neither successful nor failed cancellation may seal a partial plan first.
    #[tokio::test]
    async fn cancellation_precedes_input_closure_even_when_control_fails() {
        for reject in [false, true] {
            let (tx, rx) = mpsc::channel(8);
            let input = Arc::new(Mutex::new(rx));
            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let address = listener.local_addr().unwrap();
            let registry = executor_registry().await;
            declare_executor::<SystemExecutorControlPlan>(&registry, &address.to_string()).await;
            let incoming = futures_util::stream::unfold(listener, |listener| async {
                let stream = listener.accept().await.map(|(stream, _)| stream);
                Some((stream, listener))
            });
            let server = tokio::spawn(
                tonic::transport::Server::builder()
                    .add_service(AtlasServer::new(AtlasService::new(registry)))
                    .add_service(RobonixSystemExecutorControlPlanServer::new(CancelControl {
                        input: Arc::clone(&input),
                        reject,
                        completed: true,
                    }))
                    .serve_with_incoming(incoming),
            );
            let atlas = AtlasClient::connect(address.to_string()).await.unwrap();
            let executor = executor_conn(atlas, "executor", "cleanup-test-token").await;
            let mut live = StreamExecution {
                input: Some(tx),
                plan: Plan {
                    plan_id: "partial".into(),
                    ..Default::default()
                },
                closed: vec![false],
                ..Default::default()
            };

            let result = live.cancel(&executor).await;

            if reject {
                let error = result.unwrap_err();
                assert_eq!(
                    error.downcast_ref::<tonic::Status>().unwrap().message(),
                    "control unavailable"
                );
            } else {
                result.unwrap();
            }
            assert!(live.input.is_none());
            assert!(matches!(
                input.lock().await.try_recv(),
                Err(mpsc::error::TryRecvError::Disconnected)
            ));
            server.abort();
        }
    }

    /// An accepted synchronous call that reports completion after the drain window.
    struct DeferredExecution {
        /// Releases the terminal event only after cancellation has returned.
        finish: Arc<tokio::sync::Notify>,
    }

    #[tonic::async_trait]
    impl RobonixSystemExecutorExecuteStream for DeferredExecution {
        type ExecuteStreamStream = ReceiverStream<Result<RtdlEvent, tonic::Status>>;

        async fn execute_stream(
            &self,
            _request: tonic::Request<tonic::Streaming<ExecuteStreamInput>>,
        ) -> Result<tonic::Response<Self::ExecuteStreamStream>, tonic::Status> {
            let (tx, rx) = mpsc::channel(1);
            let finish = Arc::clone(&self.finish);
            tokio::spawn(async move {
                finish.notified().await;
                let _ = tx
                    .send(Ok(RtdlEvent {
                        event_kind: 2,
                        plan_complete: Some(RtdlPlanComplete {
                            plan_id: "partial".into(),
                            any_failed: false,
                        }),
                        ..Default::default()
                    }))
                    .await;
            });
            Ok(tonic::Response::new(ReceiverStream::new(rx)))
        }
    }

    #[tokio::test]
    async fn cancellation_drain_timeout_keeps_output_for_the_session() {
        let (input, rx) = mpsc::channel(8);
        let finish = Arc::new(tokio::sync::Notify::new());
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let registry = executor_registry().await;
        declare_executor::<SystemExecutorControlPlan>(&registry, &address.to_string()).await;
        declare_executor::<SystemExecutorExecuteStream>(&registry, &address.to_string()).await;
        let atlas_offline = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let offline = atlas_offline.clone();
        let incoming = futures_util::stream::unfold(listener, |listener| async {
            let stream = listener.accept().await.map(|(stream, _)| stream);
            Some((stream, listener))
        });
        let server = tokio::spawn(
            tonic::transport::Server::builder()
                .add_service(AtlasServer::with_interceptor(
                    AtlasService::new(registry.clone()),
                    move |request| {
                        if offline.load(Ordering::Relaxed) {
                            return Err(tonic::Status::unavailable("Atlas offline"));
                        }
                        Ok(request)
                    },
                ))
                .add_service(RobonixSystemExecutorControlPlanServer::new(CancelControl {
                    input: Arc::new(Mutex::new(rx)),
                    reject: false,
                    completed: false,
                }))
                .add_service(RobonixSystemExecutorExecuteStreamServer::new(
                    DeferredExecution {
                        finish: Arc::clone(&finish),
                    },
                ))
                .serve_with_incoming(incoming),
        );
        let atlas = AtlasClient::connect(address.to_string()).await.unwrap();
        let executor = executor_conn(atlas.clone(), "executor", "cleanup-test-token").await;
        let output = executor
            .execute_stream(Box::pin(tokio_stream::empty()))
            .await
            .unwrap();
        let before: serde_json::Value =
            serde_json::from_str(&registry.inspect_json().await.unwrap()).unwrap();
        let channels = before["channels"].as_object().unwrap();
        assert_eq!(channels.len(), 2);
        let channel_id = channels
            .iter()
            .find(|(_, channel)| channel["contract_id"] == "robonix/system/executor/execute_stream")
            .unwrap()
            .0
            .clone();
        let mut live = StreamExecution {
            input: Some(input),
            output: Some(output),
            plan: Plan {
                plan_id: "partial".into(),
                ..Default::default()
            },
            ..Default::default()
        };

        atlas_offline.store(true, Ordering::Relaxed);
        live.cancel(&executor).await.unwrap();
        let after: serde_json::Value =
            serde_json::from_str(&registry.inspect_json().await.unwrap()).unwrap();
        assert_eq!(after["channels"], before["channels"]);

        assert!(!live.complete);
        assert!(!live.transport_failed);
        assert!(live.output.is_some());
        assert!(
            executor
                .atlas
                .get_channel::<SystemExecutorExecuteStream>(&channel_id)
                .unwrap()
                .is_some()
        );
        finish.notify_one();
        let event = tokio::time::timeout(std::time::Duration::from_secs(2), live.next())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        assert_eq!(event.plan_complete.unwrap().plan_id, "partial");
        tokio::time::timeout(std::time::Duration::from_secs(2), async {
            assert!(live.next().await.unwrap().is_none());
            assert!(live.next().await.unwrap().is_none());
            atlas_offline.store(false, Ordering::Relaxed);
            let next = executor
                .execute_stream(Box::pin(tokio_stream::empty()))
                .await
                .unwrap();
            let after: serde_json::Value =
                serde_json::from_str(&registry.inspect_json().await.unwrap()).unwrap();
            assert_eq!(after["channels"], before["channels"]);
            drop(executor);
            assert!(
                atlas
                    .get_channel::<SystemExecutorExecuteStream>(&channel_id)
                    .unwrap()
                    .is_some()
            );
            drop(next);
            while atlas
                .get_channel::<SystemExecutorExecuteStream>(&channel_id)
                .unwrap()
                .is_some()
            {
                tokio::time::sleep(std::time::Duration::from_millis(10)).await;
            }
        })
        .await
        .expect("the last stream releases its Channel after the turn ends");
        server.abort();
    }

    /// A transport already removed during cleanup must report EOF to the forest driver.
    #[tokio::test]
    async fn removed_output_does_not_hang_forest_handoff() {
        let mut live = StreamExecution {
            plan: Plan {
                plan_id: "disconnected".into(),
                ..Default::default()
            },
            transport_failed: true,
            ..Default::default()
        };
        let result = tokio::time::timeout(std::time::Duration::from_millis(50), live.next())
            .await
            .unwrap()
            .unwrap();
        assert!(result.is_none());
    }
}
