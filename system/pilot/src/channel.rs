// SPDX-License-Identifier: MulanPSL-2.0

use anyhow::{Context, Result};
use futures_util::{Stream, StreamExt, stream};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::{Channel, ChannelContract};
use robonix_atlas::pb::Transport;
use robonix_scribe::warn;
use std::sync::Arc;
use std::time::Duration;
use std::{ops::Deref, pin::Pin};

pub(crate) async fn discover<C: ChannelContract>(atlas: &mut AtlasClient) -> Result<String> {
    let providers = atlas
        .flatten_capabilities(C::ID, "", Transport::Grpc)
        .await?;
    let first = providers
        .first()
        .with_context(|| format!("no Atlas provider for '{}' over gRPC", C::ID))?;
    if providers.len() > 1 {
        warn!(
            "[pilot] multiple providers for '{}'; using '{}'",
            C::ID,
            first.provider_id
        );
    }
    Ok(first.provider_id.clone())
}

pub(crate) async fn connect<C: ChannelContract>(
    atlas: &AtlasClient,
    consumer_id: &str,
    provider_id: &str,
) -> Result<CapabilityChannel<C>> {
    let channel = atlas
        .connect_channel::<C>(consumer_id, provider_id, C::ID, Transport::Grpc)
        .await
        .with_context(|| format!("connect '{}' on '{provider_id}'", C::ID))?;
    Ok(CapabilityChannel(channel))
}

/// Owns an allocation through timeouts, early returns, and stream handoff.
pub(crate) struct CapabilityChannel<C: ChannelContract>(
    /// Allocation to close when the owner goes out of scope.
    Channel<C>,
);

impl<C: ChannelContract> Deref for CapabilityChannel<C> {
    type Target = Channel<C>;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

pub(crate) type ResponseStream<T> = Pin<Box<dyn Stream<Item = Result<T>> + Send>>;

impl<C: ChannelContract> CapabilityChannel<C> {
    pub(crate) async fn call_stream<T: 'static>(
        self: Arc<Self>,
        request: C::Input,
    ) -> Result<ResponseStream<T>>
    where
        C: ChannelContract<Output = ResponseStream<T>>,
    {
        let events = self.call(request).await?;
        let stream = stream::unfold((events, self), |(mut events, channel)| async move {
            events.next().await.map(|event| (event, (events, channel)))
        });
        Ok(Box::pin(stream.fuse()))
    }
}

impl<C: ChannelContract> Drop for CapabilityChannel<C> {
    fn drop(&mut self) {
        if self.0.is_closed() {
            return;
        }
        let channel = self.0.clone();
        tokio::spawn(async move {
            let Err(error) = channel.close().await else {
                return;
            };
            warn!("[pilot] retrying close for '{}': {error:#}", C::ID);
            let mut delay = Duration::from_secs(1);
            loop {
                tokio::time::sleep(delay).await;
                if channel.close().await.is_ok() {
                    break;
                }
                delay = (delay * 2).min(Duration::from_secs(30));
            }
        });
    }
}

#[cfg(test)]
pub(crate) mod test_support {
    use super::*;
    use crate::pb::contracts::robonix_system_executor_control_plan_server::{
        RobonixSystemExecutorControlPlan, RobonixSystemExecutorControlPlanServer,
    };
    use crate::pb::contracts::robonix_system_executor_execute_stream_server::{
        RobonixSystemExecutorExecuteStream, RobonixSystemExecutorExecuteStreamServer,
    };
    use crate::pb::executor::{
        ControlPlanRequest, ControlPlanResponse, ExecuteStreamInput, RtdlEvent,
        SystemExecutorControlPlan, SystemExecutorExecute, SystemExecutorExecuteStream,
    };
    use crate::planner::ExecutorConn;
    use robonix_atlas::pb::atlas_server::AtlasServer;
    use robonix_atlas::service::{AtlasRegistry, AtlasService};
    use robonix_atlas::{client::grpc_params, contract_registry::ContractRegistry, pb::Kind};
    use std::{path::Path, sync::Arc};

    pub(crate) async fn executor_registry() -> Arc<AtlasRegistry> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../capabilities");
        let registry = AtlasRegistry::with_contracts(
            ContractRegistry::load_from_capabilities_dir(&root).unwrap(),
        );
        registry
            .register("executor", Kind::Service, "robonix/system/executor", "", "")
            .await
            .unwrap();
        Arc::new(registry)
    }

    pub(crate) async fn declare_executor<C: ChannelContract>(
        registry: &AtlasRegistry,
        endpoint: &str,
    ) {
        registry
            .declare(
                "executor",
                C::ID,
                Transport::Grpc,
                endpoint,
                grpc_params("robonix_contracts.proto", C::SERVICE, C::METHOD),
                "",
            )
            .await
            .unwrap();
    }

    pub(crate) async fn executor_conn(
        mut atlas: AtlasClient,
        provider_id: &str,
        token: &str,
    ) -> ExecutorConn {
        let provider = atlas
            .query_capabilities(provider_id, "", Transport::Grpc)
            .await
            .unwrap()
            .into_iter()
            .next()
            .unwrap();
        ExecutorConn {
            atlas,
            consumer_id: "pilot".into(),
            provider_id: provider.id,
            registration_id: provider.registration_id,
            auth_session_token: token.into(),
            channels: Default::default(),
        }
    }

    /// Holds a cancellation in flight while the next cancellation reaches Executor.
    #[derive(Clone)]
    struct HeldPlanControl {
        /// Lets the test stop waiting after a held request arrives.
        received: Arc<tokio::sync::Notify>,
        /// Allows the first cancellation to finish while the second stays active.
        finish_first: Arc<tokio::sync::Notify>,
    }

    #[tonic::async_trait]
    impl RobonixSystemExecutorControlPlan for HeldPlanControl {
        async fn control_plan(
            &self,
            request: tonic::Request<ControlPlanRequest>,
        ) -> Result<tonic::Response<ControlPlanResponse>, tonic::Status> {
            let request = request.into_inner();
            match request.plan_id.as_str() {
                "first" => {
                    self.received.notify_one();
                    self.finish_first.notified().await;
                }
                "streamed" => {
                    self.received.notify_one();
                    return std::future::pending().await;
                }
                "cleanup" => {}
                other => panic!("unexpected cancellation for {other}"),
            }
            Ok(tonic::Response::new(ControlPlanResponse {
                success: true,
                ..Default::default()
            }))
        }
    }

    #[tonic::async_trait]
    impl RobonixSystemExecutorExecuteStream for HeldPlanControl {
        type ExecuteStreamStream = futures_util::stream::Pending<Result<RtdlEvent, tonic::Status>>;

        async fn execute_stream(
            &self,
            _request: tonic::Request<tonic::Streaming<ExecuteStreamInput>>,
        ) -> Result<tonic::Response<Self::ExecuteStreamStream>, tonic::Status> {
            Ok(tonic::Response::new(futures_util::stream::pending()))
        }
    }

    #[tokio::test]
    async fn streamed_plan_can_cancel_offline_while_a_previous_cancellation_is_active() {
        use std::sync::atomic::{AtomicBool, Ordering};

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap().to_string();
        let registry = executor_registry().await;
        declare_executor::<SystemExecutorControlPlan>(&registry, &address).await;
        declare_executor::<SystemExecutorExecuteStream>(&registry, &address).await;
        let received = Arc::new(tokio::sync::Notify::new());
        let finish_first = Arc::new(tokio::sync::Notify::new());
        let executor_service = HeldPlanControl {
            received: received.clone(),
            finish_first: finish_first.clone(),
        };
        let atlas_offline = Arc::new(AtomicBool::new(false));
        let offline = atlas_offline.clone();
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
                .add_service(RobonixSystemExecutorControlPlanServer::new(
                    executor_service.clone(),
                ))
                .add_service(RobonixSystemExecutorExecuteStreamServer::new(
                    executor_service,
                ))
                .serve_with_incoming(tokio_stream::wrappers::TcpListenerStream::new(listener)),
        );
        let atlas = AtlasClient::connect(&address).await.unwrap();
        let executor = executor_conn(atlas, "executor", "test-turn-token").await;
        let cancel = |plan_id: &str| ControlPlanRequest {
            action: "cancel".into(),
            plan_id: plan_id.into(),
            ..Default::default()
        };
        tokio::time::timeout(Duration::from_secs(2), async {
            tokio::select! {
                result = executor.control_plan(cancel("first")) => {
                    panic!("first cancellation returned early: {result:?}");
                }
                _ = received.notified() => {}
            }
        })
        .await
        .unwrap();
        tokio::time::timeout(Duration::from_secs(2), async {
            let inspect: serde_json::Value =
                serde_json::from_str(&registry.inspect_json().await.unwrap()).unwrap();
            let first_id = inspect["channels"]
                .as_object()
                .unwrap()
                .keys()
                .next()
                .unwrap();
            let first = executor
                .atlas
                .get_channel::<SystemExecutorControlPlan>(first_id)
                .unwrap()
                .unwrap();
            let _stream = executor
                .execute_stream(Box::pin(tokio_stream::empty()))
                .await
                .unwrap();
            let inspect: serde_json::Value =
                serde_json::from_str(&registry.inspect_json().await.unwrap()).unwrap();
            assert_eq!(inspect["channels"].as_object().unwrap().len(), 3);
            atlas_offline.store(true, Ordering::Relaxed);
            tokio::select! {
                result = executor.control_plan(cancel("streamed")) => {
                    panic!("streamed cancellation returned early: {result:?}");
                }
                _ = received.notified() => {}
            }
            finish_first.notify_one();
            while first.has_active_call() {
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
            assert!(
                executor
                    .control_plan(cancel("cleanup"))
                    .await
                    .unwrap()
                    .success
            );
        })
        .await
        .unwrap();
        server.abort();
    }

    #[tokio::test]
    async fn executor_replacement_rejects_channel_before_any_request() {
        let registry = executor_registry().await;
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap().to_string();
        declare_executor::<SystemExecutorControlPlan>(&registry, &address).await;
        declare_executor::<SystemExecutorExecute>(&registry, &address).await;
        let server = tokio::spawn(
            tonic::transport::Server::builder()
                .add_service(AtlasServer::new(AtlasService::new(registry.clone())))
                .serve_with_incoming(tokio_stream::wrappers::TcpListenerStream::new(listener)),
        );
        let atlas = AtlasClient::connect(&address).await.unwrap();
        let executor = executor_conn(atlas, "executor", "test-turn-token").await;
        let error = executor.execute(Default::default()).await.err().unwrap();
        assert_eq!(
            error.downcast_ref::<tonic::Status>().unwrap().code(),
            tonic::Code::Unimplemented
        );

        registry
            .register("executor", Kind::Service, "robonix/system/executor", "", "")
            .await
            .unwrap();
        declare_executor::<SystemExecutorControlPlan>(&registry, &address).await;
        declare_executor::<SystemExecutorExecute>(&registry, &address).await;
        let error = executor.execute(Default::default()).await.err().unwrap();
        assert!(
            error
                .to_string()
                .contains("registration changed during the turn")
        );

        let error = executor
            .connect::<SystemExecutorControlPlan>()
            .await
            .err()
            .unwrap();
        assert!(
            error
                .to_string()
                .contains("registration changed during the turn")
        );
        server.abort();
    }
}
