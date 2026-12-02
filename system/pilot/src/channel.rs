// SPDX-License-Identifier: MulanPSL-2.0

use anyhow::{Context, Result};
use futures_util::{Stream, StreamExt, stream};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::{Channel, ChannelContract};
use robonix_atlas::pb::Transport;
use robonix_scribe::warn;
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
        self,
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
    use crate::pb::executor::SystemExecutorControlPlan;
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
        }
    }

    #[tokio::test]
    async fn executor_replacement_rejects_channel_before_any_request() {
        let registry = executor_registry().await;
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap().to_string();
        declare_executor::<SystemExecutorControlPlan>(&registry, &address).await;
        let server = tokio::spawn(
            tonic::transport::Server::builder()
                .add_service(AtlasServer::new(AtlasService::new(registry.clone())))
                .serve_with_incoming(tokio_stream::wrappers::TcpListenerStream::new(listener)),
        );
        let atlas = AtlasClient::connect(&address).await.unwrap();
        let executor = executor_conn(atlas, "executor", "test-turn-token").await;

        registry
            .register("executor", Kind::Service, "robonix/system/executor", "", "")
            .await
            .unwrap();
        declare_executor::<SystemExecutorControlPlan>(&registry, &address).await;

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
