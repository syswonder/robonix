// SPDX-License-Identifier: MulanPSL-2.0

use anyhow::{Context, Result};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::{Channel, ChannelContract};
use std::ops::Deref;
use std::pin::Pin;
use std::time::Duration;
use tokio::sync::Mutex;
use tokio_stream::{Stream, StreamExt};

use crate::LIAISON_PROVIDER_ID;
use crate::pb::pilot::{PilotEvent, SystemPilot, Task};

pub(crate) async fn connect<C: ChannelContract>(
    atlas: &Mutex<AtlasClient>,
    pin: &str,
) -> Result<CapabilityChannel<C>> {
    connect_contract::<C>(atlas, pin, C::ID).await
}

/// Connect to a capability whose contract id is chosen at call time.
///
/// The MCP binding carries no fixed contract — the caller names the contract
/// it wants — so the provider is looked up by that contract id over the
/// binding's transport.
pub(crate) async fn connect_contract<C: ChannelContract>(
    atlas: &Mutex<AtlasClient>,
    pin: &str,
    contract_id: &str,
) -> Result<CapabilityChannel<C>> {
    let mut atlas = atlas.lock().await.clone();
    let provider_id = find_provider::<C>(&mut atlas, pin, contract_id).await?;
    open_channel::<C>(&atlas, &provider_id, contract_id).await
}

pub(crate) async fn connect_provider<C: ChannelContract>(
    atlas: &Mutex<AtlasClient>,
    provider_id: &str,
) -> Result<CapabilityChannel<C>> {
    let atlas = atlas.lock().await.clone();
    open_channel::<C>(&atlas, provider_id, C::ID).await
}

/// Pick the provider that serves `contract_id` over the binding's transport.
///
/// An explicit pin is a hard requirement: a caller that names a provider is
/// selecting a physical I/O boundary, so falling back to another provider
/// would speak on a machine the caller did not ask for.
pub(crate) async fn find_provider<C: ChannelContract>(
    atlas: &mut AtlasClient,
    pin: &str,
    contract_id: &str,
) -> Result<String> {
    atlas
        .query_capabilities("", contract_id, C::TRANSPORT)
        .await?
        .into_iter()
        .find(|provider| {
            (pin.is_empty() || provider.id == pin || provider.namespace == pin)
                && !provider.capabilities.is_empty()
        })
        .map(|provider| provider.id)
        .with_context(|| {
            if pin.is_empty() {
                format!("no Atlas provider for '{contract_id}'")
            } else {
                format!("Atlas provider '{pin}' does not offer '{contract_id}'")
            }
        })
}

async fn open_channel<C: ChannelContract>(
    atlas: &AtlasClient,
    provider_id: &str,
    contract_id: &str,
) -> Result<CapabilityChannel<C>> {
    let channel = atlas
        .connect_channel::<C>(LIAISON_PROVIDER_ID, provider_id, contract_id, C::TRANSPORT)
        .await
        .with_context(|| format!("connect '{contract_id}' on '{provider_id}'"))?;
    Ok(CapabilityChannel(channel))
}

/// Keeps the channel cleanup running after its owner is dropped.
pub(crate) struct CapabilityChannel<C: ChannelContract>(
    /// The allocation owned by this call.
    Channel<C>,
);

impl<C: ChannelContract> Deref for CapabilityChannel<C> {
    type Target = Channel<C>;

    fn deref(&self) -> &Self::Target {
        &self.0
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
            robonix_scribe::warn!("[liaison] retrying close for '{}': {error:#}", C::ID);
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

async fn connect_pilot(
    atlas: &Mutex<AtlasClient>,
    provider: Option<&str>,
) -> Result<CapabilityChannel<SystemPilot>> {
    let open = async || match provider {
        Some(id) => connect_provider::<SystemPilot>(atlas, id).await,
        None => connect::<SystemPilot>(atlas, "").await,
    };
    match open().await {
        Err(error)
            if error
                .downcast_ref::<tonic::Status>()
                .is_some_and(|s| s.code() == tonic::Code::Unavailable) =>
        {
            robonix_scribe::warn!("[liaison] retrying Pilot channel setup: {error:#}");
            tokio::time::sleep(Duration::from_millis(100)).await;
            open().await
        }
        result => result,
    }
}

/// True when a capability call failed because an exclusive server resource
/// (the microphone) is still being released. The channel bindings flatten the
/// gRPC status into error text, so the RESOURCE_EXHAUSTED description is
/// matched there.
pub(crate) fn rejected_as_busy(error: &anyhow::Error) -> bool {
    format!("{error:#}").contains("Some resource has been exhausted")
}

pub(crate) async fn submit_task(
    atlas: &Mutex<AtlasClient>,
    task: Task,
) -> Result<Pin<Box<dyn Stream<Item = Result<PilotEvent>> + Send>>> {
    let provider = (!task.auth_session_token.is_empty())
        .then(|| std::env::var("ROBONIX_PILOT_PROVIDER_ID").unwrap_or_else(|_| "pilot".into()));
    let channel = connect_pilot(atlas, provider.as_deref())
        .await
        .inspect_err(|error| {
            robonix_scribe::warn!("[liaison] Pilot channel setup failed: {error:#}");
        })?;
    let events = channel.call(task).await.context("Pilot SubmitTask")?;
    Ok(Box::pin(futures::stream::unfold(
        (events, channel),
        |(mut events, channel)| async move {
            events.next().await.map(|event| (event, (events, channel)))
        },
    )))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::voice::SPEAK_CONTRACT;
    use robonix_atlas::client::channel::Mcp;
    use robonix_atlas::client::grpc_params;
    use robonix_atlas::contract_registry::ContractRegistry;
    use robonix_atlas::pb as atlas_pb;
    use robonix_atlas::pb::Transport;
    use robonix_atlas::pb::atlas_server::AtlasServer;
    use robonix_atlas::service::{AtlasRegistry, AtlasService};
    use std::path::Path;
    use std::sync::Arc;
    use tokio::net::TcpListener;
    use tokio::sync::oneshot;
    use tokio_stream::wrappers::TcpListenerStream;

    /// Serve one provider that declares `SPEAK_CONTRACT` over `transport`.
    async fn serve_speech_provider(
        transport: Transport,
    ) -> (AtlasClient, tokio::task::JoinHandle<()>) {
        let reserved = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = reserved.local_addr().unwrap();
        drop(reserved);
        let registry = Arc::new(AtlasRegistry::default());
        let serving = Arc::clone(&registry);
        let server = tokio::spawn(async move {
            let _ = robonix_atlas::service::serve_atlas(serving, address).await;
        });
        let client =
            AtlasClient::connect_with_retry(address.to_string(), 50, Duration::from_millis(10))
                .await
                .unwrap();
        registry
            .register(
                "speech-voice",
                atlas_pb::Kind::Service,
                "robonix/service/speech",
                "",
                "",
            )
            .await
            .unwrap();
        let params = match transport {
            Transport::Mcp => atlas_pb::TransportParams {
                kind: Some(atlas_pb::transport_params::Kind::Mcp(atlas_pb::McpParams {
                    input_schema_json:
                        r#"{"type":"object","properties":{"text":{"type":"string"}}}"#.into(),
                })),
            },
            _ => atlas_pb::TransportParams {
                kind: Some(atlas_pb::transport_params::Kind::Grpc(
                    atlas_pb::GrpcParams {
                        proto_file: "speech/srv/Speak.proto".into(),
                        service_name: "Speak".into(),
                        method: "/robonix.contracts.Speak/Speak".into(),
                    },
                )),
            },
        };
        registry
            .declare(
                "speech-voice",
                SPEAK_CONTRACT,
                transport,
                "http://127.0.0.1:1/mcp",
                params,
                "Speak",
            )
            .await
            .unwrap();
        (client, server)
    }

    #[tokio::test]
    /// The MCP provider picker ignores a provider that does not serve the
    /// contract over MCP, and honours an explicit pin.
    async fn mcp_provider_resolution_requires_the_mcp_transport() {
        let (mut client, server) = serve_speech_provider(Transport::Grpc).await;

        // The provider serves the contract, but only over gRPC.
        assert!(
            find_provider::<Mcp>(&mut client, "", SPEAK_CONTRACT)
                .await
                .is_err(),
            "a gRPC-only provider must not be picked for an MCP contract"
        );
        assert!(
            find_provider::<Mcp>(&mut client, "speech-voice", SPEAK_CONTRACT)
                .await
                .is_err(),
            "a pinned gRPC-only provider must be refused, not silently replaced"
        );

        server.abort();
        let _ = server.await;
    }

    #[tokio::test]
    /// A provider that serves the contract over MCP is picked, and an
    /// explicit pin selects it over the others.
    async fn mcp_provider_resolution_picks_the_mcp_provider() {
        let (mut client, server) = serve_speech_provider(Transport::Mcp).await;

        assert_eq!(
            find_provider::<Mcp>(&mut client, "", SPEAK_CONTRACT)
                .await
                .unwrap(),
            "speech-voice"
        );
        assert_eq!(
            find_provider::<Mcp>(&mut client, "speech-voice", SPEAK_CONTRACT)
                .await
                .unwrap(),
            "speech-voice"
        );

        server.abort();
        let _ = server.await;
    }

    #[tokio::test]
    async fn pilot_channel_recovers_from_atlas_setup_and_disconnect_failures() -> Result<()> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../capabilities");
        let contracts = ContractRegistry::load_from_capabilities_dir(&root)?;
        let service = AtlasService::new(Arc::new(AtlasRegistry::with_contracts(contracts)));
        let listener = TcpListener::bind("127.0.0.1:0").await?;
        let address = listener.local_addr()?;
        let fail_next = Arc::new(std::sync::Mutex::new(None::<oneshot::Sender<()>>));
        let reject = Arc::clone(&fail_next);
        let server = tokio::spawn(
            tonic::transport::Server::builder()
                .add_service(AtlasServer::with_interceptor(service, move |request| {
                    if let Some(failed) = reject.lock().unwrap().take() {
                        let _ = failed.send(());
                        return Err(tonic::Status::unavailable("transient Atlas failure"));
                    }
                    Ok(request)
                }))
                .serve_with_incoming(TcpListenerStream::new(listener)),
        );

        let provider = "pilot-cleanup-test";
        let mut atlas = AtlasClient::connect(format!("http://{address}")).await?;
        atlas
            .register_service(provider, SystemPilot::ID, "")
            .await?;
        atlas
            .declare_capability(
                provider,
                SystemPilot::ID,
                Transport::Grpc,
                &address.to_string(),
                grpc_params(
                    "robonix_contracts.proto",
                    SystemPilot::SERVICE,
                    SystemPilot::METHOD,
                ),
            )
            .await?;
        let (failed, failure) = oneshot::channel();
        *fail_next.lock().unwrap() = Some(failed);
        // A pinned task skips discovery, so the failure hits channel setup.
        let channel = connect_pilot(&Mutex::new(atlas.clone()), Some(provider)).await?;
        failure.await?;
        let channel_id = channel.channel_id.clone();

        // Dropping the guard sends the next Atlas RPC on this connection.
        let (failed, failure) = oneshot::channel();
        *fail_next.lock().unwrap() = Some(failed);
        drop(channel);
        tokio::time::timeout(Duration::from_secs(5), failure).await??;

        tokio::time::timeout(Duration::from_secs(5), async {
            while atlas.get_channel::<SystemPilot>(&channel_id)?.is_some() {
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
            Ok::<_, anyhow::Error>(())
        })
        .await
        .context("dropped channel was retained after the disconnect failure")??;
        assert!(!atlas.disconnect_capability(&channel_id).await?);
        server.abort();
        Ok(())
    }
}
