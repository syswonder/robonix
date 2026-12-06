// SPDX-License-Identifier: MulanPSL-2.0

//! Capability transport calls and connection cleanup, independent of SRDL rules.

use std::{future::Future, sync::Arc, time::Duration};

use robonix_atlas::{client::AtlasClient, pb};
use serde_json::Value;
use tokio::{
    sync::Semaphore,
    time::{Instant, sleep, timeout},
};

mod grpc;
mod mcp;

const CONTROL_TIMEOUT: Duration = Duration::from_secs(5);

/// A logical capability response with its local acquisition time.
#[derive(Debug)]
pub struct Response {
    /// JSON data decoded from the protocol response without SRDL selection.
    pub value: Value,
    /// Monotonic time immediately after receiving the call response.
    pub acquired_at: Instant,
}

/// Failures in transport selection, connection, invocation or cleanup.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("no supported transport for capability '{0}'")]
    UnsupportedTransport(String),
    #[error("Sentinel observation channel limit reached")]
    ChannelLimit,
    #[error("Atlas connection failed: {0}")]
    AtlasConnect(#[source] anyhow::Error),
    #[error("Atlas channel cleanup failed: {0}")]
    AtlasDisconnect(#[source] anyhow::Error),
    #[error("{0} timed out")]
    TimedOut(&'static str),
    #[error("MCP acquisition failed: {0}")]
    Mcp(#[source] anyhow::Error),
    #[error("gRPC acquisition failed: {0}")]
    Grpc(#[source] anyhow::Error),
}

/// Invoke an argument-free capability and release its Atlas channel.
///
/// The cancellation future stops acquisition but allows cleanup to finish. Callers
/// must keep polling this function until it returns; None means acquisition was cancelled.
/// Connection and cleanup have fixed timeouts; the caller controls the overall acquisition deadline.
/// Receipt notifies the scheduler before cleanup, while completion still waits for disconnect.
pub async fn acquire(
    atlas: &AtlasClient,
    channel_slots: &Arc<Semaphore>,
    provider: &pb::CapabilityProvider,
    capability: &str,
    consumer_id: &str,
    cancelled: impl Future<Output = ()>,
    received: impl FnOnce(Instant),
) -> Option<Result<Response, Error>> {
    let transport = match select_transport(provider, capability) {
        Ok(transport) => transport,
        Err(error) => return Some(Err(error)),
    };
    let Ok(slot) = channel_slots.try_acquire() else {
        return Some(Err(Error::ChannelLimit));
    };
    // Atlas may allocate before the reply arrives. Restore the slot only on confirmation.
    slot.forget();
    let mut atlas = atlas.clone();
    let connection = match timeout(
        CONTROL_TIMEOUT,
        atlas.connect_capability(consumer_id, &provider.id, capability, transport),
    )
    .await
    {
        Ok(Ok((id, endpoint, _))) if !id.trim().is_empty() => Ok((id, endpoint)),
        Ok(Ok(_)) => Err(Error::AtlasConnect(anyhow::anyhow!(
            "Atlas returned an empty channel ID"
        ))),
        Ok(Err(error)) => {
            // Atlas rejects these requests before allocating a channel.
            if matches!(
                error
                    .downcast_ref::<tonic::Status>()
                    .map(tonic::Status::code),
                Some(tonic::Code::InvalidArgument | tonic::Code::NotFound)
            ) {
                channel_slots.add_permits(1);
                return Some(Err(Error::AtlasConnect(error)));
            }
            Err(Error::AtlasConnect(error))
        }
        Err(_) => Err(Error::TimedOut("Atlas connection")),
    };
    let (channel_id, endpoint) = match connection {
        Ok(channel) => channel,
        Err(error) => {
            robonix_scribe::warn!(
                "[sentinel] Atlas allocation for {capability:?} on {:?} is unconfirmed; retaining an observation channel slot",
                provider.id
            );
            return Some(Err(error));
        }
    };
    let result = match transport {
        pb::Transport::Mcp => mcp::acquire(&endpoint, capability, cancelled, received)
            .await
            .map(|result| result.map_err(Error::Mcp)),
        pb::Transport::Grpc => tokio::select! {
            biased;
            _ = cancelled => None,
            result = grpc::acquire(&endpoint, capability, received) => Some(result.map_err(Error::Grpc)),
        },
        _ => unreachable!(),
    };
    // Cleanup runs after success, failure or cancellation; it must not race cancellation.
    let cleanup = disconnect(&mut atlas, &channel_id).await;
    if let Err(error) = &cleanup {
        robonix_scribe::warn!("[sentinel] retrying disconnect for {channel_id:?}: {error}");
        let slots = channel_slots.clone();
        tokio::spawn(async move {
            let mut delay = Duration::from_secs(1);
            loop {
                sleep(delay).await;
                if disconnect(&mut atlas, &channel_id).await.is_ok() {
                    slots.add_permits(1);
                    return;
                }
                delay = (delay * 2).min(Duration::from_secs(30));
            }
        });
    } else {
        channel_slots.add_permits(1);
    }
    match result {
        Some(Ok(value)) => Some(cleanup.map(|()| value)),
        outcome => outcome,
    }
}

async fn disconnect(atlas: &mut AtlasClient, channel_id: &str) -> Result<(), Error> {
    timeout(CONTROL_TIMEOUT, atlas.disconnect_capability(channel_id))
        .await
        .map_err(|_| Error::TimedOut("Atlas channel cleanup"))?
        .map(|_| ())
        .map_err(Error::AtlasDisconnect)
}

/// Prefer typed gRPC for known contracts, then MCP; only exact contract matches qualify.
/// A gRPC advertisement alone does not provide the message types needed for arbitrary calls.
fn select_transport(
    provider: &pb::CapabilityProvider,
    capability: &str,
) -> Result<pb::Transport, Error> {
    let offers = |transport| {
        provider
            .capabilities
            .iter()
            .any(|cap| cap.contract_id == capability && cap.transport() == transport)
    };
    if grpc::supports(capability) && offers(pb::Transport::Grpc) {
        return Ok(pb::Transport::Grpc);
    }
    if offers(pb::Transport::Mcp) {
        return Ok(pb::Transport::Mcp);
    }
    Err(Error::UnsupportedTransport(capability.to_owned()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chooses_supported_grpc_then_mcp_and_rejects_unknown_grpc() {
        use pb::Transport::{Grpc, Mcp};
        let soma = "robonix/system/soma/get_health";
        for (contract, transports, expected) in [
            (soma, vec![Mcp, Grpc], Some(Grpc)),
            (soma, vec![Mcp], Some(Mcp)),
            ("sensor/value", vec![Grpc], None),
            ("sensor/value", vec![Grpc, Mcp], Some(Mcp)),
        ] {
            let provider = pb::CapabilityProvider {
                capabilities: transports
                    .into_iter()
                    .map(|transport| pb::Capability {
                        contract_id: contract.into(),
                        transport: transport as i32,
                        ..Default::default()
                    })
                    .collect(),
                ..Default::default()
            };
            let result = select_transport(&provider, contract);
            match expected {
                Some(transport) => assert_eq!(result.unwrap(), transport),
                None => assert!(matches!(result, Err(Error::UnsupportedTransport(_)))),
            }
            assert!(select_transport(&provider, "unrelated/contract").is_err());
        }
    }
}
