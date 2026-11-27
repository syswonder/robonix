// SPDX-License-Identifier: MulanPSL-2.0

use anyhow::{Context, Result};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::{Channel, ChannelContract};
use robonix_atlas::pb::Transport;
use std::ops::Deref;
use std::pin::Pin;
use tokio::sync::Mutex;
use tokio_stream::{Stream, StreamExt};

use crate::LIAISON_PROVIDER_ID;
use crate::pb::pilot::{PilotEvent, SystemPilot, Task};

pub(crate) async fn connect<C: ChannelContract>(
    atlas: &Mutex<AtlasClient>,
    pin: &str,
) -> Result<CapabilityChannel<C>> {
    let mut atlas = atlas.lock().await.clone();
    let provider = atlas
        .query_capabilities("", C::ID, Transport::Grpc)
        .await?
        .into_iter()
        .find(|provider| {
            (pin.is_empty() || provider.id == pin || provider.namespace == pin)
                && !provider.capabilities.is_empty()
        })
        .with_context(|| {
            if pin.is_empty() {
                format!("no Atlas provider for '{}'", C::ID)
            } else {
                format!("Atlas provider '{pin}' does not offer '{}'", C::ID)
            }
        })?;
    open_channel(&atlas, &provider.id).await
}

pub(crate) async fn connect_provider<C: ChannelContract>(
    atlas: &Mutex<AtlasClient>,
    provider_id: &str,
) -> Result<CapabilityChannel<C>> {
    let atlas = atlas.lock().await.clone();
    open_channel(&atlas, provider_id).await
}

async fn open_channel<C: ChannelContract>(
    atlas: &AtlasClient,
    provider_id: &str,
) -> Result<CapabilityChannel<C>> {
    let channel = atlas
        .connect_channel::<C>(LIAISON_PROVIDER_ID, provider_id, C::ID, Transport::Grpc)
        .await
        .with_context(|| format!("connect '{}' on '{}'", C::ID, provider_id))?;
    Ok(CapabilityChannel(channel))
}

/// Attempts to close the allocation when its owner is dropped.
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
            if let Err(error) = channel.close().await {
                robonix_scribe::warn!("[liaison] close '{}': {error:#}", C::ID);
            }
        });
    }
}

pub(crate) async fn submit_task(
    atlas: &Mutex<AtlasClient>,
    task: Task,
) -> Result<Pin<Box<dyn Stream<Item = Result<PilotEvent>> + Send>>> {
    let channel = if task.auth_session_token.is_empty() {
        connect::<SystemPilot>(atlas, "").await?
    } else {
        let provider =
            std::env::var("ROBONIX_PILOT_PROVIDER_ID").unwrap_or_else(|_| "pilot".into());
        connect_provider::<SystemPilot>(atlas, &provider).await?
    };
    let events = channel.call(task).await.context("Pilot SubmitTask")?;
    Ok(Box::pin(futures::stream::unfold(
        (events, channel),
        |(mut events, channel)| async move {
            events.next().await.map(|event| (event, (events, channel)))
        },
    )))
}
