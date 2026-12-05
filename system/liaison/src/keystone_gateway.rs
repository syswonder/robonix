// SPDX-License-Identifier: MulanPSL-2.0

//! Internal Keystone client used by Liaison to authenticate task and voice sessions.
//!
//! Keystone is the only provider of account capabilities. Liaison deliberately
//! does not implement or re-export any Keystone server trait.

use std::sync::Arc;

use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::ChannelContract;
use tokio::sync::Mutex;
use tonic::Status;

use crate::channel;
use crate::pb::contracts::{
    robonix_system_keystone_get_profile_client::RobonixSystemKeystoneGetProfileClient,
    robonix_system_keystone_verify_voice_client::RobonixSystemKeystoneVerifyVoiceClient,
};
use crate::pb::keystone::{
    GetProfileRequest, SystemKeystoneGetProfile, SystemKeystoneVerifyVoice, User,
    VerifyVoiceRequest, VerifyVoiceResponse,
};

/// Routes account lookups and voice verification to the configured Keystone.
#[derive(Clone)]
pub struct KeystoneGateway {
    /// Explicit endpoint used when Atlas cannot connect the pinned provider.
    fallback_endpoint: String,
    /// Exact Atlas provider id trusted with Keystone credentials.
    provider_id: String,
    /// Atlas registry used to connect the named account provider.
    atlas: Arc<Mutex<AtlasClient>>,
}

impl KeystoneGateway {
    pub fn new(endpoint: impl Into<String>, atlas: Arc<Mutex<AtlasClient>>) -> Self {
        Self {
            fallback_endpoint: normalize_endpoint(endpoint.into()),
            provider_id: std::env::var("ROBONIX_KEYSTONE_PROVIDER_ID")
                .unwrap_or_else(|_| "keystone".into()),
            atlas,
        }
    }

    async fn call<C: ChannelContract>(
        &self,
        request: C::Input,
        fallback: impl AsyncFnOnce(tonic::transport::Channel, C::Input) -> Result<C::Output, Status>,
    ) -> Result<C::Output, Status> {
        if let Ok(channel) = channel::connect_provider::<C>(&self.atlas, &self.provider_id).await {
            let result = channel.call(request).await;
            if let Err(error) = channel.close().await {
                robonix_scribe::warn!("close Keystone channel '{}': {error:#}", channel.channel_id);
            }
            return result.map_err(|error| {
                error.downcast::<Status>().unwrap_or_else(|error| {
                    Status::unavailable(format!("call Keystone '{}': {error:#}", C::ID))
                })
            });
        }

        let channel = tonic::transport::Endpoint::from_shared(self.fallback_endpoint.clone())
            .map_err(|e| Status::unavailable(format!("invalid Keystone endpoint: {e}")))?
            .connect()
            .await
            .map_err(|e| Status::unavailable(format!("connect Keystone: {e}")))?;
        fallback(channel, request).await
    }

    /// Resolve an opaque login session to the canonical account.
    pub async fn resolve_session(&self, token: &str) -> Result<User, Status> {
        if token.is_empty() {
            return Err(Status::unauthenticated("login session is required"));
        }
        self.call::<SystemKeystoneGetProfile>(
            GetProfileRequest {
                session_token: token.to_string(),
            },
            async |channel, request| {
                Ok(RobonixSystemKeystoneGetProfileClient::new(channel)
                    .get_profile(request)
                    .await?
                    .into_inner())
            },
        )
        .await?
        .user
        .filter(|user| !user.user_id.is_empty())
        .ok_or_else(|| Status::internal("Keystone returned an empty user profile"))
    }

    pub async fn client_verify_voice(
        &self,
        token: &str,
        external_subject_id: &str,
        confidence: f32,
    ) -> Result<VerifyVoiceResponse, Status> {
        self.call::<SystemKeystoneVerifyVoice>(
            VerifyVoiceRequest {
                session_token: token.to_string(),
                external_subject_id: external_subject_id.to_string(),
                confidence,
            },
            async |channel, request| {
                Ok(RobonixSystemKeystoneVerifyVoiceClient::new(channel)
                    .verify_voice(request)
                    .await?
                    .into_inner())
            },
        )
        .await
    }
}

fn normalize_endpoint(endpoint: String) -> String {
    if endpoint.starts_with("http://") || endpoint.starts_with("https://") {
        endpoint
    } else {
        format!("http://{endpoint}")
    }
}
