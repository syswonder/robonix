// SPDX-License-Identifier: MulanPSL-2.0

//! Internal Keystone client used by Liaison to authenticate task and voice sessions.
//!
//! Keystone is the only provider of account capabilities. Liaison deliberately
//! does not implement or re-export any Keystone server trait.

use std::sync::Arc;

use robonix_atlas::client::AtlasClient;
use tokio::sync::Mutex;
use tonic::Status;

use crate::pb::contracts::{
    robonix_system_keystone_get_profile_client::RobonixSystemKeystoneGetProfileClient,
    robonix_system_keystone_verify_voice_client::RobonixSystemKeystoneVerifyVoiceClient,
};
use crate::pb::keystone::{GetProfileRequest, User, VerifyVoiceRequest, VerifyVoiceResponse};

const GET_PROFILE_CONTRACT: &str = "robonix/system/keystone/get_profile";
const VERIFY_VOICE_CONTRACT: &str = "robonix/system/keystone/verify_voice";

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

    async fn channel(
        &self,
        contract: &str,
    ) -> Result<(Option<String>, tonic::transport::Channel), Status> {
        let mut atlas = self.atlas.lock().await.clone();
        match robonix_atlas::client::connect_to_provider(
            &mut atlas,
            "liaison",
            &self.provider_id,
            contract,
        )
        .await
        {
            Ok((id, channel)) => Ok((Some(id), channel)),
            Err(_) => {
                let channel =
                    tonic::transport::Endpoint::from_shared(self.fallback_endpoint.clone())
                        .map_err(|e| {
                            Status::unavailable(format!("invalid Keystone endpoint: {e}"))
                        })?
                        .connect()
                        .await
                        .map_err(|e| Status::unavailable(format!("connect Keystone: {e}")))?;
                Ok((None, channel))
            }
        }
    }

    async fn disconnect(&self, channel_id: Option<String>) {
        if let Some(id) = channel_id {
            let mut atlas = self.atlas.lock().await.clone();
            if let Err(error) = atlas.disconnect_capability(&id).await {
                robonix_scribe::warn!("disconnect Keystone channel {id}: {error:#}");
            }
        }
    }

    /// Resolve an opaque login session to the canonical account.
    pub async fn resolve_session(&self, token: &str) -> Result<User, Status> {
        if token.is_empty() {
            return Err(Status::unauthenticated("login session is required"));
        }
        let (id, channel) = self.channel(GET_PROFILE_CONTRACT).await?;
        let response = RobonixSystemKeystoneGetProfileClient::new(channel)
            .get_profile(GetProfileRequest {
                session_token: token.to_string(),
            })
            .await;
        self.disconnect(id).await;
        response?
            .into_inner()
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
        let (id, channel) = self.channel(VERIFY_VOICE_CONTRACT).await?;
        let response = RobonixSystemKeystoneVerifyVoiceClient::new(channel)
            .verify_voice(VerifyVoiceRequest {
                session_token: token.to_string(),
                external_subject_id: external_subject_id.to_string(),
                confidence,
            })
            .await;
        self.disconnect(id).await;
        response.map(|response| response.into_inner())
    }
}

fn normalize_endpoint(endpoint: String) -> String {
    if endpoint.starts_with("http://") || endpoint.starts_with("https://") {
        endpoint
    } else {
        format!("http://{endpoint}")
    }
}
