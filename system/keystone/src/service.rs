// SPDX-License-Identifier: MulanPSL-2.0

use std::io::ErrorKind;
use std::path::PathBuf;
use std::sync::Arc;

use robonix_atlas::client::AtlasClient;
use robonix_atlas::pb as atlas_pb;
use robonix_scribe::warn;
use tokio::sync::{Mutex, Semaphore};
use tonic::{Request, Response, Status};

use robonix_keystone::pb::contracts::{
    robonix_service_voiceprint_delete_client::RobonixServiceVoiceprintDeleteClient,
    robonix_service_voiceprint_enroll_client::RobonixServiceVoiceprintEnrollClient,
    robonix_system_keystone_admin_delete_user_server::RobonixSystemKeystoneAdminDeleteUser,
    robonix_system_keystone_admin_reset_voiceprint_server::RobonixSystemKeystoneAdminResetVoiceprint,
    robonix_system_keystone_admin_update_user_server::RobonixSystemKeystoneAdminUpdateUser,
    robonix_system_keystone_change_password_server::RobonixSystemKeystoneChangePassword,
    robonix_system_keystone_get_profile_server::RobonixSystemKeystoneGetProfile,
    robonix_system_keystone_get_system_config_server::RobonixSystemKeystoneGetSystemConfig,
    robonix_system_keystone_get_voiceprint_preview_server::RobonixSystemKeystoneGetVoiceprintPreview,
    robonix_system_keystone_list_users_server::RobonixSystemKeystoneListUsers,
    robonix_system_keystone_login_server::RobonixSystemKeystoneLogin,
    robonix_system_keystone_logout_server::RobonixSystemKeystoneLogout,
    robonix_system_keystone_register_server::RobonixSystemKeystoneRegister,
    robonix_system_keystone_replace_voiceprint_server::RobonixSystemKeystoneReplaceVoiceprint,
    robonix_system_keystone_unbind_voiceprint_server::RobonixSystemKeystoneUnbindVoiceprint,
    robonix_system_keystone_update_profile_server::RobonixSystemKeystoneUpdateProfile,
    robonix_system_keystone_update_system_config_server::RobonixSystemKeystoneUpdateSystemConfig,
    robonix_system_keystone_verify_voice_server::RobonixSystemKeystoneVerifyVoice,
};
use robonix_keystone::pb::keystone::{
    AdminDeleteUserRequest, AdminDeleteUserResponse, AdminResetVoiceprintRequest,
    AdminResetVoiceprintResponse, AdminUpdateUserRequest, AdminUpdateUserResponse,
    ChangePasswordRequest, ChangePasswordResponse, GetProfileRequest, GetProfileResponse,
    GetSystemConfigRequest, GetSystemConfigResponse, GetVoiceprintPreviewRequest,
    GetVoiceprintPreviewResponse, ListUsersRequest, ListUsersResponse, LoginRequest, LoginResponse,
    LogoutRequest, LogoutResponse, RegisterRequest, RegisterResponse, ReplaceVoiceprintRequest,
    ReplaceVoiceprintResponse, UnbindVoiceprintRequest, UnbindVoiceprintResponse,
    UpdateProfileRequest, UpdateProfileResponse, UpdateSystemConfigRequest,
    UpdateSystemConfigResponse, VerifyVoiceRequest, VerifyVoiceResponse,
};
use robonix_keystone::pb::voiceprint::{DeleteEnrolledRequest, EnrollRequest};
use robonix_keystone::{AuthSession, KeystoneError, KeystoneStore, User};

/// Account operation that must keep the external enrollment and SQLite binding consistent.
enum VoiceprintChange {
    Replace(Vec<u8>, u32),
    Unbind,
    Reset(String),
    Delete(String),
}

/// Keystone request handlers and the resources shared by concurrent requests.
#[derive(Clone)]
pub struct KeystoneService {
    /// SQLite account and session store.
    store: KeystoneStore,
    /// Limits the blocking work retained by concurrent requests.
    workers: Arc<Semaphore>,
    /// Serializes changes to an enrollment across SQLite and the voiceprint service.
    voice_changes: Arc<Mutex<()>>,
    /// Atlas connection used to resolve voiceprint operations.
    atlas: Arc<Mutex<AtlasClient>>,
    /// Removed when the bootstrap administrator rotates the generated password.
    bootstrap_credentials_file: Option<PathBuf>,
}

impl KeystoneService {
    pub fn new(
        store: KeystoneStore,
        atlas: Arc<Mutex<AtlasClient>>,
        bootstrap_credentials_file: Option<PathBuf>,
    ) -> Self {
        Self {
            store,
            workers: Arc::new(Semaphore::new(4)),
            voice_changes: Arc::default(),
            atlas,
            bootstrap_credentials_file,
        }
    }

    async fn query<T: Send + 'static>(
        &self,
        op: impl FnOnce(&KeystoneStore) -> Result<T, KeystoneError> + Send + 'static,
    ) -> Result<T, Status> {
        let permit = self
            .workers
            .clone()
            .acquire_owned()
            .await
            .expect("Keystone store stays open");
        let store = self.store.clone();
        tokio::task::spawn_blocking(move || {
            let _permit = permit;
            op(&store)
        })
        .await
        .map_err(|error| Status::internal(format!("Keystone worker: {error}")))?
        .map_err(status)
    }

    fn remove_bootstrap_credentials(&self) {
        let Some(path) = self.bootstrap_credentials_file.as_deref() else {
            return;
        };
        match std::fs::remove_file(path) {
            Ok(()) => {}
            Err(error) if error.kind() == ErrorKind::NotFound => {}
            Err(error) => warn!(
                "remove bootstrap credentials '{}' failed: {error}",
                path.display()
            ),
        }
    }

    async fn voiceprint_provider(&self, requested: &str) -> Result<String, Status> {
        let mut atlas = self.atlas.lock().await.clone();
        let contract = "robonix/service/voiceprint/enroll";
        let transport = atlas_pb::Transport::Grpc;
        let providers = atlas
            .query_capabilities("", contract, transport)
            .await
            .map_err(|error| Status::unavailable(format!("query Atlas: {error:#}")))?;
        let mut matches = providers.iter().filter(|p| {
            (requested.is_empty() || p.id == requested || p.namespace == requested)
                && p.capabilities
                    .iter()
                    .any(|c| c.contract_id == contract && c.transport == transport as i32)
        });
        let provider = matches
            .next()
            .ok_or_else(|| Status::unavailable("Voiceprint provider unavailable"))?;
        if matches.next().is_some() {
            return Err(Status::failed_precondition(
                "select a single Voiceprint provider",
            ));
        }
        Ok(provider.id.clone())
    }

    async fn voiceprint_rpc<T, F: Future<Output = Result<T, Status>> + Send>(
        &self,
        contract_id: &str,
        provider_id: &str,
        rpc: impl FnOnce(String) -> F + Send,
    ) -> Result<T, Status> {
        let mut atlas = self.atlas.lock().await.clone();
        let transport = atlas_pb::Transport::Grpc;
        let (channel_id, endpoint, _) = atlas
            .connect_capability("keystone", provider_id, contract_id, transport)
            .await
            .map_err(|error| Status::unavailable(format!("connect capability: {error:#}")))?;
        let result = tokio::time::timeout(
            std::time::Duration::from_secs(30),
            rpc(normalize_endpoint(&endpoint)),
        )
        .await;
        if let Err(error) = atlas.disconnect_capability(&channel_id).await {
            warn!("release Voiceprint channel: {error:#}");
        }
        result.map_err(|_| Status::deadline_exceeded("Voiceprint request timed out"))?
    }

    async fn delete_external_voiceprint(
        &self,
        user_id: &str,
        provider_id: &str,
    ) -> Result<(), Status> {
        self.voiceprint_rpc(
            "robonix/service/voiceprint/delete",
            provider_id,
            |endpoint| async move {
                let response = RobonixServiceVoiceprintDeleteClient::connect(endpoint)
                    .await
                    .map_err(|error| Status::unavailable(format!("connect Voiceprint: {error}")))?
                    .delete_enrolled(DeleteEnrolledRequest {
                        user_id: user_id.to_owned(),
                    })
                    .await?
                    .into_inner();
                if response.success {
                    Ok(())
                } else {
                    Err(Status::failed_precondition(format!(
                        "Voiceprint deletion failed: {}",
                        response.error
                    )))
                }
            },
        )
        .await
    }

    async fn enroll_external(
        &self,
        provider_id: &str,
        user: &User,
        audio: &[u8],
        sample_rate_hz: u32,
    ) -> Result<(), Status> {
        self.voiceprint_rpc(
            "robonix/service/voiceprint/enroll",
            provider_id,
            |endpoint| async move {
                let response = RobonixServiceVoiceprintEnrollClient::connect(endpoint)
                    .await
                    .map_err(|error| Status::unavailable(format!("connect Voiceprint: {error}")))?
                    .enroll(EnrollRequest {
                        user_id: user.user_id.clone(),
                        user_name: user.display_name.clone(),
                        audio_data: audio.to_vec(),
                        encoding: "pcm_s16le".into(),
                        sample_rate_hz,
                    })
                    .await?
                    .into_inner();
                if response.success {
                    Ok(())
                } else {
                    Err(Status::failed_precondition(format!(
                        "Voiceprint enrollment failed: {}",
                        response.error
                    )))
                }
            },
        )
        .await
    }

    async fn change_voiceprint(
        &self,
        token: String,
        requested: &str,
        change: VoiceprintChange,
    ) -> Result<User, Status> {
        let service = self.clone();
        let guard = self.voice_changes.clone().lock_owned().await;
        let auth = token.clone();
        let (user, previous, change) = self
            .query(move |store| {
                let target = match &change {
                    VoiceprintChange::Reset(id) | VoiceprintChange::Delete(id) => Some(id.as_str()),
                    _ => None,
                };
                let (user, previous) = store.voiceprint_for_change(
                    &auth,
                    target,
                    matches!(change, VoiceprintChange::Delete(_)),
                )?;
                Ok((user, previous, change))
            })
            .await?;
        let replacing = matches!(change, VoiceprintChange::Replace(..));
        let mut provider = String::new();
        if user.voiceprint_enrolled || replacing {
            let original = previous
                .as_ref()
                .map(|p| p.provider_id.as_str())
                .unwrap_or("");
            if user.voiceprint_enrolled && original.is_empty() {
                return Err(Status::failed_precondition(
                    "the original Voiceprint provider is unknown; migrate the legacy binding before changing it",
                ));
            }
            provider = self
                .voiceprint_provider(if requested.is_empty() {
                    original
                } else {
                    requested
                })
                .await?;
            if !original.is_empty() && provider != original {
                return Err(Status::failed_precondition(
                    "unbind the voiceprint before changing its provider",
                ));
            }
        }
        // Complete the change even if the caller disconnects after the provider has accepted it.
        let work = async move {
            let _guard = guard;
            let old = previous;
            if user.voiceprint_enrolled
                && let Err(error) = service
                    .delete_external_voiceprint(&user.user_id, &provider)
                    .await
            {
                if error.code() != tonic::Code::FailedPrecondition
                    && let Some(old) = &old
                {
                    // A lost response leaves the remote outcome unknown. Deletion is idempotent.
                    service
                        .delete_external_voiceprint(&user.user_id, &provider)
                        .await?;
                    service
                        .restore_voiceprint(&provider, &user, old, &error)
                        .await?;
                }
                return Err(error);
            }

            if let VoiceprintChange::Replace(audio, hz) = &change
                && let Err(error) = service.enroll_external(&provider, &user, audio, *hz).await
            {
                if error.code() != tonic::Code::FailedPrecondition {
                    service
                        .delete_external_voiceprint(&user.user_id, &provider)
                        .await?;
                }
                if let Some(old) = &old {
                    service
                        .restore_voiceprint(&provider, &user, old, &error)
                        .await?;
                }
                return Err(error);
            }
            let target = user.clone();
            let owner = provider.clone();
            let result = service
                .query(move |store| match change {
                    VoiceprintChange::Replace(audio, hz) => {
                        store.replace_voiceprint_from(&token, &target.user_id, &audio, hz, &owner)
                    }
                    VoiceprintChange::Unbind => store.unbind_voiceprint(&token),
                    VoiceprintChange::Reset(id) => store.admin_reset_voiceprint(&token, &id),
                    VoiceprintChange::Delete(id) => {
                        store.admin_delete_user(&token, &id).map(|()| target)
                    }
                })
                .await;
            if let Err(error) = &result {
                if replacing {
                    service
                        .delete_external_voiceprint(&user.user_id, &provider)
                        .await?;
                }
                if let Some(old) = &old {
                    service
                        .restore_voiceprint(&provider, &user, old, error)
                        .await?;
                }
            }
            result
        };
        tokio::spawn(work)
            .await
            .map_err(|error| Status::internal(format!("Voiceprint worker: {error}")))?
    }

    async fn restore_voiceprint(
        &self,
        provider: &str,
        user: &User,
        previous: &robonix_keystone::VoiceprintPreview,
        cause: &Status,
    ) -> Result<(), Status> {
        self.enroll_external(
            provider,
            user,
            &previous.audio_data,
            previous.sample_rate_hz,
        )
        .await
        .map_err(|error| {
            Status::unavailable(format!(
                "{cause}; restoring the previous voiceprint failed: {error}"
            ))
        })
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneRegister for KeystoneService {
    async fn register(
        &self,
        request: Request<RegisterRequest>,
    ) -> Result<Response<RegisterResponse>, Status> {
        let input = request.into_inner();
        self.query(move |store| {
            store.register(
                &input.username,
                &input.display_name,
                &input.email,
                &input.password,
            )
        })
        .await
        .map(auth_register_response)
        .map(Response::new)
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneLogin for KeystoneService {
    async fn login(
        &self,
        request: Request<LoginRequest>,
    ) -> Result<Response<LoginResponse>, Status> {
        let input = request.into_inner();
        self.query(move |store| store.login(&input.username, &input.password))
            .await
            .map(auth_login_response)
            .map(Response::new)
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneLogout for KeystoneService {
    async fn logout(
        &self,
        request: Request<LogoutRequest>,
    ) -> Result<Response<LogoutResponse>, Status> {
        self.query(move |store| store.logout(&request.into_inner().session_token))
            .await
            .map(|()| Response::new(LogoutResponse {}))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneGetProfile for KeystoneService {
    async fn get_profile(
        &self,
        request: Request<GetProfileRequest>,
    ) -> Result<Response<GetProfileResponse>, Status> {
        self.query(move |store| store.authenticate(&request.into_inner().session_token))
            .await
            .map(|user| GetProfileResponse {
                user: Some(user_message(user)),
            })
            .map(Response::new)
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneUpdateProfile for KeystoneService {
    async fn update_profile(
        &self,
        request: Request<UpdateProfileRequest>,
    ) -> Result<Response<UpdateProfileResponse>, Status> {
        let input = request.into_inner();
        self.query(move |store| {
            store.update_profile(&input.session_token, &input.display_name, &input.email)
        })
        .await
        .map(|user| UpdateProfileResponse {
            user: Some(user_message(user)),
        })
        .map(Response::new)
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneChangePassword for KeystoneService {
    async fn change_password(
        &self,
        request: Request<ChangePasswordRequest>,
    ) -> Result<Response<ChangePasswordResponse>, Status> {
        let input = request.into_inner();
        let service = self.clone();
        self.query(move |store| {
            if store.change_password(
                &input.session_token,
                &input.current_password,
                &input.new_password,
            )? {
                service.remove_bootstrap_credentials();
            }
            Ok(())
        })
        .await?;
        Ok(Response::new(ChangePasswordResponse {}))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneListUsers for KeystoneService {
    async fn list_users(
        &self,
        request: Request<ListUsersRequest>,
    ) -> Result<Response<ListUsersResponse>, Status> {
        self.query(move |store| store.list_users(&request.into_inner().session_token))
            .await
            .map(|users| ListUsersResponse {
                users: users.into_iter().map(user_message).collect(),
            })
            .map(Response::new)
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneAdminUpdateUser for KeystoneService {
    async fn admin_update_user(
        &self,
        request: Request<AdminUpdateUserRequest>,
    ) -> Result<Response<AdminUpdateUserResponse>, Status> {
        let input = request.into_inner();
        let _guard = self.voice_changes.lock().await;
        self.query(move |store| {
            store.admin_update_user(
                &input.session_token,
                &input.target_user_id,
                input.enabled,
                &input.roles,
                input.voice_guard_enabled,
            )
        })
        .await
        .map(|user| AdminUpdateUserResponse {
            user: Some(user_message(user)),
        })
        .map(Response::new)
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneAdminDeleteUser for KeystoneService {
    async fn admin_delete_user(
        &self,
        request: Request<AdminDeleteUserRequest>,
    ) -> Result<Response<AdminDeleteUserResponse>, Status> {
        let input = request.into_inner();
        self.change_voiceprint(
            input.session_token,
            "",
            VoiceprintChange::Delete(input.target_user_id),
        )
        .await?;
        Ok(Response::new(AdminDeleteUserResponse {}))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneReplaceVoiceprint for KeystoneService {
    async fn replace_voiceprint(
        &self,
        request: Request<ReplaceVoiceprintRequest>,
    ) -> Result<Response<ReplaceVoiceprintResponse>, Status> {
        let input = request.into_inner();
        if input.audio_data.len() < 3_200 {
            return Err(Status::invalid_argument(
                "voiceprint sample must contain at least 0.1 seconds of 16 kHz PCM",
            ));
        }
        if input.audio_data.len() > 1_920_000 {
            return Err(Status::invalid_argument(
                "voiceprint sample must not exceed 60 seconds of 16 kHz PCM",
            ));
        }
        if !input.audio_data.len().is_multiple_of(2) {
            return Err(Status::invalid_argument(
                "voiceprint sample must contain complete signed 16-bit PCM frames",
            ));
        }
        let sample_rate_hz = if input.sample_rate_hz == 0 {
            16_000
        } else {
            input.sample_rate_hz
        };
        if !(8_000..=96_000).contains(&sample_rate_hz) {
            return Err(Status::invalid_argument(
                "voiceprint sample rate must be between 8000 and 96000 Hz",
            ));
        }
        let user = self
            .change_voiceprint(
                input.session_token,
                &input.voiceprint_provider_id,
                VoiceprintChange::Replace(input.audio_data, sample_rate_hz),
            )
            .await?;
        Ok(Response::new(ReplaceVoiceprintResponse {
            user: Some(user_message(user)),
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneGetVoiceprintPreview for KeystoneService {
    async fn get_voiceprint_preview(
        &self,
        request: Request<GetVoiceprintPreviewRequest>,
    ) -> Result<Response<GetVoiceprintPreviewResponse>, Status> {
        let input = request.into_inner();
        let preview = self
            .query(move |store| store.voiceprint_preview(&input.session_token))
            .await?;
        Ok(Response::new(match preview {
            Some(preview) => GetVoiceprintPreviewResponse {
                available: true,
                audio_data: preview.audio_data,
                sample_rate_hz: preview.sample_rate_hz,
                updated_at_ms: preview.updated_at_ms,
            },
            None => GetVoiceprintPreviewResponse {
                available: false,
                audio_data: Vec::new(),
                sample_rate_hz: 0,
                updated_at_ms: 0,
            },
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneUnbindVoiceprint for KeystoneService {
    async fn unbind_voiceprint(
        &self,
        request: Request<UnbindVoiceprintRequest>,
    ) -> Result<Response<UnbindVoiceprintResponse>, Status> {
        let input = request.into_inner();
        let user = self
            .change_voiceprint(input.session_token, "", VoiceprintChange::Unbind)
            .await?;
        Ok(Response::new(UnbindVoiceprintResponse {
            user: Some(user_message(user)),
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneAdminResetVoiceprint for KeystoneService {
    async fn admin_reset_voiceprint(
        &self,
        request: Request<AdminResetVoiceprintRequest>,
    ) -> Result<Response<AdminResetVoiceprintResponse>, Status> {
        let input = request.into_inner();
        let user = self
            .change_voiceprint(
                input.session_token,
                "",
                VoiceprintChange::Reset(input.target_user_id),
            )
            .await?;
        Ok(Response::new(AdminResetVoiceprintResponse {
            user: Some(user_message(user)),
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneVerifyVoice for KeystoneService {
    async fn verify_voice(
        &self,
        request: Request<VerifyVoiceRequest>,
    ) -> Result<Response<VerifyVoiceResponse>, Status> {
        let input = request.into_inner();
        self.query(move |store| {
            store.verify_voice(
                &input.session_token,
                &input.external_subject_id,
                input.confidence,
            )
        })
        .await
        .map(|(user, verified)| VerifyVoiceResponse {
            user: Some(user_message(user)),
            verified,
        })
        .map(Response::new)
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneGetSystemConfig for KeystoneService {
    async fn get_system_config(
        &self,
        request: Request<GetSystemConfigRequest>,
    ) -> Result<Response<GetSystemConfigResponse>, Status> {
        self.query(move |store| {
            store
                .authenticate(&request.into_inner().session_token)
                .and_then(|_| store.signup_enabled())
        })
        .await
        .map(|signup_enabled| GetSystemConfigResponse { signup_enabled })
        .map(Response::new)
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneUpdateSystemConfig for KeystoneService {
    async fn update_system_config(
        &self,
        request: Request<UpdateSystemConfigRequest>,
    ) -> Result<Response<UpdateSystemConfigResponse>, Status> {
        let input = request.into_inner();
        self.query(move |store| {
            store.set_signup_enabled(&input.session_token, input.signup_enabled)
        })
        .await
        .map(|signup_enabled| UpdateSystemConfigResponse { signup_enabled })
        .map(Response::new)
    }
}

fn auth_register_response(session: AuthSession) -> RegisterResponse {
    RegisterResponse {
        session_token: session.token,
        expires_at_ms: session.expires_at_ms,
        user: Some(user_message(session.user)),
    }
}

fn auth_login_response(session: AuthSession) -> LoginResponse {
    LoginResponse {
        session_token: session.token,
        expires_at_ms: session.expires_at_ms,
        user: Some(user_message(session.user)),
    }
}

fn user_message(user: User) -> robonix_keystone::pb::keystone::User {
    robonix_keystone::pb::keystone::User {
        user_id: user.user_id,
        username: user.username,
        display_name: user.display_name,
        email: user.email,
        enabled: user.enabled,
        roles: user.roles,
        voice_guard_enabled: user.voice_guard_enabled,
        voiceprint_enrolled: user.voiceprint_enrolled,
        password_change_required: user.password_change_required,
        created_at_ms: user.created_at_ms,
        updated_at_ms: user.updated_at_ms,
    }
}

fn status(error: KeystoneError) -> Status {
    match error {
        KeystoneError::AuthenticationFailed
        | KeystoneError::UserDisabled
        | KeystoneError::VoiceprintMismatch
        | KeystoneError::VoiceprintConfidenceLow => Status::unauthenticated(error.to_string()),
        KeystoneError::PasswordChangeRequired => Status::failed_precondition(error.to_string()),
        KeystoneError::AdminRequired | KeystoneError::LastAdmin => {
            Status::permission_denied(error.to_string())
        }
        KeystoneError::UserNotFound(_) => Status::not_found(error.to_string()),
        KeystoneError::UsernameExists | KeystoneError::VoiceprintAlreadyBound => {
            Status::already_exists(error.to_string())
        }
        KeystoneError::SignupDisabled => Status::failed_precondition(error.to_string()),
        KeystoneError::InvalidUsername
        | KeystoneError::InvalidDisplayName
        | KeystoneError::InvalidEmail
        | KeystoneError::WeakPassword
        | KeystoneError::InvalidRole(_)
        | KeystoneError::InvalidVoiceprintSubject
        | KeystoneError::InvalidVoiceThreshold => Status::invalid_argument(error.to_string()),
        KeystoneError::PasswordHash(_)
        | KeystoneError::LockPoisoned
        | KeystoneError::Io(_)
        | KeystoneError::Database(_) => Status::internal(error.to_string()),
    }
}

fn normalize_endpoint(endpoint: &str) -> String {
    let endpoint = endpoint.replace("localhost", "127.0.0.1");
    if endpoint.starts_with("http://") || endpoint.starts_with("https://") {
        endpoint
    } else {
        format!("http://{endpoint}")
    }
}
