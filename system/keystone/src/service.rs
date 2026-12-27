// SPDX-License-Identifier: MulanPSL-2.0

use std::io::ErrorKind;
use std::path::PathBuf;
use std::sync::Arc;

use robonix_atlas::client::{AtlasClient, channel::ChannelContract};
use robonix_scribe::warn;
use std::time::Duration;
use tokio::sync::{Mutex, Notify, Semaphore};
use tonic::{Request, Response, Status};

use robonix_keystone::pb::contracts::{
    robonix_system_keystone_admin_create_user_server::RobonixSystemKeystoneAdminCreateUser,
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
    AdminCreateUserRequest, AdminCreateUserResponse, AdminDeleteUserRequest,
    AdminDeleteUserResponse, AdminResetVoiceprintRequest, AdminResetVoiceprintResponse,
    AdminUpdateUserRequest, AdminUpdateUserResponse, ChangePasswordRequest, ChangePasswordResponse,
    GetProfileRequest, GetProfileResponse, GetSystemConfigRequest, GetSystemConfigResponse,
    GetVoiceprintPreviewRequest, GetVoiceprintPreviewResponse, ListUsersRequest, ListUsersResponse,
    LoginRequest, LoginResponse, LogoutRequest, LogoutResponse, RegisterRequest, RegisterResponse,
    ReplaceVoiceprintRequest, ReplaceVoiceprintResponse, UnbindVoiceprintRequest,
    UnbindVoiceprintResponse, UpdateProfileRequest, UpdateProfileResponse,
    UpdateSystemConfigRequest, UpdateSystemConfigResponse, VerifyVoiceRequest, VerifyVoiceResponse,
};
use robonix_keystone::pb::voiceprint::{
    DeleteEnrolledRequest, EnrollRequest, ServiceVoiceprintDelete, ServiceVoiceprintEnroll,
};
use robonix_keystone::{AuthSession, KeystoneError, KeystoneStore, User};

/// Keystone gRPC handlers share the database and discover voiceprint services through Atlas.
#[derive(Clone)]
pub struct KeystoneService {
    /// SQLite connection shared by account and session requests.
    store: KeystoneStore,
    /// Limits concurrent blocking work, including Argon2's per-request memory use.
    store_slots: Arc<Semaphore>,
    /// Used to locate the configured voiceprint service.
    atlas: AtlasClient,
    /// Exact Voiceprint provider trusted for both enrollment and identification.
    voiceprint_provider: String,
    /// Keep recovery from undoing a replacement still awaiting its provider.
    voiceprint_write: Arc<Mutex<()>>,
    /// Wake the cleanup task as soon as account deletion or unbinding commits.
    voiceprint_changed: Arc<Notify>,
    /// One-time credentials to remove after the administrator changes the password.
    bootstrap_credentials_file: PathBuf,
}

impl KeystoneService {
    pub fn new(
        store: KeystoneStore,
        atlas: AtlasClient,
        bootstrap_credentials_file: PathBuf,
    ) -> Self {
        Self {
            store,
            store_slots: Arc::new(Semaphore::new(2)),
            atlas,
            bootstrap_credentials_file,
            voiceprint_provider: std::env::var("ROBONIX_VOICEPRINT_PROVIDER_ID")
                .unwrap_or_else(|_| "voiceprint".into()),
            voiceprint_write: Arc::new(Mutex::new(())),
            voiceprint_changed: Arc::new(Notify::new()),
        }
    }

    async fn with_store<T: Send + 'static>(
        &self,
        operation: impl FnOnce(&KeystoneStore) -> Result<T, KeystoneError> + Send + 'static,
    ) -> Result<T, Status> {
        let permit = self
            .store_slots
            .clone()
            .acquire_owned()
            .await
            .map_err(|_| Status::unavailable("Keystone store is closed"))?;
        let store = self.store.clone();
        tokio::task::spawn_blocking(move || {
            let _permit = permit;
            operation(&store)
        })
        .await
        .map_err(|error| Status::internal(format!("Keystone store task failed: {error}")))?
        .map_err(status)
    }

    async fn authenticate(&self, token: &str) -> Result<User, Status> {
        let token = token.to_owned();
        self.with_store(move |store| store.authenticate(&token))
            .await
    }

    async fn voiceprint_rpc<C: ChannelContract>(
        &self,
        provider: &str,
        input: C::Input,
    ) -> Result<C::Output, Status> {
        if provider != self.voiceprint_provider {
            return Err(Status::failed_precondition(
                "Voiceprint binding belongs to a different provider",
            ));
        }
        let control_timeout = Duration::from_secs(2);
        let channel = tokio::time::timeout(
            control_timeout,
            self.atlas
                .connect_channel::<C>("keystone", provider, C::ID, C::TRANSPORT),
        )
        .await
        .map_err(|_| Status::deadline_exceeded("connect Voiceprint timed out"))?
        .map_err(|error| Status::unavailable(format!("connect Voiceprint: {error:#}")))?;

        // If the inbound RPC is cancelled, close the Channel while its call is active.
        let (mut reply, response) = tokio::sync::oneshot::channel();
        tokio::spawn(async move {
            let timeout = Duration::from_secs(15);
            let mut request = Request::new(());
            request.set_timeout(timeout);
            let result = tokio::select! {
                _ = reply.closed() => None,
                result = tokio::time::timeout(
                    timeout,
                    channel.call_with_metadata(input, request.into_parts().0),
                ) => Some(result),
            };
            if let Err(error) = channel.close_with_timeout(control_timeout).await {
                warn!("close Voiceprint channel: {error:#}");
            }
            if let Some(result) = result {
                let _ = reply.send(result);
            }
        });
        response
            .await
            .map_err(|error| Status::internal(format!("Voiceprint task failed: {error}")))?
            .map_err(|_| Status::deadline_exceeded("Voiceprint RPC timed out"))?
            .map_err(|error| match error.downcast::<Status>() {
                Ok(status) => status,
                Err(error) => Status::unavailable(format!("Voiceprint RPC failed: {error:#}")),
            })
    }

    async fn enroll(
        &self,
        provider: &str,
        input: EnrollRequest,
    ) -> Result<robonix_keystone::pb::voiceprint::EnrollResponse, Status> {
        self.voiceprint_rpc::<ServiceVoiceprintEnroll>(provider, input)
            .await
    }

    async fn reconcile_voiceprints(&self) {
        let ids = match self
            .with_store(|store| store.pending_voiceprint_ids())
            .await
        {
            Ok(ids) => ids,
            Err(error) => {
                warn!("read pending Voiceprint changes: {error}");
                return;
            }
        };
        for (provider, subject) in ids {
            let _guard = self.voiceprint_write.lock().await;
            if let Err(error) = self.reconcile_voiceprint(provider, subject).await {
                warn!("retry pending Voiceprint change: {error}");
            }
        }
    }

    async fn reconcile_voiceprint(&self, provider: String, subject: String) -> Result<(), Status> {
        let Some(pending) = self
            .with_store(move |store| store.pending_voiceprint(provider, subject))
            .await?
        else {
            return Ok(());
        };
        let provider = pending.provider_id;
        let subject = pending.subject_id;
        if let Some((name, previous)) = pending.previous {
            let response = self
                .enroll(
                    &provider,
                    EnrollRequest {
                        user_id: subject.clone(),
                        user_name: name,
                        audio_data: previous.audio_data,
                        encoding: "pcm_s16le".into(),
                        sample_rate_hz: previous.sample_rate_hz,
                        replace_existing: true,
                    },
                )
                .await?;
            if !response.success {
                return Err(Status::failed_precondition(response.error));
            }
        } else {
            let input = DeleteEnrolledRequest {
                user_id: subject.clone(),
            };
            let response = self
                .voiceprint_rpc::<ServiceVoiceprintDelete>(&provider, input)
                .await?;
            if !response.success {
                return Err(Status::failed_precondition(response.error));
            }
        }
        self.with_store(move |store| store.finish_voiceprint(&provider, &subject))
            .await
    }

    pub async fn recover_voiceprints(&self) {
        let mut timer = tokio::time::interval(Duration::from_secs(10));
        timer.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            tokio::select! {
                _ = timer.tick() => {},
                _ = self.voiceprint_changed.notified() => {},
            }
            self.reconcile_voiceprints().await;
        }
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneRegister for KeystoneService {
    async fn register(
        &self,
        request: Request<RegisterRequest>,
    ) -> Result<Response<RegisterResponse>, Status> {
        let input = request.into_inner();
        let session = self
            .with_store(move |store| {
                store.register(
                    &input.username,
                    &input.display_name,
                    &input.email,
                    &input.password,
                )
            })
            .await?;
        Ok(Response::new(auth_register_response(session)))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneLogin for KeystoneService {
    async fn login(
        &self,
        request: Request<LoginRequest>,
    ) -> Result<Response<LoginResponse>, Status> {
        let input = request.into_inner();
        let session = self
            .with_store(move |store| store.login(&input.username, &input.password))
            .await?;
        Ok(Response::new(auth_login_response(session)))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneLogout for KeystoneService {
    async fn logout(
        &self,
        request: Request<LogoutRequest>,
    ) -> Result<Response<LogoutResponse>, Status> {
        let input = request.into_inner();
        self.with_store(move |store| store.logout(&input.session_token))
            .await?;
        Ok(Response::new(LogoutResponse {}))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneGetProfile for KeystoneService {
    async fn get_profile(
        &self,
        request: Request<GetProfileRequest>,
    ) -> Result<Response<GetProfileResponse>, Status> {
        let user = self
            .authenticate(&request.into_inner().session_token)
            .await?;
        Ok(Response::new(GetProfileResponse {
            user: Some(user_message(user)),
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneUpdateProfile for KeystoneService {
    async fn update_profile(
        &self,
        request: Request<UpdateProfileRequest>,
    ) -> Result<Response<UpdateProfileResponse>, Status> {
        let input = request.into_inner();
        let user = self
            .with_store(move |store| {
                store.update_profile(&input.session_token, &input.display_name, &input.email)
            })
            .await?;
        Ok(Response::new(UpdateProfileResponse {
            user: Some(user_message(user)),
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneChangePassword for KeystoneService {
    async fn change_password(
        &self,
        request: Request<ChangePasswordRequest>,
    ) -> Result<Response<ChangePasswordResponse>, Status> {
        let input = request.into_inner();
        let path = self.bootstrap_credentials_file.clone();
        self.with_store(move |store| {
            let bootstrap_password_changed = store.change_password(
                &input.session_token,
                &input.current_password,
                &input.new_password,
            )?;
            if bootstrap_password_changed
                && let Err(error) = std::fs::remove_file(&path)
                && error.kind() != ErrorKind::NotFound
            {
                warn!(
                    "remove bootstrap credentials '{}' failed: {error}",
                    path.display()
                );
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
        let input = request.into_inner();
        let users = self
            .with_store(move |store| store.list_users(&input.session_token))
            .await?;
        Ok(Response::new(ListUsersResponse {
            users: users.into_iter().map(user_message).collect(),
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneAdminCreateUser for KeystoneService {
    async fn admin_create_user(
        &self,
        request: Request<AdminCreateUserRequest>,
    ) -> Result<Response<AdminCreateUserResponse>, Status> {
        let input = request.into_inner();
        let user = self
            .with_store(move |store| {
                store.admin_create_user(
                    &input.session_token,
                    &input.username,
                    &input.display_name,
                    &input.email,
                    &input.password,
                    &input.roles,
                    input.enabled,
                    input.password_change_required,
                )
            })
            .await?;
        Ok(Response::new(AdminCreateUserResponse {
            user: Some(user_message(user)),
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneAdminUpdateUser for KeystoneService {
    async fn admin_update_user(
        &self,
        request: Request<AdminUpdateUserRequest>,
    ) -> Result<Response<AdminUpdateUserResponse>, Status> {
        let input = request.into_inner();
        let user = self
            .with_store(move |store| {
                store.admin_update_user(
                    &input.session_token,
                    &input.target_user_id,
                    input.enabled,
                    &input.roles,
                    input.voice_guard_enabled,
                )
            })
            .await?;
        Ok(Response::new(AdminUpdateUserResponse {
            user: Some(user_message(user)),
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneAdminDeleteUser for KeystoneService {
    async fn admin_delete_user(
        &self,
        request: Request<AdminDeleteUserRequest>,
    ) -> Result<Response<AdminDeleteUserResponse>, Status> {
        let input = request.into_inner();
        let _guard = self.voiceprint_write.lock().await;
        self.with_store(move |store| {
            store.admin_delete_user(&input.session_token, &input.target_user_id)
        })
        .await?;
        self.voiceprint_changed.notify_one();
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
        if !input.voiceprint_provider_id.is_empty()
            && input.voiceprint_provider_id != self.voiceprint_provider
        {
            return Err(Status::invalid_argument(
                "voiceprint_provider_id must match the configured Voiceprint provider",
            ));
        }
        let guard = self.voiceprint_write.clone().lock_owned().await;
        let service = self.clone();
        // Finish recording the provider's answer even if the requesting client disconnects.
        let user = tokio::spawn(async move {
            let _guard = guard;
            let provider = service.voiceprint_provider.clone();
            let token = input.session_token.clone();
            let (user, subject) = service
                .with_store(move |store| store.prepare_voiceprint(&token, &provider))
                .await?;
            let response = service
                .enroll(
                    &service.voiceprint_provider,
                    EnrollRequest {
                        user_id: subject.clone(),
                        user_name: user.display_name,
                        audio_data: input.audio_data.clone(),
                        encoding: "pcm_s16le".into(),
                        sample_rate_hz,
                        replace_existing: user.voiceprint_enrolled,
                    },
                )
                .await?;
            let provider = service.voiceprint_provider.clone();
            if !response.success {
                service
                    .with_store(move |store| store.finish_voiceprint(&provider, &subject))
                    .await?;
                return Err(Status::failed_precondition(format!(
                    "Voiceprint enrollment failed: {}",
                    response.error
                )));
            }
            service
                .with_store(move |store| {
                    store.replace_voiceprint_on(
                        &input.session_token,
                        &provider,
                        &subject,
                        &input.audio_data,
                        sample_rate_hz,
                    )
                })
                .await
        })
        .await
        .map_err(|e| Status::internal(format!("Voiceprint replacement interrupted: {e}")))??;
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
            .with_store(move |store| store.voiceprint_preview(&input.session_token))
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
        let _guard = self.voiceprint_write.lock().await;
        let user = self
            .with_store(move |store| store.unbind_voiceprint(&input.session_token))
            .await?;
        self.voiceprint_changed.notify_one();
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
        let _guard = self.voiceprint_write.lock().await;
        let user = self
            .with_store(move |store| {
                store.admin_reset_voiceprint(&input.session_token, &input.target_user_id)
            })
            .await?;
        self.voiceprint_changed.notify_one();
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
        let provider = self.voiceprint_provider.clone();
        let (user, verified) = self
            .with_store(move |store| {
                store.verify_voice_on(
                    &input.session_token,
                    &provider,
                    &input.external_subject_id,
                    input.confidence,
                )
            })
            .await?;
        Ok(Response::new(VerifyVoiceResponse {
            user: Some(user_message(user)),
            verified,
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneGetSystemConfig for KeystoneService {
    async fn get_system_config(
        &self,
        request: Request<GetSystemConfigRequest>,
    ) -> Result<Response<GetSystemConfigResponse>, Status> {
        let input = request.into_inner();
        let signup_enabled = self
            .with_store(move |store| {
                store.authenticate(&input.session_token)?;
                store.signup_enabled()
            })
            .await?;
        Ok(Response::new(GetSystemConfigResponse { signup_enabled }))
    }
}

#[tonic::async_trait]
impl RobonixSystemKeystoneUpdateSystemConfig for KeystoneService {
    async fn update_system_config(
        &self,
        request: Request<UpdateSystemConfigRequest>,
    ) -> Result<Response<UpdateSystemConfigResponse>, Status> {
        let input = request.into_inner();
        let signup_enabled = self
            .with_store(move |store| {
                store.set_signup_enabled(&input.session_token, input.signup_enabled)
            })
            .await?;
        Ok(Response::new(UpdateSystemConfigResponse { signup_enabled }))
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
        KeystoneError::VoiceprintRecoveryUnavailable(_) | KeystoneError::PasswordChangeRequired => {
            Status::failed_precondition(error.to_string())
        }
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

#[cfg(test)]
mod tests {
    use super::*;
    use robonix_atlas::{
        pb,
        service::{AtlasRegistry, AtlasService},
    };
    use robonix_keystone::pb::contracts::{
        robonix_service_voiceprint_delete_server::{
            RobonixServiceVoiceprintDelete, RobonixServiceVoiceprintDeleteServer,
        },
        robonix_service_voiceprint_enroll_server::{
            RobonixServiceVoiceprintEnroll, RobonixServiceVoiceprintEnrollServer,
        },
    };
    use robonix_keystone::pb::voiceprint::{DeleteEnrolledResponse, EnrollResponse};
    use tokio_stream::wrappers::TcpListenerStream;

    /// Records the sample accepted by the provider across independent RPCs.
    #[derive(Default, Clone)]
    struct Voiceprint {
        /// First PCM byte distinguishes old, new, and rejected samples in the fixture.
        sample: Arc<Mutex<Option<u8>>>,
    }

    #[tonic::async_trait]
    impl RobonixServiceVoiceprintEnroll for Voiceprint {
        async fn enroll(
            &self,
            input: Request<EnrollRequest>,
        ) -> Result<Response<EnrollResponse>, Status> {
            let input = input.into_inner();
            let mut sample = self.sample.lock().await;
            if input.audio_data[0] == 2 || (sample.is_some() && !input.replace_existing) {
                return Ok(Response::new(EnrollResponse {
                    success: false,
                    error: "duplicate".into(),
                }));
            }
            *sample = Some(input.audio_data[0]);
            if *sample == Some(3) {
                return Err(Status::unavailable("lost enrollment response"));
            }
            Ok(Response::new(EnrollResponse {
                success: true,
                error: String::new(),
            }))
        }
    }

    #[tonic::async_trait]
    impl RobonixServiceVoiceprintDelete for Voiceprint {
        async fn delete_enrolled(
            &self,
            _: Request<DeleteEnrolledRequest>,
        ) -> Result<Response<DeleteEnrolledResponse>, Status> {
            self.sample.lock().await.take();
            Ok(Response::new(DeleteEnrolledResponse {
                success: true,
                error: String::new(),
            }))
        }
    }

    #[tokio::test]
    async fn voiceprint_handlers_preserve_and_recover_committed_enrollments() {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let endpoint = listener.local_addr().unwrap().to_string();
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../capabilities");
        let contracts =
            robonix_atlas::contract_registry::ContractRegistry::load_from_capabilities_dir(&root)
                .expect("load test contracts");
        let registry = Arc::new(AtlasRegistry::with_contracts(contracts));
        let provider = Voiceprint::default();
        let grpc = tokio::spawn(
            tonic::transport::Server::builder()
                .add_service(pb::atlas_server::AtlasServer::new(AtlasService::new(
                    registry.clone(),
                )))
                .add_service(RobonixServiceVoiceprintEnrollServer::new(provider.clone()))
                .add_service(RobonixServiceVoiceprintDeleteServer::new(provider.clone()))
                .serve_with_incoming(TcpListenerStream::new(listener)),
        );
        let mut atlas = AtlasClient::connect(&endpoint).await.unwrap();
        atlas
            .register_service("trusted", "robonix/service/voiceprint", "")
            .await
            .unwrap();
        for (contract, service, method) in [
            (
                ServiceVoiceprintEnroll::ID,
                ServiceVoiceprintEnroll::SERVICE,
                ServiceVoiceprintEnroll::METHOD,
            ),
            (
                ServiceVoiceprintDelete::ID,
                ServiceVoiceprintDelete::SERVICE,
                ServiceVoiceprintDelete::METHOD,
            ),
        ] {
            atlas
                .declare_capability(
                    "trusted",
                    contract,
                    pb::Transport::Grpc,
                    &endpoint,
                    robonix_atlas::client::grpc_params("", service, method),
                )
                .await
                .unwrap();
        }
        let data = tempfile::tempdir().unwrap();
        let db = data.path().join("keystone.db");
        let store = KeystoneStore::open(&db, 0.25).unwrap();
        store
            .bootstrap_admin("admin", "Admin", "", "password1", false, None)
            .unwrap();
        let admin = store.login("admin", "password1").unwrap();
        let mut service = KeystoneService::new(store, atlas.clone(), data.path().join("bootstrap"));
        service.voiceprint_provider = "trusted".into();
        let replace = |value| {
            Request::new(ReplaceVoiceprintRequest {
                audio_data: vec![value; 3200],
                session_token: admin.token.clone(),
                sample_rate_hz: 16000,
                voiceprint_provider_id: String::new(),
            })
        };
        let mut untrusted = replace(1).into_inner();
        untrusted.voiceprint_provider_id = "other".into();
        assert_eq!(
            service
                .replace_voiceprint(Request::new(untrusted))
                .await
                .unwrap_err()
                .code(),
            tonic::Code::InvalidArgument
        );
        service.replace_voiceprint(replace(1)).await.unwrap();
        service
            .store
            .admin_update_user(
                &admin.token,
                &admin.user.user_id,
                true,
                &admin.user.roles,
                true,
            )
            .unwrap();
        let verify = || {
            Request::new(VerifyVoiceRequest {
                session_token: admin.token.clone(),
                external_subject_id: admin.user.user_id.clone(),
                confidence: 1.0,
            })
        };
        assert!(
            service
                .verify_voice(verify())
                .await
                .unwrap()
                .into_inner()
                .verified
        );
        assert_eq!(
            service
                .admin_delete_user(Request::new(AdminDeleteUserRequest {
                    session_token: admin.token.clone(),
                    target_user_id: admin.user.user_id.clone()
                }))
                .await
                .unwrap_err()
                .code(),
            tonic::Code::PermissionDenied
        );
        assert_eq!(
            service
                .replace_voiceprint(replace(2))
                .await
                .unwrap_err()
                .code(),
            tonic::Code::FailedPrecondition
        );
        service.reconcile_voiceprints().await;
        assert_eq!(*provider.sample.lock().await, Some(1));
        assert_eq!(
            service
                .replace_voiceprint(replace(3))
                .await
                .unwrap_err()
                .code(),
            tonic::Code::Unavailable
        );
        assert_eq!(*provider.sample.lock().await, Some(3));
        assert_eq!(
            service.verify_voice(verify()).await.unwrap_err().code(),
            tonic::Code::Unauthenticated
        );
        drop(service);
        let mut service = KeystoneService::new(
            KeystoneStore::open(db, 0.25).unwrap(),
            atlas,
            data.path().join("bootstrap"),
        );
        service.voiceprint_provider = "trusted".into();
        service.reconcile_voiceprints().await;
        assert_eq!(*provider.sample.lock().await, Some(1));
        assert!(
            service
                .verify_voice(verify())
                .await
                .unwrap()
                .into_inner()
                .verified
        );
        let (first, second) = tokio::join!(
            service.replace_voiceprint(replace(4)),
            service.replace_voiceprint(replace(5))
        );
        first.unwrap();
        second.unwrap();
        let accepted = provider.sample.lock().await.unwrap();
        assert!([4, 5].contains(&accepted));
        assert_eq!(
            service
                .store
                .voiceprint_preview(&admin.token)
                .unwrap()
                .unwrap()
                .audio_data,
            vec![accepted; 3200]
        );
        service
            .unbind_voiceprint(Request::new(UnbindVoiceprintRequest {
                session_token: admin.token,
            }))
            .await
            .unwrap();
        service.reconcile_voiceprints().await;
        assert_eq!(*provider.sample.lock().await, None);
        let graph: serde_json::Value =
            serde_json::from_str(&registry.inspect_json().await.unwrap()).unwrap();
        assert!(graph["channels"].as_object().unwrap().is_empty());
        grpc.abort();
    }
}
