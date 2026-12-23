// SPDX-License-Identifier: MulanPSL-2.0
// Robot-local voice mode orchestration. This module contains no speech
// algorithm: Audio provides PCM, Speech performs KWS/ASR/TTS, Voiceprint
// identifies the speaker, and Liaison only connects those capabilities.

use anyhow::{Context, Result, anyhow};
use rand::Rng;
use robonix_atlas::client::AtlasClient;
use robonix_scribe::{info, warn};
use serde::Deserialize;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Duration;
use tokio::sync::{Mutex, Notify, broadcast, mpsc, watch};
use tokio::task::JoinHandle;
use tokio_stream::{StreamExt, wrappers::ReceiverStream};

use crate::access::AccessControlConfig;
use crate::channel;
use crate::keystone_gateway::KeystoneGateway;
use crate::pb::audio::PrimitiveAudioMic;
use crate::pb::liaison::{GetHandsfreeStatusResponse, StartVoiceSessionRequest, VoiceEvent};
use crate::pb::speech::ServiceSpeechWakeWord;
use crate::voice::{self, KIND_ASR_FINAL};

/// Default acknowledgement phrases spoken after the user finishes a command.
///
/// Kept in sync with the speech service's `tts_warm_phrases` default so the
/// phrases are synthesized once at boot and played from cache immediately.
fn default_ack_text() -> Vec<String> {
    vec![
        "\u{6211}\u{5728}".to_string(),
        "\u{6211}\u{60f3}\u{60f3}".to_string(),
        "\u{7b49}\u{6211}\u{60f3}\u{4e00}\u{4e0b}".to_string(),
    ]
}

/// Accept either a single acknowledgement string or a list of phrases.
fn deserialize_ack_phrases<'de, D>(deserializer: D) -> std::result::Result<Vec<String>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    use serde::de::Error as _;

    match serde_json::Value::deserialize(deserializer)? {
        serde_json::Value::String(text) => Ok(vec![text]),
        serde_json::Value::Array(items) => items
            .into_iter()
            .map(|item| match item {
                serde_json::Value::String(text) => Ok(text),
                _ => Err(D::Error::custom("acknowledgement phrases must be strings")),
            })
            .collect(),
        _ => Err(D::Error::custom(
            "handsfree_ack_text must be a string or a list of strings",
        )),
    }
}

/// Wake-word configuration and the session used for the next captured turn.
#[derive(Clone, Deserialize)]
#[serde(default)]
pub struct HandsfreeConfig {
    /// Start listening at boot when the deployment permits anonymous voice.
    pub handsfree_enabled: bool,
    /// Phrases spoken once the user's utterance is transcribed and before the
    /// assistant's reply; one is chosen at random for each turn. A single
    /// string is accepted too.
    #[serde(
        default = "default_ack_text",
        deserialize_with = "deserialize_ack_phrases"
    )]
    pub handsfree_ack_text: Vec<String>,
    /// Audio primitive selected for wake-word input and voice capture.
    pub handsfree_mic_provider_id: String,
    /// Speech service used for recognition and synthesis.
    pub handsfree_speech_provider_id: String,
    /// Service that identifies the speaker when the account requires it.
    pub handsfree_voiceprint_provider_id: String,
    /// Audio primitive selected for acknowledgements and spoken replies.
    pub handsfree_speaker_provider_id: String,
    /// Pilot session id, suffixed with the account id in protected deployments.
    pub handsfree_session_id: String,
    /// Maximum microphone capture time for a single turn.
    pub handsfree_record_seconds: u32,
    /// Credential supplied by the operator who enabled handsfree.
    #[serde(skip)]
    pub session_token: String,
    /// Observations and tasks belonging to the current operator.
    #[serde(skip)]
    session: Arc<HandsfreeSession>,
}

impl Default for HandsfreeConfig {
    fn default() -> Self {
        Self {
            handsfree_enabled: false,
            handsfree_ack_text: default_ack_text(),
            handsfree_mic_provider_id: String::new(),
            handsfree_speech_provider_id: "speech".to_string(),
            handsfree_voiceprint_provider_id: "voiceprint".to_string(),
            handsfree_speaker_provider_id: String::new(),
            handsfree_session_id: "handsfree".to_string(),
            handsfree_record_seconds: 20,
            session_token: String::new(),
            session: Arc::default(),
        }
    }
}

/// Last wake-word and voice activity visible to this handsfree account.
#[derive(Default)]
struct RuntimeState {
    /// Current wake-word or voice capture phase.
    state: String,
    /// Most recent detected wake phrase.
    keyword: String,
    /// Chronos wall time of that wake phrase, in milliseconds.
    last_wake_ms: u64,
    /// Most recent final ASR result for this account.
    last_transcript: String,
    /// Most recent wake or voice failure.
    last_error: String,
}

/// One account's observations and turns. A switch drops its observers and capture.
struct HandsfreeSession {
    /// Keystone account, or None for the unprotected deployment.
    owner: Option<String>,
    /// Status retained for this account's current handsfree session.
    state: Mutex<RuntimeState>,
    /// Voice events visible to observers of this session.
    events: broadcast::Sender<VoiceEvent>,
    /// Stop captures and subscriptions when a different account takes over.
    retired: watch::Sender<bool>,
    /// Replies still running after microphone capture ended.
    active_turns: Mutex<Vec<JoinHandle<()>>>,
}

impl Default for HandsfreeSession {
    fn default() -> Self {
        Self {
            owner: None,
            state: Mutex::default(),
            events: broadcast::channel(256).0,
            retired: watch::channel(false).0,
            active_turns: Mutex::default(),
        }
    }
}

impl HandsfreeConfig {
    fn session_id(&self) -> String {
        match &self.session.owner {
            Some(owner) => format!("{}-{owner}", self.handsfree_session_id),
            None => self.handsfree_session_id.clone(),
        }
    }

    /// Pick one non-blank acknowledgement phrase for this turn.
    fn ack_phrase(&self) -> Option<&str> {
        let phrases: Vec<&str> = self
            .handsfree_ack_text
            .iter()
            .map(|phrase| phrase.trim())
            .filter(|phrase| !phrase.is_empty())
            .collect();
        if phrases.is_empty() {
            return None;
        }
        let index = rand::rng().random_range(0..phrases.len());
        Some(phrases[index])
    }
}

/// Owns the robot's wake-word loop and the account configured to receive its turns.
pub struct HandsfreeController {
    /// Whether the loop may listen for a wake word.
    enabled: AtomicBool,
    /// Explicit voice captures temporarily taking microphone ownership.
    suspended: AtomicUsize,
    /// Selected devices and the current account's session.
    config: Mutex<HandsfreeConfig>,
    /// Wakes the loop when configuration or microphone ownership changes.
    changed: Notify,
    /// Registry used to resolve audio and speech capabilities.
    atlas: Arc<Mutex<AtlasClient>>,
    /// Voice access rules used in deployments without Keystone.
    access: Arc<AccessControlConfig>,
    /// Account service used to authenticate each protected capture.
    keystone: Arc<KeystoneGateway>,
}

impl HandsfreeController {
    pub fn new(
        mut config: HandsfreeConfig,
        atlas: Arc<Mutex<AtlasClient>>,
        access: Arc<AccessControlConfig>,
        keystone: Arc<KeystoneGateway>,
    ) -> Arc<Self> {
        let enabled = config.handsfree_enabled
            && !config.handsfree_mic_provider_id.is_empty()
            && !config.handsfree_speaker_provider_id.is_empty();
        config.session = Arc::new(HandsfreeSession {
            state: Mutex::new(RuntimeState {
                state: if enabled { "starting" } else { "disabled" }.into(),
                ..Default::default()
            }),
            ..Default::default()
        });
        Arc::new(Self {
            enabled: AtomicBool::new(enabled),
            suspended: AtomicUsize::new(0),
            config: Mutex::new(config),
            changed: Notify::new(),
            atlas,
            access,
            keystone,
        })
    }

    pub fn spawn(self: &Arc<Self>) {
        let controller = Arc::clone(self);
        tokio::spawn(async move { controller.run().await });
    }

    pub async fn set_enabled(
        &self,
        enabled: bool,
        mic_provider_id: String,
        speaker_provider_id: String,
        session_token: String,
        owner: Option<String>,
    ) -> Result<&'static str, tonic::Status> {
        let mut current = self.config.lock().await;
        if current.session.owner.is_some() && owner.is_none() {
            return Err(tonic::Status::permission_denied(
                "sign in to change this handsfree session",
            ));
        }
        let mut config = current.clone();
        if !mic_provider_id.trim().is_empty() {
            config.handsfree_mic_provider_id = mic_provider_id;
        }
        if !speaker_provider_id.trim().is_empty() {
            config.handsfree_speaker_provider_id = speaker_provider_id;
        }
        if enabled {
            config.session_token = session_token;
        } else {
            config.session_token.clear();
        }
        if enabled
            && (config.handsfree_mic_provider_id.trim().is_empty()
                || config.handsfree_speaker_provider_id.trim().is_empty())
        {
            return Err(tonic::Status::invalid_argument(
                "select both an input and an output audio primitive before enabling hands-free mode",
            ));
        }
        let owner = owner.filter(|_| enabled);
        if config.session.owner != owner {
            config.session.retired.send_replace(true);
        }
        if !enabled || config.session.owner != owner {
            for turn in config.session.active_turns.lock().await.drain(..) {
                turn.abort();
            }
        }
        if config.session.owner != owner {
            config.session = Arc::new(HandsfreeSession {
                owner,
                ..Default::default()
            });
        }
        let state = if enabled { "starting" } else { "disabled" };
        config.session.set_state(state, None).await;
        *current = config;
        self.enabled.store(enabled, Ordering::Release);
        self.changed.notify_one();
        Ok(state)
    }

    pub async fn snapshot(
        &self,
        owner: Option<&str>,
    ) -> Result<GetHandsfreeStatusResponse, tonic::Status> {
        let config = self.config.lock().await;
        if config.session.owner.is_some() && config.session.owner.as_deref() != owner {
            return Err(tonic::Status::permission_denied(
                "handsfree belongs to another account",
            ));
        }
        let state = config.session.state.lock().await;
        Ok(GetHandsfreeStatusResponse {
            enabled: self.enabled.load(Ordering::Acquire),
            state: state.state.clone(),
            keyword: state.keyword.clone(),
            mic_provider_id: config.handsfree_mic_provider_id.clone(),
            speaker_provider_id: config.handsfree_speaker_provider_id.clone(),
            last_wake_ms: state.last_wake_ms,
            last_transcript: state.last_transcript.clone(),
            last_error: state.last_error.clone(),
        })
    }

    /// Pause only wake-word microphone ownership while an explicit voice
    /// capture is active.  Enabled state is preserved and listening resumes
    /// automatically at ASR final (or on any failed/disconnected capture).
    pub async fn suspend_capture(&self) {
        self.suspended.fetch_add(1, Ordering::AcqRel);
        self.config
            .lock()
            .await
            .session
            .set_state("suspended", None)
            .await;
        self.changed.notify_one();
    }

    pub async fn resume_capture(&self) {
        let mut current = self.suspended.load(Ordering::Acquire);
        while current > 0 {
            match self.suspended.compare_exchange_weak(
                current,
                current - 1,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => break,
                Err(actual) => current = actual,
            }
        }
        if self.suspended.load(Ordering::Acquire) == 0 {
            self.changed.notify_one();
        }
    }

    pub async fn subscribe_events(
        &self,
        owner: Option<&str>,
    ) -> Result<ReceiverStream<Result<VoiceEvent, tonic::Status>>, tonic::Status> {
        let config = self.config.lock().await;
        if config.session.owner.as_deref() != owner {
            return Err(tonic::Status::permission_denied(
                "enable handsfree for this account before subscribing",
            ));
        }
        Ok(config.session.subscribe_events())
    }

    async fn run(self: Arc<Self>) {
        loop {
            let config = self.config.lock().await.clone();
            let session = &config.session;
            if !self.enabled.load(Ordering::Acquire) {
                session.set_state("disabled", None).await;
                self.changed.notified().await;
                continue;
            }
            if self.suspended.load(Ordering::Acquire) > 0 {
                session.set_state("suspended", None).await;
                self.changed.notified().await;
                continue;
            }

            session.set_state("listening", None).await;
            let wait = self.wait_for_wake(&config);
            tokio::pin!(wait);
            let wake_result = tokio::select! {
                result = &mut wait => Some(result),
                _ = self.changed.notified() => None,
            };
            let Some(wake_result) = wake_result else {
                continue;
            };

            match wake_result {
                Ok(Some(keyword)) => {
                    let timestamp = match voice::now_ms() {
                        Ok(timestamp) => timestamp,
                        Err(error) => {
                            warn!("[liaison/handsfree] wake timestamp failed: {error}");
                            session.set_state("error", Some(error.to_string())).await;
                            tokio::time::sleep(Duration::from_secs(1)).await;
                            continue;
                        }
                    };
                    {
                        let mut state = session.state.lock().await;
                        state.state = "triggered".to_string();
                        state.keyword = keyword.clone();
                        state.last_wake_ms = timestamp;
                        state.last_error.clear();
                    }
                    info!("[liaison/handsfree] wake phrase detected: {keyword}");
                    let mut retired = session.retired.subscribe();
                    let outcome = tokio::select! {
                        biased;
                        _ = retired.wait_for(|closed| *closed) => continue,
                        turn = self.run_voice_turn(&config) => turn,
                    };
                    if let Err(error) = outcome {
                        let message = format!("{error:#}");
                        warn!("[liaison/handsfree] voice turn failed: {message}");
                        session.publish_error(&config.session_id(), &message).await;
                        session.set_state("error", Some(message)).await;
                        tokio::time::sleep(Duration::from_secs(1)).await;
                    }
                }
                Ok(None) => {
                    session.set_state("listening", None).await;
                    tokio::time::sleep(Duration::from_millis(200)).await;
                }
                Err(error) => {
                    let message = format!("{error:#}");
                    warn!("[liaison/handsfree] wake listener failed: {message}");
                    session.set_state("error", Some(message)).await;
                    tokio::time::sleep(Duration::from_secs(1)).await;
                }
            }
        }
    }

    async fn wait_for_wake(&self, config: &HandsfreeConfig) -> Result<Option<String>> {
        let wake = channel::connect::<ServiceSpeechWakeWord>(
            &self.atlas,
            &config.handsfree_speech_provider_id,
        )
        .await?;

        // The previous capture or wake stream can still be releasing the
        // exclusive microphone for a few tens of milliseconds. Retry briefly
        // instead of failing the listener and leaving a one-second gap with
        // no wake-word detection.
        let mut tries = 0;
        let (mic, mut mic_stream) = loop {
            let mic = channel::connect::<PrimitiveAudioMic>(
                &self.atlas,
                &config.handsfree_mic_provider_id,
            )
            .await?;
            match mic.call(()).await {
                Ok(stream) => break (mic, stream),
                Err(error) if channel::rejected_as_busy(&error) && tries < 10 => {
                    tries += 1;
                    tokio::time::sleep(Duration::from_millis(100)).await;
                }
                Err(error) => return Err(error.context("mic rpc failed")),
            }
        };
        let (tx, rx) = mpsc::channel(64);
        let pump = tokio::spawn(async move {
            while let Some(item) = mic_stream.next().await {
                let chunk = match item {
                    Ok(chunk) => chunk,
                    Err(error) => {
                        warn!("[liaison/handsfree] microphone stream failed: {error:#}");
                        break;
                    }
                };
                if tx.send(chunk).await.is_err() {
                    break;
                }
            }
        });
        let pump_abort = voice::AbortOnDrop(pump.abort_handle());
        let response = wake.call(Box::pin(ReceiverStream::new(rx))).await;
        drop(pump_abort);
        let response = response?;
        mic.close().await.context("close microphone channel")?;
        if !response.error.is_empty() {
            return Err(anyhow!(response.error));
        }
        Ok(response.detected.then_some(response.keyword))
    }

    async fn run_voice_turn(&self, config: &HandsfreeConfig) -> Result<()> {
        let session = &config.session;
        let session_id = config.session_id();
        let keystone = voice::authenticate(
            config.session.owner.as_ref().map(|_| &self.keystone),
            &config.session_token,
        )
        .await?;
        let is_steer = session.has_active_turn().await;
        // The robot has to go quiet while the user speaks, so the cancel
        // happens here — before the new recording starts — and not later in
        // the turn, where the mic would pick up the robot still talking.
        silence_robot_on_steer(is_steer, &self.atlas, &config.handsfree_speech_provider_id).await;
        session.set_state("in_voice", None).await;
        let request = StartVoiceSessionRequest {
            session_id: session_id.clone(),
            client_user_id: "voice:anyone".to_string(),
            record_seconds: config.handsfree_record_seconds,
            language: String::new(),
            tts_enabled: true,
            mic_node_id: config.handsfree_mic_provider_id.clone(),
            asr_node_id: config.handsfree_speech_provider_id.clone(),
            voiceprint_node_id: config.handsfree_voiceprint_provider_id.clone(),
            tts_node_id: config.handsfree_speech_provider_id.clone(),
            speaker_node_id: config.handsfree_speaker_provider_id.clone(),
            context_json: if is_steer {
                r#"{"client":"robot-handsfree","interaction_mode":"steer","steer":true,"barge_in":true,"handsfree":true}"#.to_string()
            } else {
                r#"{"client":"robot-handsfree","interaction_mode":"auto","barge_in":false,"handsfree":true}"#.to_string()
            },
            session_token: config.session_token.clone(),
        };
        let mut stream = voice::start_voice_session(
            request,
            Arc::clone(&self.atlas),
            Arc::clone(&self.access),
            keystone,
        )
        .await
        .map_err(|status| anyhow!(status.to_string()))?;
        while let Some(event) = stream.next().await {
            let event = event.map_err(|status| anyhow!(status.to_string()))?;
            if event.event_kind == KIND_ASR_FINAL {
                session.state.lock().await.last_transcript = event.text.clone();
            }
            session.publish(event.clone());
            if !event.error.is_empty() {
                return Err(anyhow!(event.error));
            }
            if event.event_kind == KIND_ASR_FINAL {
                // Recording ownership ends at ASR final, not when Pilot and
                // TTS eventually finish.  Continue relaying that turn in the
                // background and immediately restore wake-word listening so
                // the user can steer a long-running action.
                let mut turns = session.active_turns.lock().await;
                if *session.retired.borrow() {
                    return Ok(());
                }
                // The user has finished the command; acknowledge before the
                // turn's slow reasoning and reply so they know it was heard.
                // The phrase goes through the same speak broker as the reply,
                // so the reply queues behind it instead of racing it.
                if let Some(ack) = config.ack_phrase().map(str::to_owned) {
                    let atlas = Arc::clone(&self.atlas);
                    let speech_pin = config.handsfree_speech_provider_id.clone();
                    let speaker_pin = config.handsfree_speaker_provider_id.clone();
                    let ack_session_id = session_id.clone();
                    let ack_session = Arc::clone(session);
                    let handle = tokio::spawn(async move {
                        if let Err(error) = voice::play_prompt(
                            &atlas,
                            &speech_pin,
                            &speaker_pin,
                            &ack,
                            &ack_session_id,
                        )
                        .await
                        {
                            let message = format!("turn acknowledgement failed: {error:#}");
                            warn!("[liaison/handsfree] {message}");
                            ack_session.state.lock().await.last_error = message;
                        }
                    });
                    turns.push(handle);
                }
                let session = Arc::clone(session);
                let handle = tokio::spawn(async move {
                    while let Some(item) = stream.next().await {
                        match item {
                            Ok(event) => {
                                let failed = !event.error.is_empty();
                                session.publish(event.clone());
                                if failed {
                                    warn!(
                                        "[liaison/handsfree] background voice turn failed: {}",
                                        event.error
                                    );
                                    break;
                                }
                            }
                            Err(status) => {
                                session
                                    .publish_error(&session_id, &status.to_string())
                                    .await;
                                warn!(
                                    "[liaison/handsfree] background voice stream failed: {status}"
                                );
                                break;
                            }
                        }
                    }
                });
                turns.push(handle);
                if self.enabled.load(Ordering::Acquire) {
                    config.session.set_state("listening", None).await;
                }
                return Ok(());
            }
        }
        Err(anyhow!("voice session ended before ASR final"))
    }
}

impl HandsfreeSession {
    fn subscribe_events(&self) -> ReceiverStream<Result<VoiceEvent, tonic::Status>> {
        let mut source = self.events.subscribe();
        let mut retired = self.retired.subscribe();
        let (tx, rx) = mpsc::channel(64);
        tokio::spawn(async move {
            loop {
                let received = tokio::select! {
                    _ = tx.closed() => break,
                    _ = retired.wait_for(|closed| *closed) => break,
                    event = source.recv() => event,
                };
                match received {
                    Ok(event) => {
                        if tx.send(Ok(event)).await.is_err() {
                            break;
                        }
                    }
                    Err(broadcast::error::RecvError::Lagged(skipped)) => {
                        warn!("[liaison/handsfree] event observer lagged by {skipped} event(s)");
                    }
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
        });
        ReceiverStream::new(rx)
    }

    fn publish(&self, event: VoiceEvent) {
        // A disconnected UI must never block the robot-local interaction.
        let _ = self.events.send(event);
    }

    async fn publish_error(&self, session_id: &str, message: &str) {
        self.state.lock().await.last_error = message.to_string();
        match voice::event_error(session_id, message) {
            Ok(event) => self.publish(event),
            Err(status) => warn!("[liaison/handsfree] cannot timestamp error event: {status}"),
        }
    }

    async fn set_state(&self, value: &str, error: Option<String>) {
        let mut state = self.state.lock().await;
        state.state = value.to_string();
        if let Some(error) = error {
            state.last_error = error;
        }
    }

    async fn has_active_turn(&self) -> bool {
        let mut turns = self.active_turns.lock().await;
        turns.retain(|turn| !turn.is_finished());
        !turns.is_empty()
    }
}

/// Silence the robot if this wake is a steer.
///
/// A steer wake — a wake word while a turn is active — must silence the
/// robot: the narration the user is talking over belongs to the turn being
/// steered. An idle wake has nothing playing to cancel.
pub(crate) async fn silence_robot_on_steer(
    is_steer: bool,
    atlas: &Arc<Mutex<AtlasClient>>,
    speech_pin: &str,
) {
    if !is_steer {
        return;
    }
    if let Err(error) = voice::cancel_playback(atlas, speech_pin).await {
        warn!("[liaison/handsfree] playback cancel before steer turn failed: {error:#}");
    }
}

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;

    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../chronos/clock/tests/support/mod.rs"
    ));

    #[test]
    fn observers_survive_turn_errors_and_clock_outages() {
        run_case(
            "handsfree::tests::observers_survive_turn_errors_and_clock_outages",
            || {
                tokio::runtime::Builder::new_current_thread()
                    .enable_all()
                    .build()
                    .unwrap()
                    .block_on(async {
                        let session = HandsfreeSession::default();
                        let mut first = session.subscribe_events();
                        let mut second = session.subscribe_events();
                        session
                            .publish_error("failed-turn", "upstream unavailable")
                            .await;
                        for observer in [&mut first, &mut second] {
                            let event =
                                tokio::time::timeout(Duration::from_secs(2), observer.next())
                                    .await
                                    .unwrap()
                                    .unwrap()
                                    .unwrap();
                            assert_eq!(event.session_id, "failed-turn");
                            assert_eq!(event.error, "upstream unavailable");
                            assert!(event.timestamp_ms > 0);
                        }
                        mode(1);
                        session
                            .publish_error("clock-failed-turn", "original failure")
                            .await;
                        session.set_state("listening", None).await;
                        assert_eq!(session.state.lock().await.last_error, "original failure");
                        mode(0);
                        let recovered = VoiceEvent {
                            session_id: "next-turn".into(),
                            timestamp_ms: voice::now_ms().unwrap(),
                            ..Default::default()
                        };
                        session.publish(recovered.clone());
                        for observer in [&mut first, &mut second] {
                            let event =
                                tokio::time::timeout(Duration::from_secs(2), observer.next())
                                    .await
                                    .unwrap()
                                    .unwrap()
                                    .unwrap();
                            assert_eq!(event, recovered);
                        }
                    });
            },
        );
    }

    #[tokio::test]
    async fn switching_accounts_isolates_transcripts_and_closes_old_observers() {
        let reserved = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = reserved.local_addr().unwrap();
        drop(reserved);
        let server = tokio::spawn(robonix_atlas::service::serve_atlas(
            Arc::new(robonix_atlas::service::AtlasRegistry::default()),
            address,
        ));
        let atlas =
            AtlasClient::connect_with_retry(address.to_string(), 50, Duration::from_millis(10))
                .await
                .unwrap();
        let atlas = Arc::new(Mutex::new(atlas));
        let controller = HandsfreeController::new(
            HandsfreeConfig::default(),
            Arc::clone(&atlas),
            Arc::new(AccessControlConfig::from_env(false)),
            Arc::new(KeystoneGateway::new("127.0.0.1:0", atlas)),
        );

        controller
            .set_enabled(
                true,
                "mic".into(),
                "speaker".into(),
                "first-token".into(),
                Some("alice".into()),
            )
            .await
            .unwrap();
        let alice = controller.config.lock().await.clone();
        assert_eq!(alice.session_id(), "handsfree-alice");
        alice.session.state.lock().await.last_transcript = "Alice's request".into();
        assert_eq!(
            controller
                .snapshot(Some("alice"))
                .await
                .unwrap()
                .last_transcript,
            "Alice's request"
        );
        assert!(controller.snapshot(Some("bob")).await.is_err());
        assert!(controller.subscribe_events(Some("bob")).await.is_err());
        let mut observer = controller.subscribe_events(Some("alice")).await.unwrap();
        controller
            .set_enabled(
                true,
                "mic".into(),
                "speaker".into(),
                "second-token".into(),
                Some("bob".into()),
            )
            .await
            .unwrap();
        let bob = controller.config.lock().await.clone();
        assert_eq!(bob.session_id(), "handsfree-bob");
        assert!(
            controller
                .snapshot(Some("bob"))
                .await
                .unwrap()
                .last_transcript
                .is_empty()
        );
        let mut bob_events = controller.subscribe_events(Some("bob")).await.unwrap();
        let event = VoiceEvent {
            session_id: bob.session_id(),
            text: "Bob's request".into(),
            ..Default::default()
        };
        bob.session.publish(event.clone());
        assert_eq!(bob_events.next().await.unwrap().unwrap(), event);
        assert!(
            tokio::time::timeout(Duration::from_secs(2), observer.next())
                .await
                .unwrap()
                .is_none()
        );
        assert!(controller.snapshot(Some("alice")).await.is_err());
        server.abort();
    }
    #[test]
    fn acknowledgement_text_accepts_a_string_or_a_phrase_list() {
        let single: HandsfreeConfig =
            serde_json::from_str(r#"{"handsfree_ack_text":"我在"}"#).unwrap(); // i18n-ok: Mandarin acknowledgement fixture
        assert_eq!(single.handsfree_ack_text, vec!["我在"]); // i18n-ok: Mandarin acknowledgement fixture
        let many: HandsfreeConfig =
            serde_json::from_str(r#"{"handsfree_ack_text":["我在","我想想"]}"#).unwrap(); // i18n-ok: Mandarin acknowledgement fixture
        assert_eq!(many.handsfree_ack_text, vec!["我在", "我想想"]); // i18n-ok: Mandarin acknowledgement fixture
        assert!(HandsfreeConfig::default().handsfree_ack_text.len() > 1);
        assert!(serde_json::from_str::<HandsfreeConfig>(r#"{"handsfree_ack_text":7}"#).is_err());
    }

    #[test]
    fn acknowledgement_selection_skips_blank_phrases() {
        let mut config = HandsfreeConfig::default();
        assert!(config.ack_phrase().is_some());
        config.handsfree_ack_text = vec![" ".into(), String::new()];
        assert!(config.ack_phrase().is_none());
        config.handsfree_ack_text = vec!["我在".into(), "我想想".into()]; // i18n-ok: Mandarin acknowledgement fixture
        for _ in 0..50 {
            let phrase = config.ack_phrase().unwrap();
            assert!(phrase == "我在" || phrase == "我想想"); // i18n-ok: Mandarin acknowledgement fixture
        }
    }
}
