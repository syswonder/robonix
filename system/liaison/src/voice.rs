// SPDX-License-Identifier: MulanPSL-2.0
// voice.rs — voice push-to-talk orchestrator behind SystemLiaison.StartVoiceSession.
//
// One call drives the full pipeline:
//
//   Keystone.ResolveSession
//       │
//       ▼
//   RobonixPrimitiveAudioMic.Stream  (record_seconds)
//       │
//       ▼
//   SystemSpeechAsr.Recognize    → transcript
//       │
//       └─ voice_guard_enabled → RobonixServiceVoiceprintIdentify.Identify
//       │
//       ▼
//   Build pilot::Task { source=AUDIO, text=transcript, user_id, … }
//       │
//       ▼
//   RobonixSystemPilot.SubmitTask      → forward each PilotEvent as VoiceEvent { kind=PILOT, … }
//       │
//       ▼
//   (if tts_enabled)  RobonixServiceSpeechTts.Synthesize → RobonixPrimitiveAudioSpeaker.Stream
//       │
//       ▼
//   VoiceEvent { kind=SESSION_DONE }
//
// Mock mode (`ROBONIX_LIAISON_VOICE_MOCK=1` or `ROBONIX_LIAISON_VOICE_MOCK_TEXT`):
// skip mic+ASR, use a canned transcript so the link can be exercised without
// audio hardware. This is what the demo script uses by default.

use anyhow::Result;
use futures::Stream;
use robonix_atlas::client::AtlasClient;
use robonix_atlas::pb as atlas_pb;
use std::fs;
use std::path::{Path, PathBuf};
use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::task::{Context, Poll};
use std::time::Duration;
use tokio::sync::{Mutex, mpsc};
use tokio_stream::{StreamExt, wrappers::ReceiverStream};
use tonic::{Request, Status};
use uuid::Uuid;

use crate::keystone_gateway::KeystoneGateway;
use crate::pb::audio::AudioChunk;
use crate::pb::contracts::{
    robonix_primitive_audio_mic_client::RobonixPrimitiveAudioMicClient,
    robonix_primitive_audio_speaker_client::RobonixPrimitiveAudioSpeakerClient,
    robonix_service_speech_asr_stream_client::RobonixServiceSpeechAsrStreamClient,
    robonix_service_speech_tts_client::RobonixServiceSpeechTtsClient,
    robonix_service_voiceprint_identify_client::RobonixServiceVoiceprintIdentifyClient,
    robonix_system_pilot_client::RobonixSystemPilotClient,
};
use crate::pb::keystone::User;
use crate::pb::liaison::{StartVoiceSessionRequest, VoiceEvent};
use crate::pb::pilot::{PilotEvent, Task};
use crate::pb::tts;
use crate::pb::voiceprint;
use crate::{access, access::AccessControlConfig};
use robonix_scribe::{info, warn};

// ── Stable VoiceEvent kinds (mirror lib/system/liaison/msg/VoiceEvent.msg) ───

pub const KIND_SESSION_STARTED: u32 = 0;
pub const KIND_RECORDING_STARTED: u32 = 1;
pub const KIND_RECORDING_DONE: u32 = 2;
#[allow(dead_code)]
pub const KIND_ASR_PARTIAL: u32 = 3;
pub const KIND_ASR_FINAL: u32 = 4;
pub const KIND_USER_IDENTIFIED: u32 = 5;
pub const KIND_PILOT: u32 = 6;
pub const KIND_TTS_STARTED: u32 = 7;
pub const KIND_TTS_DONE: u32 = 8;
pub const KIND_SESSION_DONE: u32 = 9;
pub const KIND_ERROR: u32 = 10;

/// Hard ceiling on a single voice turn. Real end-of-turn comes from
/// the silence-VAD in the mic pump (see VAD_* below); this just keeps
/// a stuck mic from monopolizing the session forever.
const DEFAULT_RECORD_SECONDS: u32 = 10;

/// Silence-VAD parameters. After we've heard a chunk above
/// `VAD_SPEECH_RMS`, count consecutive sub-threshold chunks; once the
/// silence lasts `VAD_END_SILENCE_SECS`, treat the utterance as done
/// and close the ASR request stream so the server flushes its final.
/// Tuned for 16 kHz mono s16le speech: speech RMS is typically 1k–8k,
/// background noise sits around 50–300, so 500 is a comfortable gap.
const VAD_SPEECH_RMS: f32 = 500.0;
const VAD_END_SILENCE_SECS: f32 = 1.2;
const VAD_NO_SPEECH_TIMEOUT_SECS: u64 = 5;
/// How often the mic pump re-checks its finish flag while waiting for audio.
const FINISH_POLL_INTERVAL: Duration = Duration::from_millis(200);
const DEFAULT_ASR_LANGUAGE: &str = "";
const DEFAULT_AUDIO_ENCODING: &str = "pcm_s16le";
const DEFAULT_AUDIO_SAMPLE_RATE: u32 = 16_000;

/// Sessions whose mic pump is currently running, keyed by session id.
///
/// The silence-VAD above ends a turn on its own under normal conditions, but
/// continuous background noise can keep chunks above `VAD_SPEECH_RMS` so the
/// utterance never ends and the speaker is stuck until the record-seconds
/// ceiling expires. `finish_capture` flips the flag stored here; the pump
/// observes it on its next chunk and breaks out of the loop exactly the way
/// the VAD path does — dropping the ASR request sender, which makes the
/// backend flush its final transcript so the turn continues down the normal
/// submission path. Deliberately not an abort: the audio already spoken is
/// kept and submitted.
///
/// Entries are inserted when a pump starts and removed when it returns, so a
/// finish request for an already-finished turn reports `ok=false` rather than
/// resurrecting a dead session.
static ACTIVE_CAPTURES: std::sync::LazyLock<
    std::sync::Mutex<std::collections::HashMap<String, ActiveCapture>>,
> = std::sync::LazyLock::new(|| std::sync::Mutex::new(std::collections::HashMap::new()));

/// One microphone capture that its owning account can finish early.
struct ActiveCapture {
    /// Authenticated Keystone user, absent when Liaison runs without Keystone.
    owner: Option<String>,
    /// Signals the running microphone pump to finish the captured utterance.
    finish: Arc<AtomicBool>,
}

/// Request that the in-flight capture for `session_id` stop recording and
/// submit what has been recognized so far. Returns false when no capture is
/// registered under that id — the turn already ended on its own, which is a
/// benign race rather than an error.
pub fn finish_capture(session_id: &str, owner: Option<&str>) -> bool {
    let guard = match ACTIVE_CAPTURES.lock() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    };
    match guard.get(session_id) {
        Some(capture) if capture.owner.as_deref() == owner => {
            capture.finish.store(true, Ordering::Relaxed);
            true
        }
        _ => false,
    }
}

/// Deregisters the session when the pump finishes, whatever the reason. Held
/// by `stream_capture_and_recognize` so an early return cannot leak a stale
/// id that would make a later `finish_capture` claim success against a
/// session that is no longer recording.
struct CaptureRegistration<'a> {
    /// Reserved id released as soon as the capture finishes or is dropped.
    session_id: &'a str,
    /// Shared signal also registered for the finish RPC.
    finish: Arc<AtomicBool>,
}

impl<'a> CaptureRegistration<'a> {
    fn start(session_id: &'a str, owner: Option<&str>) -> Result<Self> {
        use std::collections::hash_map::Entry;
        let mut captures = ACTIVE_CAPTURES
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        let Entry::Vacant(entry) = captures.entry(session_id.to_owned()) else {
            anyhow::bail!("a voice capture is already running for this session");
        };
        let finish = Arc::new(AtomicBool::new(false));
        entry.insert(ActiveCapture {
            owner: owner.map(str::to_owned),
            finish: Arc::clone(&finish),
        });
        Ok(Self { session_id, finish })
    }
}

impl Drop for CaptureRegistration<'_> {
    fn drop(&mut self) {
        if let Ok(mut guard) = ACTIVE_CAPTURES.lock() {
            guard.remove(self.session_id);
        }
    }
}

struct AbortOnDrop(tokio::task::AbortHandle);

impl Drop for AbortOnDrop {
    fn drop(&mut self) {
        self.0.abort();
    }
}

struct VoiceSessionStream {
    inner: ReceiverStream<Result<VoiceEvent, Status>>,
    task: tokio::task::JoinHandle<()>,
}

impl Stream for VoiceSessionStream {
    type Item = Result<VoiceEvent, Status>;

    fn poll_next(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Option<Self::Item>> {
        Pin::new(&mut self.inner).poll_next(cx)
    }
}

impl Drop for VoiceSessionStream {
    fn drop(&mut self) {
        self.task.abort();
    }
}

// ── Discovery helpers ────────────────────────────────────────────────────────
//
// Atlas → contract_id → endpoint resolution. Every speech / mic / speaker
// service registers its gRPC capability with `metadata_json = {"endpoint":
// "host:port"}` (see audio_driver/node.py and speech_service/service.py).

/// Two-step endpoint resolution: query for providers offering `contract_id`, then
/// `ConnectCapability` against the chosen one to actually receive the
/// endpoint string. Atlas hides endpoints from `query_capabilities` on
/// purpose; consumers must commit a channel before they can dial.
pub(crate) async fn resolve_endpoint(
    atlas: &Arc<Mutex<AtlasClient>>,
    contract_id: &str,
    pin_provider_id: &str,
) -> Option<String> {
    let mut atlas = atlas.lock().await;
    let transport = atlas_pb::Transport::Grpc;
    let providers = atlas
        .query_capabilities("", contract_id, transport)
        .await
        .ok()?;

    // Auto-pick path: any provider providing this contract over the right transport.
    let auto_pick = || -> Option<&atlas_pb::CapabilityProvider> {
        providers.iter().find(|r| {
            r.capabilities
                .iter()
                .any(|i| i.contract_id == contract_id && i.transport == transport as i32)
        })
    };

    let pick: Option<&atlas_pb::CapabilityProvider> = if pin_provider_id.is_empty() {
        auto_pick()
    } else {
        // A caller that explicitly names a provider is selecting a physical I/O
        // boundary, not merely expressing a preference. Falling back from a
        // client bridge to the robot device would silently capture or play on
        // the wrong machine, so an explicit pin is a hard requirement.
        match providers
            .iter()
            .find(|r| r.id == pin_provider_id || r.namespace == pin_provider_id)
        {
            Some(provider) => Some(provider),
            None => {
                warn!(
                    "[voice] pinned provider '{pin_provider_id}' for {contract_id} not in atlas; \
                     refusing implicit fallback. Available providers: {:?}",
                    providers.iter().map(|r| r.id.as_str()).collect::<Vec<_>>()
                );
                None
            }
        }
    };

    let provider = pick?;
    resolve_exact_endpoint(&mut atlas, contract_id, &provider.id)
        .await
        .ok()
}

pub(crate) async fn resolve_exact_endpoint(
    atlas: &mut AtlasClient,
    contract: &str,
    provider: &str,
) -> Result<String> {
    let (_, endpoint, _) = atlas
        .connect_capability("liaison", provider, contract, atlas_pb::Transport::Grpc)
        .await?;
    anyhow::ensure!(
        !endpoint.is_empty(),
        "provider '{provider}' has no endpoint for '{contract}'"
    );
    Ok(localhost_to_ipv4(&endpoint))
}

fn localhost_to_ipv4(ep: &str) -> String {
    let with_scheme = if ep.starts_with("http") {
        ep.to_string()
    } else {
        format!("http://{ep}")
    };
    with_scheme.replace("localhost", "127.0.0.1")
}

// ── Public entry point ───────────────────────────────────────────────────────

/// Resolve the account before suspending wake-word capture or opening a microphone.
pub async fn authenticate(
    gateway: Option<&Arc<KeystoneGateway>>,
    token: &str,
) -> Result<Option<(Arc<KeystoneGateway>, User)>, Status> {
    match gateway {
        Some(gateway) => Ok(Some((
            Arc::clone(gateway),
            gateway.resolve_session(token).await?,
        ))),
        None => Ok(None),
    }
}

/// Run one voice session. Returns the receiver immediately; orchestration
/// runs on a spawned task and pushes `VoiceEvent`s as it progresses.
///
/// `pilot_endpoint_default` is the http URL Liaison was configured with at
/// boot for anonymous turns when Pilot discovery is unavailable.
pub async fn start_voice_session(
    req: StartVoiceSessionRequest,
    atlas: Arc<Mutex<AtlasClient>>,
    pilot_endpoint_default: String,
    access: Arc<AccessControlConfig>,
    keystone: Option<(Arc<KeystoneGateway>, User)>,
) -> Result<impl Stream<Item = Result<VoiceEvent, Status>>, Status> {
    let session_id = if req.session_id.is_empty() {
        Uuid::new_v4().to_string()
    } else {
        req.session_id.clone()
    };
    let record_seconds = if req.record_seconds == 0 {
        DEFAULT_RECORD_SECONDS
    } else {
        req.record_seconds
    };
    let language = if req.language.is_empty() {
        DEFAULT_ASR_LANGUAGE.to_string()
    } else {
        req.language.clone()
    };

    let (tx, rx) = mpsc::channel::<Result<VoiceEvent, Status>>(64);

    let _ = tx
        .send(Ok(event_status(
            KIND_SESSION_STARTED,
            &session_id,
            &format!(
                "voice session started (vad, record≤{record_seconds}s, no-speech≤{VAD_NO_SPEECH_TIMEOUT_SECS}s, tts={}, lang={})",
                req.tts_enabled,
                if language.is_empty() {
                    "auto"
                } else {
                    &language
                },
            ),
        )?))
        .await;

    let session_id_for_task = session_id.clone();
    let task = tokio::spawn(async move {
        let outcome = run_session(
            req,
            session_id_for_task.clone(),
            record_seconds,
            language,
            atlas,
            pilot_endpoint_default,
            access,
            keystone,
            tx.clone(),
        )
        .await;

        match outcome {
            Ok(()) => {
                let _ = tx
                    .send(event_status(
                        KIND_SESSION_DONE,
                        &session_id_for_task,
                        "voice session done",
                    ))
                    .await;
            }
            Err(e) => {
                warn!("[liaison/voice] session '{session_id_for_task}' failed: {e:#}");
                let _ = tx
                    .send(event_error(&session_id_for_task, &format!("{e:#}")))
                    .await;
            }
        }
    });

    Ok(VoiceSessionStream {
        inner: ReceiverStream::new(rx),
        task,
    })
}

#[allow(clippy::too_many_arguments)]
async fn run_session(
    req: StartVoiceSessionRequest,
    session_id: String,
    record_seconds: u32,
    language: String,
    atlas: Arc<Mutex<AtlasClient>>,
    pilot_endpoint_default: String,
    access: Arc<AccessControlConfig>,
    keystone: Option<(Arc<KeystoneGateway>, User)>,
    tx: mpsc::Sender<Result<VoiceEvent, Status>>,
) -> Result<()> {
    let mock = is_mock_mode();
    let auth_session_token = req.session_token.clone();
    // `record_seconds` is now a hard-stop ceiling on streaming capture
    // (the silence detector ends the turn under most conditions; this just
    // protects against a sensor that never goes silent). 0 / unset →
    // 30 s default. Whisper's old "record-then-recognize" pattern is
    // gone; voice goes through `asr_stream` end-to-end.
    let max_seconds: u32 = if record_seconds == 0 {
        30
    } else {
        record_seconds.max(5)
    };

    let t_cap = std::time::Instant::now();
    let (audio_pcm, transcript) = if mock {
        let canned = mock_transcript();
        let _ = tx
            .send(Ok(event_status(
                KIND_RECORDING_STARTED,
                &session_id,
                "mock mode — skipping mic capture",
            )?))
            .await;
        let _ = tx
            .send(Ok(event_status(
                KIND_RECORDING_DONE,
                &session_id,
                &format!("mock transcript ready ({} bytes)", canned.len()),
            )?))
            .await;
        let _ = tx
            .send(Ok(event_text(KIND_ASR_FINAL, &session_id, &canned, 1.0)?))
            .await;
        (Vec::new(), canned)
    } else {
        // Mic → AsrAudioChunk pump + asr_stream.RecognizeStream both
        // run inside `stream_capture_and_recognize`. It returns once
        // ASR emits is_final, the user hits max_seconds, or the
        // mic stream drops. Voiceprint still gets the accumulated PCM
        // for downstream identification (currently fallback-only).
        stream_capture_and_recognize(
            &atlas,
            &req.mic_node_id,
            &req.asr_node_id,
            &language,
            max_seconds,
            &session_id,
            keystone.as_ref().map(|(_, user)| user.user_id.as_str()),
            &tx,
            context_flag(&req.context_json, "barge_in"),
        )
        .await?
    };

    // [profile] record start → final transcript: covers mic-open + audio
    // transfer + streaming ASR inference. Compare against the per-chunk mic
    // timings above (transfer) and the speech service's [profile-asr] lines
    // (inference) to see which dominates.
    {
        let secs = audio_pcm.len() as f64 / (DEFAULT_AUDIO_SAMPLE_RATE as f64 * 2.0);
        info!(
            "[profile] record→transcript {} ms (audio {:.2}s, {} pcm bytes, transcript {} chars)",
            t_cap.elapsed().as_millis(),
            secs,
            audio_pcm.len(),
            transcript.chars().count()
        );
    }

    if transcript.trim().is_empty() {
        anyhow::bail!("empty transcript — nothing to send to Pilot");
    }

    let contract = "robonix/service/voiceprint/identify";
    let guarded = keystone
        .as_ref()
        .is_some_and(|(_, user)| user.voice_guard_enabled);
    let identify = access.enabled || guarded || keystone.is_none();
    let identity = if identify {
        let endpoint = if access.enabled || guarded {
            let provider = std::env::var("ROBONIX_VOICEPRINT_PROVIDER_ID")
                .unwrap_or_else(|_| "voiceprint".into());
            let mut client = atlas.lock().await.clone();
            Some(resolve_exact_endpoint(&mut client, contract, &provider).await?)
        } else {
            resolve_endpoint(&atlas, contract, &req.voiceprint_node_id).await
        };
        identify_user(endpoint, &audio_pcm, &req.client_user_id, &session_id, &tx).await?
    } else {
        None
    };
    let account = match keystone {
        Some((gateway, account)) if account.voice_guard_enabled => {
            let matched = guarded_match(identity.as_ref())?;
            let verified = gateway
                .client_verify_voice(&req.session_token, &matched.user_id, matched.confidence)
                .await?;
            anyhow::ensure!(verified.verified, "Keystone did not verify this voice turn");
            Some(
                verified
                    .user
                    .ok_or_else(|| anyhow::anyhow!("Keystone returned no verified user"))?,
            )
        }
        other => other.map(|(_, account)| account),
    };
    let principal = authorize_speaker(&access, &req.client_user_id, identity.as_ref(), account)?;
    if identify {
        let _ = tx
            .send(Ok(event_user(
                KIND_USER_IDENTIFIED,
                &session_id,
                &principal.user_id,
                principal.access.confidence,
                &principal.access.reason,
            )?))
            .await;
    }

    // 4. Build Task and stream Pilot events.
    let pilot_endpoint =
        crate::resolve_pilot_endpoint(&atlas, &auth_session_token, &pilot_endpoint_default).await?;

    let task = build_task(
        &session_id,
        &transcript,
        &principal,
        &audio_pcm,
        &req.context_json,
        &auth_session_token,
    )?;

    let mut accumulated_text = String::new();
    // Track whether we've already spoken at least one per-plan answer, so the
    // end-of-turn fallback below doesn't double-speak.
    let mut spoke_any = false;
    // [profile] pilot round-trip (submit → first event → turn done).
    let t_pilot = std::time::Instant::now();
    let mut first_pilot_logged = false;
    // Per-narration-segment TTS buffer: text chunks accumulate here and flush
    // to speech at each plan/batch/final boundary (see the stream loop below).
    let mut seg = String::new();

    let pilot_stream_result = async {
        let mut client = RobonixSystemPilotClient::connect(pilot_endpoint.clone())
            .await
            .map_err(|e| tonic::Status::unavailable(e.to_string()))?;
        let resp = client.submit_task(Request::new(task)).await?;
        Ok::<_, tonic::Status>(resp.into_inner())
    }
    .await;

    match pilot_stream_result {
        Ok(mut pilot_stream) => {
            while let Some(item) = pilot_stream.next().await {
                match item {
                    Ok(ev) => {
                        if !first_pilot_logged {
                            info!(
                                "[profile] pilot: first event +{} ms (after transcript submit)",
                                t_pilot.elapsed().as_millis()
                            );
                            first_pilot_logged = true;
                        }
                        accumulate_text(&ev, &mut accumulated_text);
                        // Speak each narration segment the moment it completes.
                        // The model's per-plan answer streams as EVT_TEXT_CHUNK (0);
                        // a PLAN (1) / BATCH_RESULT (2) / FINAL_TEXT (4) event marks
                        // the end of that narration, so flush the buffered chunks to
                        // TTS. This voices every plan's full answer live, instead of
                        // only the tiny end-of-turn final_text.
                        let kind = ev.event_kind;
                        if kind == 0 {
                            seg.push_str(&ev.text_chunk);
                        }
                        // Status (3) is also a narration boundary. Pilot uses
                        // it after an in-progress no-call round so TTS can play
                        // the complete progress update without mislabelling it
                        // as FinalText and closing the interaction stream.
                        let is_boundary = is_narration_boundary(kind);
                        let say = if is_boundary {
                            let streamed = std::mem::take(&mut seg);
                            if req.tts_enabled {
                                tts_boundary_text(kind, streamed, &ev.final_text)
                            } else {
                                None
                            }
                        } else {
                            None
                        };
                        let _ = tx
                            .send(Ok(VoiceEvent {
                                event_kind: KIND_PILOT,
                                session_id: session_id.clone(),
                                text: String::new(),
                                user_id: principal.user_id.clone(),
                                confidence: 0.0,
                                pilot: Some(ev),
                                error: String::new(),
                                status_message: String::new(),
                                timestamp_ms: now_ms()?,
                            }))
                            .await;
                        if let Some(s) = say {
                            spoke_any = true;
                            let t_tts = std::time::Instant::now();
                            let say_chars = s.chars().count();
                            if let Err(e) = synthesize_and_play(
                                &atlas,
                                &req.tts_node_id,
                                &req.speaker_node_id,
                                &language,
                                &s,
                                &session_id,
                                &tx,
                            )
                            .await
                            {
                                let _ = tx
                                    .send(Ok(event_status(
                                        KIND_TTS_DONE,
                                        &session_id,
                                        &format!("tts skipped: {e:#}"),
                                    )?))
                                    .await;
                            }
                            info!(
                                "[profile] tts+play +{} ms ({} chars spoken)",
                                t_tts.elapsed().as_millis(),
                                say_chars
                            );
                        }
                    }
                    Err(e) => {
                        anyhow::bail!("Pilot stream error: {e}");
                    }
                }
            }
        }
        Err(e) => {
            // No Pilot online — surface as session ERROR rather than fabricating
            // a "message received successfully" reply (callers must see the failure).
            anyhow::bail!("Pilot unreachable at {pilot_endpoint}: {e}");
        }
    }

    info!(
        "[profile] pilot: turn done +{} ms ({} chars of answer text)",
        t_pilot.elapsed().as_millis(),
        accumulated_text.chars().count()
    );

    // 5. Flush any trailing narration the loop buffered but never hit a
    // boundary for (turn ended on chunks). Non-fatal on any error.
    let tail = if !seg.trim().is_empty() {
        std::mem::take(&mut seg)
    } else if !spoke_any {
        accumulated_text.clone()
    } else {
        String::new()
    };
    if req.tts_enabled
        && !tail.trim().is_empty()
        && let Err(e) = synthesize_and_play(
            &atlas,
            &req.tts_node_id,
            &req.speaker_node_id,
            &language,
            &tail,
            &session_id,
            &tx,
        )
        .await
    {
        let _ = tx
            .send(Ok(event_status(
                KIND_TTS_DONE,
                &session_id,
                &format!("tts skipped: {e:#}"),
            )?))
            .await;
    }

    Ok(())
}

// ── Mic capture + streaming ASR ─────────────────────────────────────────────
//
// Open the mic primitive and `robonix/service/speech/asr_stream` together.
// Mic AudioChunks get
// wrapped as AsrAudioChunk and pumped up the request side; the response
// side yields RecognizeStreamEvents (PARTIAL → … → FINAL). On FINAL,
// stop both streams and return `(accumulated_pcm, final_text)`.
//
// `max_seconds` is a hard ceiling — the silence detector usually ends the turn
// well before that, but we don't want to hang on a stuck mic.

#[allow(clippy::too_many_arguments)]
async fn stream_capture_and_recognize(
    atlas: &Arc<Mutex<AtlasClient>>,
    mic_pin: &str,
    asr_pin: &str,
    language: &str,
    max_seconds: u32,
    session_id: &str,
    owner: Option<&str>,
    tx: &mpsc::Sender<Result<VoiceEvent, Status>>,
    barge_in: bool,
) -> Result<(Vec<u8>, String)> {
    let capture = CaptureRegistration::start(session_id, owner)?;
    let mic_endpoint = resolve_endpoint(atlas, "robonix/primitive/audio/mic", mic_pin)
        .await
        .ok_or_else(|| {
            anyhow::anyhow!("no RobonixPrimitiveAudioMic provider registered in Atlas")
        })?;
    let asr_endpoint = resolve_endpoint(atlas, "robonix/service/speech/asr_stream", asr_pin)
        .await
        .ok_or_else(|| {
            anyhow::anyhow!("no RobonixServiceSpeechAsrStream provider registered in Atlas")
        })?;

    let mut mic_client = RobonixPrimitiveAudioMicClient::connect(mic_endpoint.clone())
        .await
        .map_err(|e| anyhow::anyhow!("connect mic at {mic_endpoint}: {e}"))?;
    let mut asr_client = RobonixServiceSpeechAsrStreamClient::connect(asr_endpoint.clone())
        .await
        .map_err(|e| anyhow::anyhow!("connect asr_stream at {asr_endpoint}: {e}"))?;

    let _ = tx
        .send(Ok(event_status(
            KIND_RECORDING_STARTED,
            session_id,
            &format!("streaming mic {mic_endpoint} → asr_stream {asr_endpoint}"),
        )?))
        .await;

    let mut mic_request = Request::new(());
    if barge_in {
        mic_request.metadata_mut().insert(
            "x-robonix-barge-in",
            "true".parse().expect("static metadata value"),
        );
    }
    let mut mic_stream = mic_client
        .mic(mic_request)
        .await
        .map_err(|e| anyhow::anyhow!("mic rpc failed: {e}"))?
        .into_inner();

    // Buffered hand-off: mic-pump task drops AsrAudioChunks onto the
    // mpsc; tonic forwards them up the bidi as the request stream.
    let (asr_req_tx, asr_req_rx) = mpsc::channel::<crate::pb::asr::AsrAudioChunk>(64);
    let asr_req_stream = ReceiverStream::new(asr_req_rx);

    // Accumulator the mic-pump writes into; the outer task reads it
    // back at the end so we can hand the raw PCM to identify_user.
    let pcm_buf = Arc::new(Mutex::new(Vec::<u8>::with_capacity(
        (DEFAULT_AUDIO_SAMPLE_RATE as usize) * 2 * (max_seconds as usize),
    )));
    let pcm_buf_for_pump = Arc::clone(&pcm_buf);
    // Detect the mic's actual sample rate from the first chunk's
    // data size ÷ duration — no env var or proto change needed.
    let detected_rate: Arc<AtomicU32> = Arc::new(AtomicU32::new(0));
    let detected_rate_pump = Arc::clone(&detected_rate);
    let _language_owned = language.to_string();

    let finish_flag_pump = Arc::clone(&capture.finish);

    // Mic pump — drains the mic gRPC stream into the asr_req sender,
    // accumulates raw PCM, runs silence-VAD on each chunk, stops on
    // (whichever first):
    //   1. max_seconds hard ceiling
    //   2. mic stream EOF / error
    //   3. silence-VAD end-of-utterance (after speech then quiet)
    //   4. outer task drops asr_req_rx (server already returned FINAL)
    //   5. an explicit finish request (see ACTIVE_CAPTURES)
    let pump_handle: tokio::task::JoinHandle<()> = tokio::spawn(async move {
        let deadline = tokio::time::Instant::now() + Duration::from_secs(max_seconds as u64);
        // [profile] mic transfer: t_pump=request start; first-chunk latency is
        // the audio-source startup (e.g. audio client bridge over the network); the
        // chunk count + total audio vs wall time shows transfer throughput.
        let t_pump = tokio::time::Instant::now();
        let no_speech_deadline = t_pump + Duration::from_secs(VAD_NO_SPEECH_TIMEOUT_SECS);
        let mut n_chunks: u32 = 0u32;
        let mut audio_s: f32 = 0.0;
        let mut logged_first = false;
        let mut has_spoken = false;
        let mut silence_secs: f32 = 0.0;
        let mut first_chunk = true;
        loop {
            if finish_flag_pump.load(Ordering::Relaxed) {
                info!(
                    "voice: capture finished on request ({n_chunks} chunks, {audio_s:.2}s audio)"
                );
                break;
            }
            let active_deadline = if has_spoken {
                deadline
            } else {
                deadline.min(no_speech_deadline)
            };
            if tokio::time::Instant::now() >= active_deadline {
                break;
            }
            // Cap each wait so the finish flag above is polled on a fixed
            // cadence. Without this the loop would sit blocked on the next
            // mic chunk, and a source that stalls without closing its stream
            // would swallow the finish request until the deadline expired.
            let remaining = active_deadline - tokio::time::Instant::now();
            let wait = remaining.min(FINISH_POLL_INTERVAL);
            match tokio::time::timeout(wait, mic_stream.message()).await {
                Ok(Ok(Some(chunk))) => {
                    if !logged_first {
                        info!(
                            "[profile] mic: first chunk +{} ms (audio-source startup / transfer)",
                            t_pump.elapsed().as_millis()
                        );
                        logged_first = true;
                    }
                    n_chunks += 1;
                    audio_s += chunk.duration_s.max(0.0);
                    let dur = chunk.duration_s.max(0.0);
                    // Detect sample rate from the first chunk:
                    // rate ≈ data_bytes / (duration_s × bytes_per_sample)
                    // For 16-bit mono: bytes_per_sample = 2.
                    if first_chunk && dur > 0.0 && chunk.data.len() >= 2 {
                        first_chunk = false;
                        let est = (chunk.data.len() as f64 / (dur as f64 * 2.0)).round() as u32;
                        if est >= 8000 {
                            detected_rate_pump.store(est, Ordering::Relaxed);
                        }
                    }
                    let rms = pcm_rms_s16le(&chunk.data);
                    if rms >= VAD_SPEECH_RMS {
                        has_spoken = true;
                        silence_secs = 0.0;
                    } else if has_spoken {
                        silence_secs += dur;
                    }
                    pcm_buf_for_pump.lock().await.extend_from_slice(&chunk.data);
                    let asr_chunk = crate::pb::asr::AsrAudioChunk { chunk: Some(chunk) };
                    if asr_req_tx.send(asr_chunk).await.is_err() {
                        break;
                    }
                    if has_spoken && silence_secs >= VAD_END_SILENCE_SECS {
                        // Drops asr_req_tx → server sees stream EOF →
                        // ASR emits its final transcript → outer loop
                        // collects the final transcript and breaks.
                        break;
                    }
                }
                Ok(Ok(None)) => break,
                Ok(Err(_)) => break,
                // Poll tick, not necessarily the deadline: the loop head
                // re-checks both the finish flag and `active_deadline`, so
                // an expired deadline still terminates on the next pass.
                Err(_) => continue,
            }
        }
        let wall = t_pump.elapsed().as_millis();
        info!(
            "[profile] mic: pump done +{wall} ms, {n_chunks} chunks, {audio_s:.2}s audio \
             (transfer realtime-factor {:.2}; >1 means audio arrived slower than realtime)",
            (wall as f32 / 1000.0) / audio_s.max(0.001)
        );
    });
    let _pump_abort_guard = AbortOnDrop(pump_handle.abort_handle());

    // Audio chunks use the contract defaults: 16 kHz mono PCM s16le.
    let asr_resp = asr_client
        .recognize_stream(Request::new(asr_req_stream))
        .await
        .map_err(|e| anyhow::anyhow!("asr_stream rpc failed: {e}"))?;
    let mut asr_events = asr_resp.into_inner();

    // Partials carry deltas; the final transcript replaces them, including
    // revisions of words already displayed to the user.
    let mut accumulated = String::new();
    let mut last_confidence = 0.0_f32;
    while let Some(ev_or_err) = asr_events.next().await {
        let ev = ev_or_err.map_err(|e| anyhow::anyhow!("asr_stream recv: {e}"))?;
        if !ev.error.is_empty() {
            anyhow::bail!("asr error: {}", ev.error);
        }
        let is_final = ev.is_final || ev.event_type == 1;
        let text = ev.text;
        accumulate_asr_text(&mut accumulated, &text, is_final);
        if is_final {
            last_confidence = ev.confidence;
        } else if !text.is_empty() {
            last_confidence = ev.confidence;
            let _ = tx
                .send(Ok(event_text(
                    KIND_ASR_PARTIAL,
                    session_id,
                    &text,
                    ev.confidence,
                )?))
                .await;
        }
        if is_final {
            break;
        }
    }
    let transcript = accumulated;
    if !transcript.is_empty() {
        let _ = tx
            .send(Ok(event_text(
                KIND_ASR_FINAL,
                session_id,
                &transcript,
                last_confidence,
            )?))
            .await;
    }

    // Stop the mic pump (the outer task already dropped asr_req_rx by
    // returning from the `while let` loop above, which closes the
    // request stream).
    pump_handle.abort();
    let _ = pump_handle.await;

    let pcm = std::mem::take(&mut *pcm_buf.lock().await);
    let sample_rate = detected_rate.load(Ordering::Relaxed);
    let sample_rate = if sample_rate > 0 {
        sample_rate
    } else {
        DEFAULT_AUDIO_SAMPLE_RATE
    };
    if let Some(path) = save_voice_recording(session_id, &pcm, sample_rate) {
        let _ = tx
            .send(Ok(event_status(
                KIND_RECORDING_DONE,
                session_id,
                &format!(
                    "saved voice recording to {} ({} bytes, ~{:.2}s @ {}Hz) ; transcript={:?}",
                    path.display(),
                    pcm.len(),
                    pcm.len() as f32 / (sample_rate as f32 * 2.0),
                    sample_rate,
                    transcript,
                ),
            )?))
            .await;
    } else {
        let _ = tx
            .send(Ok(event_status(
                KIND_RECORDING_DONE,
                session_id,
                &format!(
                    "captured {} bytes (~{:.2}s @ {}Hz mono s16le); transcript={:?}",
                    pcm.len(),
                    pcm.len() as f32 / (sample_rate as f32 * 2.0),
                    sample_rate,
                    transcript,
                ),
            )?))
            .await;
    }
    Ok((pcm, transcript))
}

// ── Voiceprint ───────────────────────────────────────────────────────────────

fn guarded_match(
    result: Option<&voiceprint::IdentifyResponse>,
) -> Result<&voiceprint::IdentifyResponse> {
    result
        .filter(|result| access::valid_voice_match(result))
        .ok_or_else(|| {
            anyhow::anyhow!("voice guard requires a known speaker and a valid Voiceprint score")
        })
}

struct AccessContext {
    method: String,
    confidence: f32,
    reason: String,
}

/// Identity and access decision that Liaison attaches to a voice task for Pilot.
struct VoicePrincipal {
    /// User ID accepted by Keystone or the local voice access policy.
    user_id: String,
    /// Keystone login name, empty for a locally authorized speaker.
    username: String,
    /// Account name shown to people when supplied by Keystone.
    display_name: String,
    /// Roles Keystone reports for the signed-in account.
    roles: Vec<String>,
    /// How Liaison authorized this voice request.
    access: AccessContext,
}

fn authorize_speaker(
    access: &AccessControlConfig,
    hint: &str,
    identity: Option<&voiceprint::IdentifyResponse>,
    account: Option<User>,
) -> Result<VoicePrincipal> {
    let (local_id, mut context) = match access.authorize_voice(hint, identity) {
        access::AccessDecision::Deny {
            user_id, reason, ..
        } => {
            anyhow::bail!("access denied for voice user '{user_id}': {reason}");
        }
        access::AccessDecision::Allow {
            user_id,
            method,
            confidence,
            reason,
        } => (
            user_id,
            AccessContext {
                method: method.as_str().into(),
                confidence,
                reason,
            },
        ),
    };
    if let Some(account) = account {
        if account.voice_guard_enabled {
            context.method = "voiceprint".into();
            context.reason = "voiceprint matched logged-in account".into();
        } else if !access.enabled {
            context = AccessContext {
                method: "session".into(),
                confidence: 1.0,
                reason: "voice guard disabled for logged-in account".into(),
            };
        }
        return Ok(VoicePrincipal {
            user_id: account.user_id,
            username: account.username,
            display_name: account.display_name,
            roles: account.roles,
            access: context,
        });
    }
    Ok(VoicePrincipal {
        user_id: local_id,
        username: String::new(),
        display_name: String::new(),
        roles: Vec::new(),
        access: context,
    })
}

/// Resolve speaker identity and propagate timestamp failures before publishing events.
async fn identify_user(
    endpoint: Option<String>,
    audio_pcm: &[u8],
    fallback_hint: &str,
    session_id: &str,
    tx: &mpsc::Sender<Result<VoiceEvent, Status>>,
) -> Result<Option<voiceprint::IdentifyResponse>> {
    let fallback = if fallback_hint.is_empty() {
        "voice:unknown".to_string()
    } else if fallback_hint.starts_with("voice:") || fallback_hint.starts_with("local:") {
        fallback_hint.to_string()
    } else {
        format!("voice:{fallback_hint}")
    };

    let endpoint = match endpoint {
        Some(ep) => ep,
        None => {
            warn!("[voice] voiceprint provider unavailable; using hint {fallback}");
            let _ = tx
                .send(Ok(event_user(
                    KIND_USER_IDENTIFIED,
                    session_id,
                    &fallback,
                    0.0,
                    "voiceprint provider unavailable",
                )?))
                .await;
            return Ok(None);
        }
    };

    let mut client = match RobonixServiceVoiceprintIdentifyClient::connect(endpoint.clone()).await {
        Ok(c) => c,
        Err(e) => {
            warn!("[voice] connect voiceprint at {endpoint}: {e}; using hint {fallback}");
            let _ = tx
                .send(Ok(event_user(
                    KIND_USER_IDENTIFIED,
                    session_id,
                    &fallback,
                    0.0,
                    "voiceprint connect failed",
                )?))
                .await;
            return Ok(None);
        }
    };

    let request = voiceprint::IdentifyRequest {
        audio_data: audio_pcm.to_vec(),
        encoding: DEFAULT_AUDIO_ENCODING.to_string(),
        sample_rate_hz: DEFAULT_AUDIO_SAMPLE_RATE,
    };

    match client.identify(Request::new(request)).await {
        Ok(resp) => {
            let resp = resp.into_inner();
            let user = if resp.user_id.is_empty() {
                fallback.clone()
            } else if resp.user_id.starts_with("voice:") || resp.user_id.starts_with("local:") {
                resp.user_id.clone()
            } else {
                format!("voice:{}", resp.user_id)
            };
            let detail = if resp.is_known {
                "voiceprint matched"
            } else {
                "voiceprint unknown speaker"
            };
            let _ = tx
                .send(Ok(event_user(
                    KIND_USER_IDENTIFIED,
                    session_id,
                    &user,
                    resp.confidence,
                    detail,
                )?))
                .await;
            Ok(Some(resp))
        }
        Err(e) => {
            warn!("[voice] voiceprint RPC failed: {e}; using hint {fallback}");
            let _ = tx
                .send(Ok(event_user(
                    KIND_USER_IDENTIFIED,
                    session_id,
                    &fallback,
                    0.0,
                    "voiceprint rpc failed",
                )?))
                .await;
            Ok(None)
        }
    }
}

// ── TTS playback ─────────────────────────────────────────────────────────────

async fn synthesize_and_play(
    atlas: &Arc<Mutex<AtlasClient>>,
    tts_pin: &str,
    speaker_pin: &str,
    language: &str,
    text: &str,
    session_id: &str,
    tx: &mpsc::Sender<Result<VoiceEvent, Status>>,
) -> Result<()> {
    let tts_endpoint = resolve_endpoint(atlas, "robonix/service/speech/tts", tts_pin)
        .await
        .ok_or_else(|| anyhow::anyhow!("no RobonixServiceSpeechTts provider"))?;
    let speaker_endpoint = resolve_endpoint(atlas, "robonix/primitive/audio/speaker", speaker_pin)
        .await
        .ok_or_else(|| anyhow::anyhow!("no RobonixPrimitiveAudioSpeaker provider"))?;

    let _ = tx
        .send(Ok(event_status(
            KIND_TTS_STARTED,
            session_id,
            &format!(
                "synthesising {} chars via {tts_endpoint}",
                text.chars().count()
            ),
        )?))
        .await;

    let mut tts_client = RobonixServiceSpeechTtsClient::connect(tts_endpoint.clone())
        .await
        .map_err(|e| anyhow::anyhow!("connect tts {tts_endpoint}: {e}"))?;
    let resp = tts_client
        .synthesize(Request::new(tts::SynthesizeRequest {
            text: text.to_string(),
            language: language.to_string(),
            voice: String::new(),
            speed: 1.0,
        }))
        .await
        .map_err(|e| anyhow::anyhow!("tts rpc failed: {e}"))?
        .into_inner();
    if !resp.error.is_empty() {
        anyhow::bail!("tts error: {}", resp.error);
    }
    if resp.audio_data.is_empty() {
        anyhow::bail!("tts returned empty audio");
    }

    let mut speaker_client = RobonixPrimitiveAudioSpeakerClient::connect(speaker_endpoint.clone())
        .await
        .map_err(|e| anyhow::anyhow!("connect speaker {speaker_endpoint}: {e}"))?;
    const SLICE: usize = 8 * 1024;
    let chunks: Vec<AudioChunk> = resp
        .audio_data
        .chunks(SLICE)
        .enumerate()
        .map(|(i, slice)| {
            Ok(AudioChunk {
                timestamp_ns: now_ns()?,
                data: slice.to_vec(),
                sequence: i as u32,
                duration_s: 0.0,
            })
        })
        .collect::<Result<Vec<_>, Status>>()?;
    let stream = futures::stream::iter(chunks);
    speaker_client
        .speaker(Request::new(stream))
        .await
        .map_err(|e| anyhow::anyhow!("speaker rpc failed: {e}"))?;

    let _ = tx
        .send(Ok(event_status(
            KIND_TTS_DONE,
            session_id,
            &format!(
                "played {} bytes via {speaker_endpoint}",
                resp.audio_data.len()
            ),
        )?))
        .await;
    Ok(())
}

pub(crate) async fn play_prompt(
    atlas: &Arc<Mutex<AtlasClient>>,
    tts_pin: &str,
    speaker_pin: &str,
    language: &str,
    text: &str,
    session_id: &str,
) -> Result<()> {
    let (tx, _rx) = mpsc::channel(2);
    synthesize_and_play(atlas, tts_pin, speaker_pin, language, text, session_id, &tx).await
}

// ── Helpers ──────────────────────────────────────────────────────────────────

/// Attach voice identity and a Chronos timestamp before submitting a task.
fn build_task(
    session_id: &str,
    transcript: &str,
    principal: &VoicePrincipal,
    audio_pcm: &[u8],
    extra_context_json: &str,
    auth_session_token: &str,
) -> Result<Task> {
    let mut ctx: serde_json::Value = if extra_context_json.trim().is_empty() {
        serde_json::json!({})
    } else {
        serde_json::from_str(extra_context_json).unwrap_or_else(|_| serde_json::json!({}))
    };
    if let Some(obj) = ctx.as_object_mut() {
        obj.remove("session_token");
        // Pilot reads `modality` to decide brevity / no-markdown rules
        // for voice-mode replies (planner.rs:181). Don't rename without
        // updating pilot in lockstep.
        obj.insert("modality".to_string(), serde_json::json!("voice"));
        obj.insert("voice_session".to_string(), serde_json::json!(true));
        obj.insert("user_id".to_string(), serde_json::json!(principal.user_id));
        if !principal.username.is_empty() {
            obj.insert(
                "username".to_string(),
                serde_json::json!(principal.username),
            );
        }
        if !principal.display_name.is_empty() {
            obj.insert(
                "display_name".to_string(),
                serde_json::json!(principal.display_name),
            );
        }
        if !principal.roles.is_empty() {
            obj.insert("roles".to_string(), serde_json::json!(principal.roles));
        }
        obj.insert(
            "access".to_string(),
            serde_json::json!({
                "allowed": true,
                "method": principal.access.method,
                "confidence": principal.access.confidence,
                "reason": principal.access.reason,
            }),
        );
    }
    Ok(Task {
        task_id: Uuid::new_v4().to_string(),
        session_id: session_id.to_string(),
        source: crate::INTENT_SOURCE_AUDIO,
        text: transcript.to_string(),
        audio_data: audio_pcm.to_vec(),
        context_json: ctx.to_string(),
        timestamp_ms: now_ms()?,
        auth_session_token: auth_session_token.to_string(),
    })
}

fn context_flag(raw: &str, key: &str) -> bool {
    serde_json::from_str::<serde_json::Value>(raw)
        .ok()
        .and_then(|value| value.get(key).and_then(serde_json::Value::as_bool))
        .unwrap_or(false)
}

fn accumulate_text(ev: &PilotEvent, into: &mut String) {
    const EVT_TEXT_CHUNK: u32 = 0;
    const EVT_FINAL_TEXT: u32 = 4;
    match ev.event_kind {
        EVT_TEXT_CHUNK => into.push_str(&ev.text_chunk),
        EVT_FINAL_TEXT if into.trim().is_empty() && !ev.final_text.is_empty() => {
            into.push_str(&ev.final_text);
        }
        _ => {}
    }
}

/// Pick the narration for a completed Pilot stream segment.
///
/// FINAL_TEXT is authoritative: some providers emit it without preceding
/// TEXT_CHUNK events. Returning it here ensures voice sessions do not lose
/// their final spoken response while text sessions remain unaffected.
fn tts_boundary_text(kind: u32, streamed: String, final_text: &str) -> Option<String> {
    const EVT_FINAL_TEXT: u32 = 4;
    if kind == EVT_FINAL_TEXT && !final_text.trim().is_empty() {
        return Some(final_text.trim().to_string());
    }
    (!streamed.trim().is_empty()).then_some(streamed)
}

fn is_narration_boundary(kind: u32) -> bool {
    matches!(kind, 1..=4)
}

fn event_status(kind: u32, session_id: &str, message: &str) -> Result<VoiceEvent, Status> {
    Ok(VoiceEvent {
        event_kind: kind,
        session_id: session_id.to_string(),
        text: String::new(),
        user_id: String::new(),
        confidence: 0.0,
        pilot: None,
        error: String::new(),
        status_message: message.to_string(),
        timestamp_ms: now_ms()?,
    })
}

fn event_text(
    kind: u32,
    session_id: &str,
    text: &str,
    confidence: f32,
) -> Result<VoiceEvent, Status> {
    Ok(VoiceEvent {
        event_kind: kind,
        session_id: session_id.to_string(),
        text: text.to_string(),
        user_id: String::new(),
        confidence,
        pilot: None,
        error: String::new(),
        status_message: String::new(),
        timestamp_ms: now_ms()?,
    })
}

fn event_user(
    kind: u32,
    session_id: &str,
    user_id: &str,
    confidence: f32,
    status_message: &str,
) -> Result<VoiceEvent, Status> {
    Ok(VoiceEvent {
        event_kind: kind,
        session_id: session_id.to_string(),
        text: String::new(),
        user_id: user_id.to_string(),
        confidence,
        pilot: None,
        error: String::new(),
        status_message: status_message.to_string(),
        timestamp_ms: now_ms()?,
    })
}

/// Preserve the original failure when its event cannot be timestamped.
pub(crate) fn event_error(session_id: &str, error: &str) -> Result<VoiceEvent, Status> {
    let timestamp_ms = now_ms()
        .map_err(|clock| Status::new(clock.code(), format!("{error}; {}", clock.message())))?;
    Ok(VoiceEvent {
        event_kind: KIND_ERROR,
        session_id: session_id.to_string(),
        text: String::new(),
        user_id: String::new(),
        confidence: 0.0,
        pilot: None,
        error: error.to_string(),
        status_message: String::new(),
        timestamp_ms,
    })
}

fn is_mock_mode() -> bool {
    std::env::var("ROBONIX_LIAISON_VOICE_MOCK")
        .map(|v| matches!(v.as_str(), "1" | "true" | "yes" | "on"))
        .unwrap_or(false)
        || std::env::var("ROBONIX_LIAISON_VOICE_MOCK_TEXT").is_ok()
}

fn mock_transcript() -> String {
    std::env::var("ROBONIX_LIAISON_VOICE_MOCK_TEXT")
        .unwrap_or_else(|_| "Hello, please introduce yourself.".to_string())
}

pub(crate) fn now_ms() -> Result<u64, Status> {
    Ok(now_ns()? / 1_000_000)
}

fn now_ns() -> Result<u64, Status> {
    robonix_chronos_clock::reference_timestamp_ns()
        .map_err(|error| Status::unavailable(format!("Chronos time read failed: {error}")))
}

// Diagnostic recording must not fail a voice turn when its clock is unavailable.
fn save_voice_recording(session_id: &str, pcm: &[u8], sample_rate: u32) -> Option<PathBuf> {
    let dump_dir = std::env::var("ROBONIX_LIAISON_VOICE_SAVE_DIR")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "/tmp".to_string());
    let dir = Path::new(&dump_dir);
    if fs::create_dir_all(dir).is_err() {
        return None;
    }
    let ts = match now_ms() {
        Ok(timestamp) => timestamp,
        Err(error) => {
            warn!("[liaison/voice] skipping recording: {error}");
            return None;
        }
    };
    let session_id: String = session_id
        .bytes()
        .map(|byte| {
            if byte.is_ascii_alphanumeric() || matches!(byte, b'_' | b'-') {
                char::from(byte).to_string()
            } else {
                format!("%{byte:02X}")
            }
        })
        .collect();
    let file_name = format!("voice_{}_{}.wav", session_id, ts);
    let path = dir.join(file_name);
    if write_wav(&path, pcm, sample_rate).is_ok() {
        Some(path)
    } else {
        None
    }
}

fn write_wav(path: &Path, pcm: &[u8], sample_rate: u32) -> Result<(), std::io::Error> {
    use std::io::Write;
    const CHANNELS: u16 = 1;
    const BITS_PER_SAMPLE: u16 = 16;
    let data_size = pcm.len() as u32;
    let file_size = 36 + data_size;
    let byte_rate = sample_rate * CHANNELS as u32 * (BITS_PER_SAMPLE as u32) / 8;
    let block_align = CHANNELS * BITS_PER_SAMPLE / 8;

    let mut buf = Vec::with_capacity(44 + pcm.len());
    buf.extend_from_slice(b"RIFF");
    buf.extend_from_slice(&file_size.to_le_bytes());
    buf.extend_from_slice(b"WAVE");
    buf.extend_from_slice(b"fmt ");
    buf.extend_from_slice(&16u32.to_le_bytes());
    buf.extend_from_slice(&1u16.to_le_bytes());
    buf.extend_from_slice(&CHANNELS.to_le_bytes());
    buf.extend_from_slice(&sample_rate.to_le_bytes());
    buf.extend_from_slice(&byte_rate.to_le_bytes());
    buf.extend_from_slice(&block_align.to_le_bytes());
    buf.extend_from_slice(&BITS_PER_SAMPLE.to_le_bytes());
    buf.extend_from_slice(b"data");
    buf.extend_from_slice(&data_size.to_le_bytes());
    buf.extend_from_slice(pcm);

    let mut options = fs::OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    options.open(path)?.write_all(&buf)
}

/// Apply a partial delta or replace it with the complete final transcript.
fn accumulate_asr_text(accumulated: &mut String, text: &str, is_final: bool) {
    if is_final {
        accumulated.clear();
    }
    accumulated.push_str(text);
}

/// RMS amplitude used by the silence detector; ignores an incomplete trailing
/// sample and returns 0.0 when there are no complete samples.
fn pcm_rms_s16le(data: &[u8]) -> f32 {
    let n = data.len() / 2;
    if n == 0 {
        return 0.0;
    }
    let (chunks, _) = data.as_chunks::<2>();
    let sum_sq: f64 = chunks
        .iter()
        .map(|b| i16::from_le_bytes(*b) as f64)
        .map(|s| s * s)
        .sum();
    (sum_sq / n as f64).sqrt() as f32
}

#[cfg(test)]
mod tests {
    #[cfg(target_os = "linux")]
    mod clock_faults {
        include!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../chronos/clock/tests/support/mod.rs"
        ));
    }

    #[test]
    #[cfg(target_os = "linux")]
    /// Event and audio timestamps reject clock faults, including error-event timestamps.
    fn clock_errors_return_status_without_events() {
        clock_faults::run_case(
            "voice::tests::clock_errors_return_status_without_events",
            || {
                for mode in [1, 2, 4] {
                    clock_faults::mode(mode);
                    assert_eq!(
                        event_status(KIND_SESSION_STARTED, "s", "start")
                            .unwrap_err()
                            .code(),
                        tonic::Code::Unavailable
                    );
                    let error = event_error("s", "voice error").unwrap_err();
                    assert_eq!(error.code(), tonic::Code::Unavailable);
                    assert!(error.message().contains("voice error"));
                    assert!(error.message().contains("Chronos time read failed"));
                    assert!(save_voice_recording("s", &[], 16_000).is_none());
                    assert!(now_ns().is_err());
                    clock_faults::mode(0);
                    assert!(
                        event_status(KIND_SESSION_STARTED, "s", "start")
                            .unwrap()
                            .timestamp_ms
                            > 0
                    );
                }
            },
        );
    }

    use super::*;

    #[test]
    fn guarded_voice_requires_a_successful_known_match_with_a_valid_score() {
        let matched = voiceprint::IdentifyResponse {
            is_known: true,
            user_id: "operator".into(),
            confidence: 0.8,
            ..Default::default()
        };
        assert!(guarded_match(Some(&matched)).is_ok());
        assert!(guarded_match(None).is_err());
        for invalid in [
            voiceprint::IdentifyResponse {
                is_known: false,
                ..matched.clone()
            },
            voiceprint::IdentifyResponse {
                error: "recognition unavailable".into(),
                ..matched.clone()
            },
            voiceprint::IdentifyResponse {
                user_id: String::new(),
                ..matched.clone()
            },
            voiceprint::IdentifyResponse {
                confidence: f32::NAN,
                ..matched.clone()
            },
            voiceprint::IdentifyResponse {
                confidence: f32::INFINITY,
                ..matched
            },
        ] {
            assert!(guarded_match(Some(&invalid)).is_err());
        }
    }

    #[test]
    fn signed_voice_requires_the_local_speaker_allowlist_when_enabled() {
        let mut access = AccessControlConfig {
            enabled: true,
            allowed_users: ["voice:alice".to_string(), "local:bob".to_string()].into(),
            voice_threshold: 0.7,
        };
        let account = User {
            user_id: "account-id".into(),
            ..Default::default()
        };
        let mut matched = voiceprint::IdentifyResponse {
            user_id: "local:bob".into(),
            confidence: 0.8,
            is_known: true,
            ..Default::default()
        };
        assert!(
            authorize_speaker(
                &access,
                "voice:alice",
                Some(&matched),
                Some(account.clone())
            )
            .is_err()
        );
        matched.user_id = "alice".into();
        let principal =
            authorize_speaker(&access, "", Some(&matched), Some(account.clone())).unwrap();
        assert_eq!(principal.user_id, "account-id");
        assert_eq!(principal.access.method, "voiceprint");
        matched.error = "recognition unavailable".into();
        assert!(authorize_speaker(&access, "", Some(&matched), Some(account.clone())).is_err());
        access.enabled = false;
        assert_eq!(
            authorize_speaker(&access, "", None, Some(account))
                .unwrap()
                .access
                .method,
            "session"
        );
    }

    #[test]
    fn finishing_a_capture_requires_its_owner_and_preserves_a_running_registration() {
        let id = "capture-owner-test";
        let alice = CaptureRegistration::start(id, Some("alice")).unwrap();
        assert!(CaptureRegistration::start(id, Some("bob")).is_err());
        assert!(!finish_capture(id, Some("bob")));
        assert!(!finish_capture(id, None));
        assert!(!alice.finish.load(Ordering::Relaxed));
        assert!(finish_capture(id, Some("alice")));
        assert!(alice.finish.load(Ordering::Relaxed));
        drop(alice);
        assert!(!finish_capture(id, Some("alice")));
        let _anonymous = CaptureRegistration::start(id, None).unwrap();
        assert!(finish_capture(id, None));
    }

    #[test]
    fn final_asr_replaces_partial_words_and_can_clear_them() {
        let mut transcript = String::new();
        accumulate_asr_text(&mut transcript, "open the ", false);
        accumulate_asr_text(&mut transcript, "kitchen", false);
        accumulate_asr_text(&mut transcript, "open the bedroom", true);
        assert_eq!(transcript, "open the bedroom");
        accumulate_asr_text(&mut transcript, "", true);
        assert!(transcript.is_empty());
    }

    #[test]
    #[cfg(target_os = "linux")]
    fn recording_ids_remain_in_save_directory() {
        let directory = tempfile::tempdir().unwrap();
        let dump = directory.path().join("dump");
        clock_faults::run_case_with_env(
            "voice::tests::recording_ids_remain_in_save_directory",
            &[("ROBONIX_LIAISON_VOICE_SAVE_DIR", dump.as_os_str())],
            || {
                let dump =
                    PathBuf::from(std::env::var_os("ROBONIX_LIAISON_VOICE_SAVE_DIR").unwrap());
                fs::create_dir_all(dump.join("voice_probe")).unwrap();
                for session in [
                    "probe/../../escaped",
                    "/tmp/escaped",
                    "a\\b",
                    "a%2Fb",
                    "plain-id",
                ] {
                    let path = save_voice_recording(session, &[0, 0], 16_000).unwrap();
                    assert_eq!(path.parent(), Some(dump.as_path()));
                    use std::os::unix::fs::PermissionsExt;
                    assert_eq!(fs::metadata(&path).unwrap().permissions().mode() & 0o077, 0);
                    assert!(
                        path.file_name()
                            .unwrap()
                            .to_string_lossy()
                            .starts_with("voice_")
                    );
                    let bytes = fs::read(&path).unwrap();
                    assert!(bytes.starts_with(b"RIFF"));
                    assert!(write_wav(&path, &[1, 2], 16_000).is_err());
                    assert_eq!(fs::read(&path).unwrap(), bytes);
                }
                assert!(!fs::read_dir(dump.parent().unwrap()).unwrap().any(|entry| {
                    entry
                        .unwrap()
                        .file_name()
                        .to_string_lossy()
                        .starts_with("escaped_")
                }));
                let outside = dump.parent().unwrap().join("outside.wav");
                fs::write(&outside, b"keep").unwrap();
                let link = dump.join("linked.wav");
                std::os::unix::fs::symlink(&outside, &link).unwrap();
                assert!(write_wav(&link, &[0, 0], 16_000).is_err());
                assert_eq!(fs::read(&outside).unwrap(), b"keep");
            },
        );
    }

    #[test]
    fn fallback_user_id_normalises_hint() {
        let hint = "liukaile";
        let normalised = if hint.is_empty() {
            "voice:unknown".to_string()
        } else if hint.starts_with("voice:") || hint.starts_with("local:") {
            hint.to_string()
        } else {
            format!("voice:{hint}")
        };
        assert_eq!(normalised, "voice:liukaile");
    }

    #[test]
    fn build_task_injects_user_id_into_context() {
        let task = build_task(
            "sess-1",
            "hello",
            &VoicePrincipal {
                user_id: "user-alice".to_string(),
                username: "alice".to_string(),
                display_name: "Alice".to_string(),
                roles: vec!["user".to_string()],
                access: AccessContext {
                    method: "voiceprint".to_string(),
                    confidence: 0.9,
                    reason: "matched".to_string(),
                },
            },
            &[],
            r#"{"foo":"bar","session_token":"caller-supplied-secret"}"#,
            "validated-session",
        )
        .unwrap();
        let v: serde_json::Value = serde_json::from_str(&task.context_json).unwrap();
        assert_eq!(v["user_id"], "user-alice");
        assert_eq!(v["username"], "alice");
        assert_eq!(v["display_name"], "Alice");
        assert_eq!(v["roles"], serde_json::json!(["user"]));
        assert_eq!(v["voice_session"], true);
        assert_eq!(v["access"]["allowed"], true);
        assert_eq!(v["access"]["method"], "voiceprint");
        assert_eq!(v["foo"], "bar");
        assert!(v.get("session_token").is_none());
        assert_eq!(task.auth_session_token, "validated-session");
    }

    #[test]
    fn accumulate_text_collects_chunks_and_final() {
        let mut buf = String::new();
        accumulate_text(
            &PilotEvent {
                event_kind: 0,
                session_id: "s".into(),
                text_chunk: "hello ".into(),
                plan: None,
                batch_result: None,
                status: None,
                final_text: String::new(),
                node_state: None,
                task_state: None,
            },
            &mut buf,
        );
        accumulate_text(
            &PilotEvent {
                event_kind: 0,
                session_id: "s".into(),
                text_chunk: "world".into(),
                plan: None,
                batch_result: None,
                status: None,
                final_text: String::new(),
                node_state: None,
                task_state: None,
            },
            &mut buf,
        );
        assert_eq!(buf, "hello world");
    }

    #[test]
    fn final_text_is_spoken_without_text_chunks() {
        assert_eq!(
            tts_boundary_text(4, String::new(), "final answer"),
            Some("final answer".to_string())
        );
    }

    #[test]
    fn status_flushes_progress_without_requiring_final_text() {
        assert!(is_narration_boundary(3));
        assert_eq!(
            tts_boundary_text(3, "still navigating".to_string(), ""),
            Some("still navigating".to_string())
        );
    }

    #[test]
    fn barge_in_metadata_is_explicit_not_inferred_from_voice_mode() {
        assert!(context_flag(r#"{"barge_in":true}"#, "barge_in"));
        assert!(!context_flag(r#"{"interaction_mode":"voice"}"#, "barge_in"));
        assert!(!context_flag("not json", "barge_in"));
    }

    #[tokio::test]
    async fn dropping_voice_stream_aborts_session_task() {
        let (_tx, rx) = mpsc::channel(1);
        let task = tokio::spawn(std::future::pending::<()>());
        let abort = task.abort_handle();
        let stream = VoiceSessionStream {
            inner: ReceiverStream::new(rx),
            task,
        };
        drop(stream);
        tokio::task::yield_now().await;
        assert!(abort.is_finished());
    }

    #[tokio::test]
    async fn dropping_abort_guard_aborts_nested_mic_pump() {
        let task = tokio::spawn(std::future::pending::<()>());
        let abort = task.abort_handle();
        drop(AbortOnDrop(abort.clone()));
        tokio::task::yield_now().await;
        assert!(abort.is_finished());
        let _ = task.await;
    }
}
