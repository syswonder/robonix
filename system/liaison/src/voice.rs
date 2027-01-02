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
//   robonix/service/speech/asr_stream.RecognizeStream → transcript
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
//   (if tts_enabled)  speech broker robonix/service/speech/speak → background run (returns run_id)
//                     (poll robonix/service/speech/speak/status; stop with robonix/service/speech/speak/cancel)
//       │
//       ▼
//   VoiceEvent { kind=SESSION_DONE }
//
// Mock mode (`ROBONIX_LIAISON_VOICE_MOCK=1` or `ROBONIX_LIAISON_VOICE_MOCK_TEXT`):
// skip mic+ASR, use a canned transcript so the link can be exercised without
// audio hardware. This is what the demo script uses by default.

use anyhow::{Context as _, Result};
use futures::Stream;
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::{Channel, Mcp};
use serde_json::json;
use std::fs;
use std::path::{Path, PathBuf};
use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::task::{Context, Poll};
use std::time::Duration;
use tokio::sync::{Mutex, mpsc, watch};
use tokio_stream::{StreamExt, wrappers::ReceiverStream};
use tonic::{Status, metadata::MetadataMap};
use uuid::Uuid;

use crate::channel;
use crate::channel::CapabilityChannel;
use crate::keystone_gateway::KeystoneGateway;
use crate::pb::asr::ServiceSpeechAsrStream;
use crate::pb::audio::PrimitiveAudioMic;
use crate::pb::keystone::User;
use crate::pb::liaison::{StartVoiceSessionRequest, VoiceEvent};
use crate::pb::pilot::{PilotEvent, Task};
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

/// The contract the speech service's playback broker serves.
pub(crate) const SPEAK_CONTRACT: &str = "robonix/service/speech/speak";

/// The cancel companion of the speech broker, addressed directly.
const CANCEL_CONTRACT: &str = "robonix/service/speech/speak/cancel";

/// Overall bound on waiting for a speech run to reach a terminal state.
///
/// `Channel::status` has no timeout of its own — Atlas bounds connect and
/// close only — so a speech service that accepts the connection and never
/// answers would otherwise park `wait_for_terminal`, and with it
/// `play_prompt`, forever. Same bound as the session drain deadline, so a
/// waiter cannot outlive the session that owns it.
const SPEAK_TERMINAL_WAIT: Duration = Duration::from_secs(300);

/// The speech runs one voice session still owns.
///
/// The registry holds the plain channel: it is a cancel handle, not the
/// owner of the connection. The waiter task owns the `CapabilityChannel`
/// guard that closes the connection when the run ends.
type RunRegistry = Arc<Mutex<Vec<Channel<Mcp>>>>;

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
const DEFAULT_ASR_LANGUAGE: &str = "";
const DEFAULT_AUDIO_ENCODING: &str = "pcm_s16le";
const DEFAULT_AUDIO_SAMPLE_RATE: u32 = 16_000;

/// Capture finish signals keyed by session ID. Stopping the microphone pump
/// closes the ASR input so the provider can flush its final transcript.
static ACTIVE_CAPTURES: std::sync::LazyLock<
    std::sync::Mutex<std::collections::HashMap<String, ActiveCapture>>,
> = std::sync::LazyLock::new(|| std::sync::Mutex::new(std::collections::HashMap::new()));

/// One microphone capture that its owning account can finish early.
struct ActiveCapture {
    /// Authenticated Keystone user, absent when Liaison runs without Keystone.
    owner: Option<String>,
    /// Signals the running microphone pump to finish the captured utterance.
    finish: watch::Sender<bool>,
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
            capture.finish.send_replace(true);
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
    finish: watch::Sender<bool>,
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
        let (finish, _) = watch::channel(false);
        entry.insert(ActiveCapture {
            owner: owner.map(str::to_owned),
            finish: finish.clone(),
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

/// Keeps a stream pump from outliving its caller.
pub(crate) struct AbortOnDrop(
    /// Handle used to stop the pump task.
    pub(crate) tokio::task::AbortHandle,
);

impl Drop for AbortOnDrop {
    fn drop(&mut self) {
        self.0.abort();
    }
}

struct VoiceSessionStream {
    /// The session's event stream.
    inner: ReceiverStream<Result<VoiceEvent, Status>>,
    /// The session orchestration task.
    task: tokio::task::JoinHandle<()>,
    /// The speech runs this session still owns.
    outstanding: RunRegistry,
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
        // An abandoned turn must not leave the robot talking: cancel every
        // run this session still owns.
        let outstanding = self.outstanding.clone();
        let Ok(handle) = tokio::runtime::Handle::try_current() else {
            return;
        };
        handle.spawn(async move {
            let runs = std::mem::take(&mut *outstanding.lock().await);
            for channel in runs {
                let _ = channel.cancel().await;
            }
        });
    }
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
pub async fn start_voice_session(
    req: StartVoiceSessionRequest,
    atlas: Arc<Mutex<AtlasClient>>,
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
    let outstanding: RunRegistry = Arc::new(Mutex::new(Vec::new()));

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
    let outstanding_for_task = outstanding.clone();
    let task = tokio::spawn(async move {
        let outcome = run_session(
            req,
            session_id_for_task.clone(),
            record_seconds,
            language,
            atlas,
            access,
            keystone,
            tx.clone(),
            outstanding_for_task.clone(),
        )
        .await;

        // The session is not done while it is still speaking: each waiter
        // removes its run from the registry once the run is terminal. The
        // wait is bounded, so a speech service that stopped answering
        // cannot hold the session open forever.
        let drain_deadline = std::time::Instant::now() + SPEAK_TERMINAL_WAIT;
        while !outstanding_for_task.lock().await.is_empty() {
            if std::time::Instant::now() >= drain_deadline {
                warn!(
                    "[liaison/voice] session '{session_id_for_task}' still has speech runs \
                     after {}s; ending the session anyway",
                    SPEAK_TERMINAL_WAIT.as_secs()
                );
                break;
            }
            tokio::time::sleep(Duration::from_millis(200)).await;
        }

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
        outstanding: outstanding.clone(),
    })
}

#[allow(clippy::too_many_arguments)]
async fn run_session(
    req: StartVoiceSessionRequest,
    session_id: String,
    record_seconds: u32,
    language: String,
    atlas: Arc<Mutex<AtlasClient>>,
    access: Arc<AccessControlConfig>,
    keystone: Option<(Arc<KeystoneGateway>, User)>,
    tx: mpsc::Sender<Result<VoiceEvent, Status>>,
    outstanding: RunRegistry,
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

    let guarded = keystone
        .as_ref()
        .is_some_and(|(_, user)| user.voice_guard_enabled);
    let identify = access.enabled || guarded || keystone.is_none();
    let identity = if identify {
        let voiceprint = if access.enabled || guarded {
            let provider = std::env::var("ROBONIX_VOICEPRINT_PROVIDER_ID")
                .unwrap_or_else(|_| "voiceprint".into());
            Ok(
                channel::connect_provider::<voiceprint::ServiceVoiceprintIdentify>(
                    &atlas, &provider,
                )
                .await?,
            )
        } else {
            channel::connect::<voiceprint::ServiceVoiceprintIdentify>(
                &atlas,
                &req.voiceprint_node_id,
            )
            .await
        };
        identify_user(
            voiceprint,
            &audio_pcm,
            &req.client_user_id,
            &session_id,
            &tx,
        )
        .await?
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

    match channel::submit_task(&atlas, task).await {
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
                            if let Err(error) = start_narration(
                                &atlas,
                                &req.tts_node_id,
                                &req.speaker_node_id,
                                &s,
                                &session_id,
                                &tx,
                                &outstanding,
                            )
                            .await
                            {
                                let _ = tx.send(Ok(tts_skipped(&session_id, &error)?)).await;
                            }
                            info!(
                                "[profile] tts+play +{} ms ({} chars spoken)",
                                t_tts.elapsed().as_millis(),
                                say_chars
                            );
                        }
                    }
                    Err(e) => {
                        let status = super::preserve_pilot_status(&e, tonic::Code::Internal);
                        anyhow::bail!("Pilot stream error: {}", status.message());
                    }
                }
            }
        }
        Err(e) => {
            return Err(e);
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
        && let Err(error) = start_narration(
            &atlas,
            &req.tts_node_id,
            &req.speaker_node_id,
            &tail,
            &session_id,
            &tx,
            &outstanding,
        )
        .await
    {
        let _ = tx.send(Ok(tts_skipped(&session_id, &error)?)).await;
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
    let asr = channel::connect::<ServiceSpeechAsrStream>(atlas, asr_pin).await?;

    let mut metadata = MetadataMap::new();
    if barge_in {
        metadata.insert(
            "x-robonix-barge-in",
            "true".parse().expect("static metadata value"),
        );
    }
    // The previous stream may still be releasing the exclusive microphone;
    // retry briefly instead of failing the turn with a busy device.
    let mut tries = 0;
    let (mic, mut mic_stream) = loop {
        let mic = channel::connect::<PrimitiveAudioMic>(atlas, mic_pin).await?;
        match mic.call_with_metadata((), metadata.clone()).await {
            Ok(stream) => break (mic, stream),
            Err(error) if channel::rejected_as_busy(&error) && tries < 10 => {
                tries += 1;
                tokio::time::sleep(Duration::from_millis(100)).await;
            }
            Err(error) => return Err(error.context("mic rpc failed")),
        }
    };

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

    let mut finish_rx = capture.finish.subscribe();
    let _ = tx
        .send(Ok(event_status(
            KIND_RECORDING_STARTED,
            session_id,
            &format!(
                "streaming mic {} → asr_stream {}",
                mic.provider_id, asr.provider_id
            ),
        )?))
        .await;

    // Mic pump — drains the mic gRPC stream into the asr_req sender,
    // accumulates raw PCM, runs silence-VAD on each chunk, stops on
    // (whichever first):
    //   1. max_seconds hard ceiling
    //   2. mic stream EOF / error
    //   3. silence-VAD end-of-utterance (after speech then quiet)
    //   4. outer task drops asr_req_rx (server already returned FINAL)
    //   5. an explicit finish request (see ACTIVE_CAPTURES)
    let pump_mic = (*mic).clone();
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
            let active_deadline = if has_spoken {
                deadline
            } else {
                deadline.min(no_speech_deadline)
            };
            let item = tokio::select! {
                biased;
                _ = finish_rx.wait_for(|finished| *finished) => break,
                _ = tokio::time::sleep_until(active_deadline) => break,
                item = mic_stream.next() => item,
            };
            match item {
                Some(Ok(chunk)) => {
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
                    let send_deadline = if has_spoken {
                        deadline
                    } else {
                        active_deadline
                    };
                    let forwarded = tokio::select! {
                        biased;
                        _ = finish_rx.wait_for(|finished| *finished) => false,
                        _ = tokio::time::sleep_until(send_deadline) => false,
                        result = asr_req_tx.send(asr_chunk) => result.is_ok(),
                    };
                    if !forwarded {
                        break;
                    }
                    if has_spoken && silence_secs >= VAD_END_SILENCE_SECS {
                        // Drops asr_req_tx → server sees stream EOF →
                        // ASR emits its final transcript → outer loop
                        // collects the final transcript and breaks.
                        break;
                    }
                }
                None => break,
                Some(Err(error)) => {
                    warn!("[liaison] microphone stream failed: {error:#}");
                    break;
                }
            }
        }
        drop(asr_req_tx);
        drop(mic_stream);
        if let Err(error) = pump_mic.close().await {
            warn!("[liaison] close microphone channel: {error:#}");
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
    let mut asr_events = asr
        .call(Box::pin(asr_req_stream))
        .await
        .context("asr_stream rpc failed")?;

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
    pump_handle.abort();
    let _ = pump_handle.await;
    drop(capture);
    drop(asr_events);
    drop(asr);
    mic.close().await.context("close microphone channel")?;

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
    channel: Result<channel::CapabilityChannel<voiceprint::ServiceVoiceprintIdentify>>,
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

    let channel = match channel {
        Ok(channel) => channel,
        Err(error) => {
            warn!("[voice] voiceprint provider unavailable: {error:#}; using hint {fallback}");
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

    let request = voiceprint::IdentifyRequest {
        audio_data: audio_pcm.to_vec(),
        encoding: DEFAULT_AUDIO_ENCODING.to_string(),
        sample_rate_hz: DEFAULT_AUDIO_SAMPLE_RATE,
    };

    let response = channel.call(request).await;
    drop(channel);
    match response {
        Ok(resp) => {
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

fn tts_skipped(session_id: &str, error: &anyhow::Error) -> Result<VoiceEvent, Status> {
    let code = error
        .downcast_ref::<Status>()
        .map(Status::code)
        .unwrap_or(tonic::Code::Internal);
    warn!("[liaison/voice] speech synthesis or playback failed ({code:?})");
    event_status(KIND_TTS_DONE, session_id, "tts skipped")
}

/// Start one speech run through the speech service's playback broker.
///
/// The broker owns the speaker lease, so the run queues behind whatever is
/// already playing instead of racing it. Returns the run id and the channel
/// that tracks it.
async fn start_speech_run(
    atlas: &Arc<Mutex<AtlasClient>>,
    speech_pin: &str,
    target: &str,
    text: &str,
) -> Result<(String, CapabilityChannel<Mcp>)> {
    let channel = channel::connect_contract::<Mcp>(atlas, speech_pin, SPEAK_CONTRACT)
        .await
        .map_err(|error| anyhow::anyhow!("connect speak channel: {error:#}"))?;
    let reply = channel
        .call(json!({"target": target, "text": text}))
        .await
        .map_err(|error| anyhow::anyhow!("speak call failed: {error:#}"))?;
    if reply.get("accepted") == Some(&serde_json::Value::Bool(false)) {
        let detail = reply
            .get("detail")
            .and_then(|value| value.as_str())
            .unwrap_or_default();
        anyhow::bail!("speak rejected: {detail}");
    }
    let run_id = channel
        .run_id()
        .filter(|id| !id.is_empty())
        .ok_or_else(|| anyhow::anyhow!("speak returned no run_id"))?;
    Ok((run_id, channel))
}

/// Silence the robot: stop every playing speech run and discard every
/// queued one.
///
/// The empty `run_id` is the dev guide's "stop everything" form
/// (`docs/docs/developer-guide.md:1125`). It is used here because the
/// caller does not own the run it wants to stop — the narration belongs
/// to the session that is being steered.
///
/// Two properties of that form are worth knowing before changing it: it
/// only reaches the runs that exist at the moment of the call, and it
/// reaches all of them, so speech that belongs to another surface is
/// stopped too.
pub(crate) async fn cancel_playback(
    atlas: &Arc<Mutex<AtlasClient>>,
    speech_pin: &str,
) -> Result<()> {
    let channel = channel::connect_contract::<Mcp>(atlas, speech_pin, CANCEL_CONTRACT)
        .await
        .map_err(|error| anyhow::anyhow!("connect cancel channel: {error:#}"))?;
    let reply = channel.call(json!({ "run_id": "" })).await;
    let _ = channel.close().await;
    let reply = reply.map_err(|error| anyhow::anyhow!("speak cancel failed: {error:#}"))?;
    // `accepted=false` means "nothing was playing" — a normal answer for a
    // cancel, not a failure.
    let accepted = reply
        .get("accepted")
        .and_then(|value| value.as_bool())
        .unwrap_or(true);
    let detail = reply
        .get("detail")
        .and_then(|value| value.as_str())
        .unwrap_or_default();
    info!("[liaison/voice] playback cancel accepted={accepted}: {detail}");
    Ok(())
}

/// Whether a reported run state means the run has ended.
///
/// The dev guide's task states, compared case-insensitively.
fn is_terminal_run_state(state: &str) -> bool {
    matches!(
        state.to_ascii_uppercase().as_str(),
        "SUCCEEDED" | "FAILED" | "CANCELED" | "CANCELLED" | "TIMEOUT"
    )
}

/// Whether a reported run state is one the dev guide defines.
///
/// A missing or unknown state must fail the caller rather than leave it
/// waiting for a state that will never come.
fn is_known_run_state(state: &str) -> bool {
    matches!(
        state.to_ascii_uppercase().as_str(),
        "PENDING"
            | "RUNNING"
            | "PAUSED"
            | "SUCCEEDED"
            | "FAILED"
            | "CANCELED"
            | "CANCELLED"
            | "TIMEOUT"
    )
}

/// Poll a run until it reaches a terminal state. Returns `(state, detail)`.
async fn wait_for_terminal(channel: &CapabilityChannel<Mcp>) -> (String, String) {
    // The poll loop runs inside a bound because `Channel::status` has no
    // timeout of its own: a speech service that stops answering would
    // otherwise park this waiter forever.
    let poll = async {
        loop {
            match channel.status().await {
                Ok(status) => {
                    let state = status
                        .get("state")
                        .and_then(|value| value.as_str())
                        .unwrap_or_default()
                        .to_string();
                    let detail = status
                        .get("detail")
                        .and_then(|value| value.as_str())
                        .unwrap_or_default()
                        .to_string();
                    if is_terminal_run_state(&state) {
                        return (state, detail);
                    }
                    if !is_known_run_state(&state) {
                        // The dev guide requires an unknown state to fail the
                        // caller, not to keep it waiting.
                        return ("FAILED".to_string(), format!("unknown run state: {state}"));
                    }
                }
                Err(error) => {
                    warn!("[liaison/voice] speak status failed: {error:#}");
                    return ("FAILED".to_string(), format!("status failed: {error:#}"));
                }
            }
            tokio::time::sleep(Duration::from_secs(1)).await;
        }
    };
    match tokio::time::timeout(SPEAK_TERMINAL_WAIT, poll).await {
        Ok(terminal) => terminal,
        Err(_) => (
            "TIMEOUT".to_string(),
            format!(
                "no terminal state within {}s",
                SPEAK_TERMINAL_WAIT.as_secs()
            ),
        ),
    }
}

/// Wait for one run and report its outcome as a `KIND_TTS_DONE` event.
async fn await_speech_run(
    channel: CapabilityChannel<Mcp>,
    run_id: String,
    session_id: String,
    tx: mpsc::Sender<Result<VoiceEvent, Status>>,
    outstanding: RunRegistry,
) {
    let (state, detail) = wait_for_terminal(&channel).await;
    let _ = channel.close().await;
    // A clock fault cannot propagate out of a detached waiter, so a failed
    // timestamp just skips the event the same way a `?` would elsewhere.
    if let Ok(event) = event_status(
        KIND_TTS_DONE,
        &session_id,
        &format!("run {run_id} {state}: {detail}"),
    ) {
        let _ = tx.send(Ok(event)).await;
    }
    // The handle is released only after the event was queued, so the session
    // cannot report itself done before the last run announced itself.
    outstanding
        .lock()
        .await
        .retain(|held| held.run_id() != Some(run_id.clone()));
}

/// Start one narration run and hand it to a waiter task.
///
/// The run is not awaited here: the Pilot event loop continues with the
/// next event, and the next narration segment queues behind this one on
/// the broker's speaker lease.
async fn start_narration(
    atlas: &Arc<Mutex<AtlasClient>>,
    speech_pin: &str,
    speaker_pin: &str,
    text: &str,
    session_id: &str,
    tx: &mpsc::Sender<Result<VoiceEvent, Status>>,
    outstanding: &RunRegistry,
) -> Result<()> {
    let spoken_text = strip_markdown_for_tts(text);
    if spoken_text.is_empty() {
        return Ok(());
    }
    let (run_id, channel) = start_speech_run(atlas, speech_pin, speaker_pin, &spoken_text).await?;
    let _ = tx
        .send(Ok(event_status(
            KIND_TTS_STARTED,
            session_id,
            &format!(
                "speech run {run_id} started ({} chars)",
                spoken_text.chars().count()
            ),
        )?))
        .await;
    outstanding.lock().await.push((*channel).clone());
    let waiter_channel = channel;
    let waiter_run_id = run_id.clone();
    let waiter_session = session_id.to_string();
    let waiter_tx = tx.clone();
    let waiter_registry = outstanding.clone();
    tokio::spawn(async move {
        await_speech_run(
            waiter_channel,
            waiter_run_id,
            waiter_session,
            waiter_tx,
            waiter_registry,
        )
        .await;
    });
    Ok(())
}

///
/// The prompt goes through the same broker as the narration, so it queues
/// behind whatever is already playing instead of racing it.
pub(crate) async fn play_prompt(
    atlas: &Arc<Mutex<AtlasClient>>,
    speech_pin: &str,
    speaker_pin: &str,
    text: &str,
    session_id: &str,
) -> Result<()> {
    let (_run_id, channel) = start_speech_run(atlas, speech_pin, speaker_pin, text).await?;
    let (state, detail) = wait_for_terminal(&channel).await;
    let _ = channel.close().await;
    if !state.eq_ignore_ascii_case("SUCCEEDED") {
        anyhow::bail!("prompt {session_id} finished {state}: {detail}");
    }
    info!("[liaison/voice] prompt {session_id} finished {state}: {detail}");
    Ok(())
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

/// Convert GFM Markdown replies into natural plain text for TTS synthesis.
fn strip_markdown_for_tts(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut in_fence = false;
    for raw_line in input.lines() {
        let trimmed = raw_line.trim();
        if trimmed.starts_with("```") || trimmed.starts_with("~~~") {
            in_fence = !in_fence;
            continue;
        }
        if in_fence {
            continue;
        }
        if trimmed.is_empty() {
            continue;
        }
        // Skip horizontal rules and Markdown table alignment rows.
        if trimmed
            .chars()
            .all(|c| matches!(c, '-' | '*' | '_' | ':' | '|' | ' '))
            && (trimmed.contains("---") || trimmed.contains("***") || trimmed.contains("___"))
        {
            continue;
        }
        let mut line = trimmed;
        // Strip blockquote prefixes and GFM callout tags (`> [!NOTE]`).
        while let Some(rest) = line.strip_prefix('>') {
            line = rest.trim_start();
        }
        if line.starts_with("[!") && line.ends_with(']') && line.len() <= 16 {
            continue;
        }
        // Strip heading hashes.
        let without_hashes = line.trim_start_matches('#');
        if without_hashes.len() < line.len() && without_hashes.starts_with(' ') {
            line = without_hashes.trim_start();
        }
        // Strip list markers and task checkboxes.
        for prefix in [
            "- [x] ", "- [X] ", "- [ ] ", "* [x] ", "* [ ] ", "- ", "* ", "+ ",
        ] {
            if let Some(rest) = line.strip_prefix(prefix) {
                line = rest.trim_start();
                break;
            }
        }
        // Strip numbered list marker (`1. `).
        if let Some(dot_idx) = line.find(". ")
            && dot_idx > 0
            && dot_idx <= 3
            && line[..dot_idx].chars().all(|c| c.is_ascii_digit())
        {
            line = line[dot_idx + 2..].trim_start();
        }
        // Convert table rows into comma-separated spoken phrases.
        let owned_table;
        if line.starts_with('|') && line.ends_with('|') && line.len() > 2 {
            let cells: Vec<&str> = line
                .trim_matches('|')
                .split('|')
                .map(str::trim)
                .filter(|c| !c.is_empty())
                .collect();
            owned_table = cells.join(", ");
            line = &owned_table;
        }
        let cleaned = strip_inline_markdown_for_tts(line);
        let cleaned = cleaned.trim();
        if !cleaned.is_empty() {
            if !out.is_empty() {
                out.push(' ');
            }
            out.push_str(cleaned);
        }
    }
    out
}

fn strip_inline_markdown_for_tts(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let chars: Vec<char> = line.chars().collect();
    let mut i = 0;
    while i < chars.len() {
        // Inline image ![alt](url) or link [label](url) -> keep visible label.
        if (chars[i] == '!' && i + 1 < chars.len() && chars[i + 1] == '[') || chars[i] == '[' {
            let start = if chars[i] == '!' { i + 2 } else { i + 1 };
            if let Some(close_bracket) = chars[start..]
                .iter()
                .position(|&c| c == ']')
                .map(|p| start + p)
                && close_bracket + 1 < chars.len()
                && chars[close_bracket + 1] == '('
                && let Some(close_paren) = chars[close_bracket + 2..]
                    .iter()
                    .position(|&c| c == ')')
                    .map(|p| close_bracket + 2 + p)
            {
                for &ch in &chars[start..close_bracket] {
                    out.push(ch);
                }
                i = close_paren + 1;
                continue;
            }
        }
        // Strip bold/italic/strikethrough/code delimiters.
        if chars[i] == '`' {
            i += 1;
            continue;
        }
        if chars[i] == '*' || (chars[i] == '~' && i + 1 < chars.len() && chars[i + 1] == '~') {
            i += 1;
            continue;
        }
        out.push(chars[i]);
        i += 1;
    }
    out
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
    use robonix_atlas::pb as atlas_pb;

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
        assert!(!*alice.finish.borrow());
        assert!(finish_capture(id, Some("alice")));
        assert!(*alice.finish.borrow());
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
    fn strip_markdown_for_tts_cleans_gfm_blocks_for_speech() {
        let md = "## Status\n> [!NOTE]\n> **Explore** `done` with [map](https://example.com).\n\n| Metric | Value |\n| --- | --- |\n| Area | 17.25 m2 |\n\n```bash\nrbnx status\n```\n- [x] Returned home";
        let spoken = strip_markdown_for_tts(md);
        assert!(spoken.contains("Status"));
        assert!(spoken.contains("Explore done with map."));
        assert!(spoken.contains("Area, 17.25 m2"));
        assert!(spoken.contains("Returned home"));
        assert!(!spoken.contains("```"));
        assert!(!spoken.contains("rbnx status"));
        assert!(!spoken.contains("[!NOTE]"));
        assert!(!spoken.contains("**"));
        assert!(!spoken.contains("---"));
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
            outstanding: Arc::new(Mutex::new(Vec::new())),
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

    #[test]
    /// The dev guide's terminal states are recognised, and a state the guide
    /// does not define is neither terminal nor known.
    fn terminal_run_states_are_recognised() {
        for state in ["SUCCEEDED", "FAILED", "CANCELED", "CANCELLED", "TIMEOUT"] {
            assert!(is_terminal_run_state(state), "{state} is terminal");
            assert!(is_known_run_state(state), "{state} is a known state");
        }
        for state in ["PENDING", "RUNNING", "PAUSED"] {
            assert!(!is_terminal_run_state(state), "{state} is not terminal");
            assert!(is_known_run_state(state), "{state} is a known state");
        }
        for state in ["", "done", "speaking"] {
            assert!(!is_known_run_state(state), "{state} is not a known state");
        }
    }

    /// Stands in for the speech service's cancel companion: one MCP tool
    /// named `cancel` (the contract's leaf segment) that records the
    /// arguments it receives and answers the broker's accepted shape.
    #[derive(Clone)]
    struct CancelTool {
        /// Arguments of the last `cancel` call, None until one arrives.
        seen: Arc<std::sync::Mutex<Option<serde_json::Value>>>,
    }

    impl rmcp::ServerHandler for CancelTool {
        fn get_info(&self) -> rmcp::model::ServerInfo {
            rmcp::model::ServerInfo::new(
                rmcp::model::ServerCapabilities::builder()
                    .enable_tools()
                    .build(),
            )
        }

        async fn list_tools(
            &self,
            _request: Option<rmcp::model::PaginatedRequestParams>,
            _context: rmcp::service::RequestContext<rmcp::RoleServer>,
        ) -> Result<rmcp::model::ListToolsResult, rmcp::ErrorData> {
            let schema = rmcp::model::JsonObject::from_iter([
                ("type".to_string(), json!("object")),
                (
                    "properties".to_string(),
                    json!({"run_id": {"type": "string"}}),
                ),
            ]);
            Ok(rmcp::model::ListToolsResult::with_all_items(vec![
                rmcp::model::Tool::new(
                    "cancel",
                    "Cancel a previously accepted speech run.",
                    schema,
                ),
            ]))
        }

        async fn call_tool(
            &self,
            request: rmcp::model::CallToolRequestParams,
            _context: rmcp::service::RequestContext<rmcp::RoleServer>,
        ) -> Result<rmcp::model::CallToolResult, rmcp::ErrorData> {
            if request.name != "cancel" {
                return Err(rmcp::ErrorData::invalid_params("unknown tool", None));
            }
            *self.seen.lock().unwrap() = Some(serde_json::Value::Object(
                request.arguments.unwrap_or_default(),
            ));
            Ok(rmcp::model::CallToolResult::structured(json!({
                "accepted": true,
                "detail": "cancel requested",
            })))
        }
    }

    /// Serve one `CancelTool` over streamable HTTP on an ephemeral port and
    /// return the endpoint Atlas should advertise for it.
    async fn serve_cancel_tool(seen: Arc<std::sync::Mutex<Option<serde_json::Value>>>) -> String {
        let server = CancelTool { seen };
        let config = rmcp::transport::streamable_http_server::StreamableHttpServerConfig::default()
            .with_stateful_mode(false)
            .with_json_response(true);
        let mcp: rmcp::transport::streamable_http_server::StreamableHttpService<
            CancelTool,
            rmcp::transport::streamable_http_server::session::local::LocalSessionManager,
        > = rmcp::transport::streamable_http_server::StreamableHttpService::new(
            move || Ok(server.clone()),
            Default::default(),
            config,
        );
        let router = axum::Router::new().route_service("/mcp", mcp);
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let endpoint = format!(
            "http://127.0.0.1:{}/mcp",
            listener.local_addr().unwrap().port()
        );
        tokio::spawn(async move {
            axum::serve(listener, router).await.unwrap();
        });
        endpoint
    }

    /// One steering harness: the `CancelTool` on a real MCP wire, and an
    /// in-process Atlas whose contract registry is the repo's real
    /// `capabilities/` set and whose `speech-voice` provider serves
    /// `robonix/service/speech/speak/cancel` over MCP at the tool's endpoint.
    /// Returns the Atlas client and the Atlas server task (abort it when the
    /// test ends).
    async fn serve_cancel_harness(
        seen: Arc<std::sync::Mutex<Option<serde_json::Value>>>,
    ) -> (
        Arc<Mutex<AtlasClient>>,
        tokio::task::JoinHandle<anyhow::Result<()>>,
    ) {
        let endpoint = serve_cancel_tool(seen).await;
        let reserved = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = reserved.local_addr().unwrap();
        drop(reserved);
        let capabilities =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../capabilities");
        let contracts =
            robonix_atlas::contract_registry::ContractRegistry::load_from_capabilities_dir(
                &capabilities,
            )
            .unwrap();
        let registry = std::sync::Arc::new(robonix_atlas::service::AtlasRegistry::with_contracts(
            contracts,
        ));
        let server = tokio::spawn(robonix_atlas::service::serve_atlas(
            registry.clone(),
            address,
        ));
        let client =
            AtlasClient::connect_with_retry(address.to_string(), 50, Duration::from_millis(10))
                .await
                .unwrap();
        let atlas = Arc::new(Mutex::new(client));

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
        registry
            .declare(
                "speech-voice",
                CANCEL_CONTRACT,
                atlas_pb::Transport::Mcp,
                &endpoint,
                atlas_pb::TransportParams {
                    kind: Some(atlas_pb::transport_params::Kind::Mcp(atlas_pb::McpParams {
                        input_schema_json:
                            r#"{"type":"object","properties":{"run_id":{"type":"string"}}}"#.into(),
                    })),
                },
                "Cancel",
            )
            .await
            .unwrap();
        (atlas, server)
    }

    /// Read the arguments the harness's cancel tool has received so far.
    fn seen_arguments(
        seen: &Arc<std::sync::Mutex<Option<serde_json::Value>>>,
    ) -> Option<serde_json::Value> {
        seen.lock().unwrap().clone()
    }

    #[tokio::test]
    /// The steer wake's cancel reaches the cancel companion contract on the
    /// wire carrying the empty "stop everything" run_id.
    async fn cancel_playback_calls_the_cancel_companion_with_an_empty_run_id() {
        let seen: Arc<std::sync::Mutex<Option<serde_json::Value>>> =
            Arc::new(std::sync::Mutex::new(None));
        let (atlas, server) = serve_cancel_harness(Arc::clone(&seen)).await;

        cancel_playback(&atlas, "").await.unwrap();

        assert_eq!(
            seen_arguments(&seen).expect("the cancel tool was never called"),
            json!({ "run_id": "" })
        );

        server.abort();
        let _ = server.await;
    }

    #[tokio::test]
    /// The handsfree steer policy over the wire: a wake while a turn is
    /// active silences the robot through the cancel companion carrying the
    /// empty run_id, and an idle wake never calls the cancel at all.
    ///
    /// This test lives in this module because the MCP harness lives here;
    /// handsfree's own test module is linux-gated, and a harness there would
    /// be dead code (and a clippy failure) on other platforms.
    async fn steer_wake_silences_the_robot_over_the_wire() {
        let seen: Arc<std::sync::Mutex<Option<serde_json::Value>>> =
            Arc::new(std::sync::Mutex::new(None));
        let (atlas, server) = serve_cancel_harness(Arc::clone(&seen)).await;

        crate::handsfree::silence_robot_on_steer(false, &atlas, "speech-voice").await;
        assert!(
            seen_arguments(&seen).is_none(),
            "an idle wake must not cancel anything"
        );

        crate::handsfree::silence_robot_on_steer(true, &atlas, "speech-voice").await;
        assert_eq!(
            seen_arguments(&seen).expect("a steer wake never reached the cancel tool"),
            json!({ "run_id": "" })
        );

        server.abort();
        let _ = server.await;
    }
}
