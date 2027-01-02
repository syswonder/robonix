# robonix-liaison

Liaison is the user-input gateway in front of Pilot. It exposes one text/API submission path and one push-to-talk voice path, normalises identity metadata, applies optional access policy, then forwards accepted tasks to Pilot.

Liaison forwards Pilot gRPC statuses on text submissions and reports the Pilot error message on voice streams.

Liaison does not implement ASR, TTS, microphone capture, speaker output, or voiceprint itself. Those are separate providers discovered through Atlas. Liaison opens gRPC Channels through Atlas for Pilot, speech, voiceprint, and audio. It closes the microphone subscription when capture or wake-word listening ends. If Atlas returns gRPC `UNAVAILABLE` during Pilot channel setup, Liaison logs the cause and retries setup once after 100 ms. Once submission starts, Liaison never replays the task.

When Liaison drops a channel, it retries failed cleanup in the background with delays from one to thirty seconds. The channel counts against Atlas client capacity until cleanup succeeds.

## Architecture

Local task, voice-event, wake and speaker-output timestamps use the in-process Chronos reference clock. Read and quality failures are returned through the existing RPC or event error path without substituting a timestamp. Source audio stamps and monotonic timeout handling are preserved. No running Chronos service is required.

Hands-free turn failures are reported through error events or `last_error` without ending unrelated observer streams. If an error event cannot be timestamped, its original cause remains in the returned status and logs. Returning to listening preserves `last_error` until a successful wake clears it. Diagnostic WAV recording is skipped on clock failure; session IDs are encoded as one filename component so they cannot escape the configured save directory. Existing files and symbolic links are never overwritten by recording writes.

```
User
  │
  ├─ Text / API task
  │     │
  │     ▼
  │   robonix/system/liaison/submit
  │     │ normalize context_json.user_id
  │     │ optional access check
  │     ▼
  │   Pilot SubmitTask
  │     │
  │     ▼
  │   PilotEvent stream
  │
  └─ Voice session (F2 in rbnx chat, or a wake word in hands-free mode)
        │
        ▼
      robonix/system/liaison/voice
        │
        ├─ a steer wake (a wake word while a turn is active) first calls
        │    robonix/service/speech/speak/cancel with an empty run_id,
        │    so the robot goes quiet before the new recording starts
        ├─ robonix/primitive/audio/mic_stream
        │    ▲ robonix/system/liaison/voice/finish ends capture early
        ├─ robonix/service/speech/asr_stream
        ├─ optional robonix/service/voiceprint/identify
        ├─ voice access gate before Pilot/TTS/action
        ├─ build pilot::Task with text + context_json.user_id/access
        ├─ Pilot SubmitTask
        ├─ (if tts enabled) robonix/service/speech/speak narrates each
        │    answer through the playback broker; speak/status tracks each
        │    run, speak/cancel stops one
        ├─ optional speaker playback
        │
        ▼
      VoiceEvent stream
```

## Contracts

- `robonix/system/liaison/submit`: accepts a `pilot::Task` and streams `PilotEvent` responses back to the caller.
- `robonix/system/liaison/voice`: starts a voice session and streams `VoiceEvent` state, ASR, voiceprint, Pilot, and TTS progress.
- `robonix/system/liaison/voice/finish`: ends microphone capture for an in-flight voice session and submits the transcript recognized so far.
- `robonix/system/liaison/handsfree/set_enabled`: enables or disables the robot-local wake-word interaction mode.
- `robonix/system/liaison/handsfree/status`: reads the wake-word interaction state.
- `robonix/system/liaison/handsfree/events`: streams events from hands-free voice turns.

All six contracts are registered by the `liaison` provider id, which also declares the shared lifecycle Driver contract.

A voice turn normally ends on the ASR backend's own end-of-utterance detection. Continuous background noise can keep that from ever firing, which strands the speaker until `record_seconds` expires, so `voice/finish` offers the manual equivalent: capture stops, the ASR request stream is flushed, and the turn continues down the normal submission path. It is not an abort — dropping the `StartVoiceSession` stream is what discards a turn. Calling it for a session that already ended returns `ok=false`, which callers should treat as a benign race rather than an error.

A signed-in capture can be finished only by its opening account. When `require_keystone` is enabled, every capture requires a live Keystone session.

Clients should discover `voice/finish` through Atlas before offering a finish-capture control: a Liaison older than this contract simply never registers it, and the control belongs hidden rather than failing with `UNIMPLEMENTED`.

## Speech playback and the steer wake

Narration goes through the speech service's playback broker (`robonix/service/speech/speak`): each run queues behind whatever is already playing, `speak/status` reports a run's state, and `speak/cancel` stops one.

A wake word that arrives while a turn is still active (a steer wake) silences the robot before the new recording starts: Liaison calls `robonix/service/speech/speak/cancel` with an empty `run_id`, which stops every playing speech run and discards every queued one. The cancel happens at the wake, because the robot must not keep talking into the microphone it is about to record. `accepted=false` in the reply ("nothing was playing") is a normal answer, and a failed cancel is logged without aborting the turn — the user's speech matters more than the cancel.

Once the user finishes speaking the command and ASR emits its final transcript, hands-free speaks a random non-blank phrase from `handsfree_ack_text` (default `我在`, `我想想`, `等我想一下`; a single string is accepted too) while the turn is reasoning in the background. The acknowledgement tells the user the command was heard even when thinking takes a while, and it goes through the same speak broker as the reply so the reply queues behind it. The default phrases match the speech service's `tts_warm_phrases` so they play from the TTS cache warmed at boot instead of waiting for synthesis. Opening the microphone retries briefly while the previous stream is still releasing it (`RESOURCE_EXHAUSTED`), so the wake listener reconnects without a listening gap after a capture ends. <!-- i18n-ok: default Mandarin acknowledgement phrases -->

Two limits of that gesture, both properties of the broker rather than of the wake path:

- The cancel is **point in time**. It stops what is playing or queued at the wake. A reply that the steered turn produces *after* the wake — Pilot still inside its round trip when the word was spoken — is narrated when it arrives and will be heard by the recording that the wake just started.
- The cancel is **global**: every narration the broker owns is queued behind the same speaker, so it also stops speech that belongs to another surface, such as an operator chat that is reading its answer aloud.

The broker has no "suppress the runs that come next" form, so the first limit cannot be closed from the client with the current contract.

## Identity and access

Pilot `Task` does not have a top-level `user_id` field. Liaison stores the normalised identity in `Task.context_json.user_id`:

- when Keystone is required, both paths use the canonical Keystone account;
- otherwise, text/API defaults to `local:<os_user>` and voice uses `voice:<speaker_id>` from Voiceprint when available.

When `require_keystone` is enabled, text/API tasks require `context_json.session_token`; voice and hands-free requests use their `session_token` field. Both hands-free enable and disable require a valid session. Hands-free starts disabled until a client enables it. Status and event subscriptions for a signed-in hands-free session require the same account. Switching accounts closes the previous subscriptions and starts a separate Pilot session. Liaison forwards the authenticated account and token to Pilot. If the account enables voice guard, Liaison checks the match returned by the Atlas provider named in `ROBONIX_VOICEPRINT_PROVIDER_ID` (default `voiceprint`). Both Voiceprint and Keystone must accept the match for that account. Liaison sends signed-in text and voice turns only to the provider named in `ROBONIX_PILOT_PROVIDER_ID` (default `pilot`). Liaison discovers Pilot through Atlas for anonymous turns.

Liaison, Pilot, and Executor configure `require_keystone` independently. Liaison uses `connect_channel` for Keystone profile lookups and voice verification. It connects to the provider named by `ROBONIX_KEYSTONE_PROVIDER_ID` (default `keystone`) and dials `keystone_endpoint` directly if Channel setup fails. When Liaison allows anonymous requests, it still validates supplied voice and hands-free credentials to identify the capture owner. On text submissions, it forwards a supplied token to Pilot for validation.

Pilot binds each authenticated `session_id` to its opening Keystone account. When Liaison allows anonymous requests, its local voice allowlist also applies to signed-in voice and hands-free turns. Liaison uses the configured Voiceprint provider for the allowlist and any account voice guard. Pilot receives the signed-in account ID.

When Liaison does not require Keystone and `ROBONIX_LIAISON_ACCESS_ENABLED=1`:

- text/API tasks must carry, or be normalised to, a user id listed in `ROBONIX_LIAISON_ALLOWED_USERS`;
- voice turns may capture audio and run voiceprint first, but cannot enter Pilot, TTS, or any robot action unless voiceprint identifies an enrolled speaker above `ROBONIX_LIAISON_VOICE_THRESHOLD` and `voice:<speaker_id>` is allowed;
- a client-provided user hint is audit metadata only for the voice path and cannot bypass voiceprint.

Accepted tasks also get `context_json.access` metadata so downstream logs can distinguish allow-list and voiceprint grants.

## Mock mode

Mock mode skips real microphone and ASR and uses preset text. It is useful for checking Liaison/Pilot plumbing, but it is not a voice identity test.

```bash
ROBONIX_LIAISON_VOICE_MOCK=1 \
ROBONIX_LIAISON_VOICE_MOCK_TEXT="hello" \
robonix-liaison
```

## Environment Variables

| Variable                           | Default                             | Description                                                                                                   |
| ---------------------------------- | ----------------------------------- | ------------------------------------------------------------------------------------------------------------- |
| `ROBONIX_ATLAS`                    | `127.0.0.1:50051`                   | Atlas address                                                                                                 |
| `ROBONIX_LIAISON_REQUIRE_KEYSTONE` | `false`                             | Require a live login session for external text, control, push-to-talk voice, and hands-free requests          |
| `ROBONIX_KEYSTONE_ENDPOINT`        | (unset)                             | Optional Keystone connection fallback; it does not enable authentication                                      |
| `ROBONIX_SESSION_TOKEN`            | (unset)                             | Keystone login token attached to text, control, and push-to-talk voice requests by `rbnx chat` and `rbnx ask` |
| `ROBONIX_LIAISON_PORT`             | `50081`                             | Liaison listen port                                                                                           |
| `ROBONIX_LIAISON_VOICE_MOCK`       | (unset)                             | Set to `1` to skip real mic+ASR and use preset text                                                           |
| `ROBONIX_LIAISON_VOICE_MOCK_TEXT`  | `Hello, please introduce yourself.` | Text used in mock mode                                                                                        |
| `ROBONIX_LIAISON_SOURCE`           | (unset)                             | Set to `text` to enable the stdin text loop (headless)                                                        |
| `ROBONIX_LIAISON_ACCESS_ENABLED`   | `0`                                 | Set to `1` to require access before Pilot/TTS/action                                                          |
| `ROBONIX_LIAISON_ALLOWED_USERS`    | (empty)                             | Comma/space separated ids such as `local:alice,voice:alice`                                                   |
| `ROBONIX_LIAISON_VOICE_THRESHOLD`  | `0.55`                              | Minimum voiceprint confidence for a voice user to pass                                                        |
| `ROBONIX_LIAISON_VOICE_SAVE_DIR`   | `/tmp`                              | Directory for captured voice-session WAV files. Liaison creates them with owner-only access on Unix.          |

## TUI Shortcuts

| Key               | Function                                                     |
| ----------------- | ------------------------------------------------------------ |
| `Enter`           | Send text message                                            |
| `F2`              | Start voice conversation (VAD end, 10-second cap by default) |
| `Ctrl+V`          | During an active voice turn, record a voice steer            |
| `Esc`             | Interrupt the current turn (abort_turn)                      |
| `Ctrl+C`          | Quit                                                         |
| `PageUp/PageDown` | Scroll history                                               |

## Voice Path VoiceEvent Types

| kind | Name              | Description                           |
| ---- | ----------------- | ------------------------------------- |
| 0    | SESSION_STARTED   | Session started                       |
| 1    | RECORDING_STARTED | Recording / streaming capture started |
| 2    | RECORDING_DONE    | Recording finished                    |
| 3    | ASR_PARTIAL       | ASR intermediate result               |
| 4    | ASR_FINAL         | ASR final result                      |
| 5    | USER_IDENTIFIED   | Voiceprint recognition result         |
| 6    | PILOT             | Wrapped PilotEvent                    |
| 7    | TTS_STARTED       | TTS started                           |
| 8    | TTS_DONE          | TTS finished                          |
| 9    | SESSION_DONE      | Session ended normally                |
| 10   | ERROR             | Error                                 |

Streaming ASR partials carry text deltas. The final event carries the complete transcript and replaces the accumulated partials, including recognition revisions.
