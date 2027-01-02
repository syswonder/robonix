# sensevoice_service

SenseVoice-small ASR service — an alternative implementation of the speech ASR contracts (`robonix/service/speech/asr` + `asr_stream`) backed by Alibaba's SenseVoice-small through FunASR. Pure CPU (~1 GB RAM, no GPU); transcripts carry punctuation, and the model's emotion/event tags are stripped before returning text.

Runs alongside the speech service, which keeps TTS, wake word and the speak broker. Both providers advertise the ASR contracts; without a pin, Atlas returns whichever ASR provider registered first, so voice sessions that want SenseVoice set `asr_node_id: sensevoice` (field on `StartVoiceSession`).

## Build

```sh
rbnx build -p services/sensevoice
```

The build installs `funasr`/`modelscope` (torch included) and downloads the verified model into `rbnx-build/models/SenseVoiceSmall` (Hugging Face with ModelScope fallback); runtime does not download weights. Skip the download with `SKIP_MODEL_DOWNLOAD=1` and place the model directory manually.

## Config

Boot manifest:

```yaml
service:
  - name: sensevoice
    path: ${ROBONIX_SOURCE_PATH}/services/sensevoice
    config:
      model: /path/to/SenseVoiceSmall   # optional; default rbnx-build/models/SenseVoiceSmall
      device: cpu                       # optional; default cpu
```

The environment equivalents are `SENSEVOICE_MODEL` (model dir or ModelScope ID) and `SENSEVOICE_DEVICE`; Driver(INIT) cfg keys take precedence.

## Streaming behavior

SenseVoice is an offline encoder, so streaming re-transcribes the accumulated buffer every two seconds and emits append-only partial deltas; a re-transcription that revises earlier text is held back for the final event, which replaces the accumulated partials when the client half-closes. Audio beyond the first 30 s of a stream is ignored (the model was trained on shorter utterances).

Debug knobs: `INPUT_GAIN` (linear gain applied to the adapted mic stream) and `ROBONIX_ASR_DUMP_DIR` (write each request's adapted audio as a wav file for offline inspection).

## Tests

```sh
PYTHONPATH=rbnx-build/codegen/proto_gen:rbnx-build/codegen/robonix_mcp_types \
  rbnx-build/venv/bin/python -m pytest tests/ -q
```
