#!/usr/bin/env python3
"""Speech service -- the voice interaction service for Robonix.

Architecture position: robonix/service/speech
  - Consumes the audio_driver primitive; consumed in turn by skills / pilot
  - Receives raw audio from audio_driver via gRPC, returns transcriptions
  - Receives text from applications, returns synthesized 16 kHz PCM audio

Provides 5 RPCs across 5 gRPC service contracts (from robonix_contracts.proto):

  SystemSpeechAsr (Automatic Speech Recognition -- one-shot):
    Call(req) -> resp          -- full-utterance transcription

  SystemSpeechAsrStream (Streaming ASR):
    Stream(stream) -> stream   -- real-time chunk-by-chunk transcription

  SystemSpeechTts (Text-to-Speech -- one-shot):
    Call(req) -> resp          -- returns complete PCM audio

  SystemSpeechTtsStream (Streaming TTS):
    Stream(req) -> stream      -- yields PCM chunks as generated

  SystemSpeechDialog (Voice Dialog Session):
    Stream(req) -> stream      -- managed session with state transitions

Backend engines:
  - Whisper (transformers pipeline)  -- one-shot ASR, GPU FP16, high accuracy
  - sherpa-onnx int8 Paraformer      -- bilingual streaming ASR on CPU
  - Configured local/cloud backend   -- TTS synthesis, 16 kHz mono pcm_s16le

Audio adaptation:
  The service auto-adapts any input format (sample_rate, channels, encoding)
  to 16kHz mono pcm_s16le using speech_service.audio_utils.adapt_audio().
  Callers do NOT need to pre-process audio -- the service handles it.

Atlas integration:
  On startup, the service optionally registers with the Atlas control plane
  (RegisterService + DeclareCapability x 5). If Atlas is unavailable, the service
  runs in standalone mode. Set SPEECH_STANDALONE=1 to skip registration.

Environment variables:
  SPEECH_BACKEND      Backend selector: local | tencent (default: local)
  ASR_MODEL          Whisper model path (default: openai/whisper-large-v3)
  ASR_DEVICE         Torch device: cuda | cpu (default: cuda)
  ASR_CHUNK_LENGTH   Whisper chunk length in seconds (default: 30.0)
  ASR_BATCH_SIZE     Whisper batch size (default: 4)
  SHERPA_ASR_DIR     Streaming Paraformer model directory
  SHERPA_ASR_THREADS CPU inference threads (default: 2)
  SHERPA_ASR_PROVIDER sherpa-onnx execution provider (default: cpu)
  TTS_VOICE          Edge TTS voice name (default: zh-CN-XiaoxiaoNeural)
  TENCENTCLOUD_SECRET_ID / TENCENTCLOUD_SECRET_KEY
                     Tencent Cloud credentials when SPEECH_BACKEND=tencent
  TENCENT_ASR_APPID  Tencent Cloud ASR AppID when SPEECH_BACKEND=tencent
  ROBONIX_ATLAS      Atlas control-plane address (default: localhost:50051)
  SPEECH_PORT        gRPC listen port, 0 = auto-pick (default: 0)
  SPEECH_BIND_ADDR   gRPC bind address (default: 0.0.0.0)
  SPEECH_BACKEND     Set to mock for local mock backends (no GPU/model needed)
"""
import io
import json
import os
import sys
import time
import uuid
import asyncio
import contextlib
import logging
import threading
import wave
import importlib
from contextlib import aclosing
from concurrent import futures
from pathlib import Path
from typing import Iterable, Iterator, Optional, Protocol

from speech_service.playback import PlaybackBroker, Run, SpeakerPipeline
from speech_service.tts_errors import TTSInputError
from speech_service.tts_runtime import (
    bind_tts_request_active,
    reset_tts_request_active,
    tts_request_is_active,
)

# Route all stdlib logging (this module + transitive deps) through Scribe so
# `rbnx logs -t speech` sees everything and the package owns no log file or
# stdout sink of its own. (robonix_api is pip-installed; only the proto stubs
# need the sys.path bootstrap below.)
from robonix_api import scribe_logger  # noqa: E402

scribe_logger.install_stdlib_bridge("speech")
log = logging.getLogger(__name__)


class OneShotASRBackend(Protocol):
    """Backend contract for `robonix/service/speech/asr`."""

    def recognize(self, audio_bytes: bytes, encoding: str, sample_rate: int, language: str) -> dict:
        """Return `{"text": str, "confidence": float}` for complete utterance audio."""


class StreamingASRBackend(Protocol):
    """Backend contract for `robonix/service/speech/asr_stream`."""

    def recognize_stream(self, pcm_chunks: Iterable[bytes]) -> Iterator[dict]:
        """Yield ASR event dicts from 16 kHz mono pcm_s16le chunks."""


class TTSBackend(Protocol):
    """Backend contract for `robonix/service/speech/tts` and `tts_stream`."""

    async def synthesize(self, text: str, voice: str = "", speed: float = 1.0) -> bytes:
        """Return complete 16 kHz mono pcm_s16le audio."""

    async def synthesize_stream(self, text: str, voice: str = "", speed: float = 1.0):
        """Yield 16 kHz mono pcm_s16le audio chunks."""

# -- Proto stub resolution ---------------------------------------------------
# Walks up from this file's directory looking for proto_gen/ containing the
# codegen-generated *_pb2.py / *_pb2_grpc.py files. Adds it to sys.path so
# "import asr_pb2" etc. work regardless of the working directory.

def _ensure_proto_gen() -> None:
    d = Path(__file__).resolve().parent
    while d.parent != d:
        pg = d / "proto_gen"
        if pg.is_dir() and (pg / "robonix_contracts_pb2_grpc.py").exists():
            sys.path.insert(0, str(pg))
            return
        d = d.parent

_ensure_proto_gen()

import grpc
import asr_pb2
import tts_pb2
import speech_pb2
import audio_pb2  # for AudioChunk (lib/primitive/audio/msg/AudioChunk.msg)
import robonix_contracts_pb2_grpc as contracts_grpc


def _grpc_class(primary: str, fallback: str):
    cls = getattr(contracts_grpc, primary, None)
    if cls is not None:
        return cls
    return getattr(contracts_grpc, fallback)


SpeechAsrBase = _grpc_class(
    "RobonixServiceSpeechAsrServicer",
    "RobonixSystemSpeechAsrServicer",
)
SpeechAsrStreamBase = _grpc_class(
    "RobonixServiceSpeechAsrStreamServicer",
    "RobonixSystemSpeechAsrStreamServicer",
)
SpeechWakeWordBase = _grpc_class(
    "RobonixServiceSpeechWakeWordServicer",
    "RobonixSystemSpeechWakeWordServicer",
)
SpeechTtsBase = _grpc_class(
    "RobonixServiceSpeechTtsServicer",
    "RobonixSystemSpeechTtsServicer",
)
SpeechTtsStreamBase = _grpc_class(
    "RobonixServiceSpeechTtsStreamServicer",
    "RobonixSystemSpeechTtsStreamServicer",
)
SpeechDialogBase = _grpc_class(
    "RobonixServiceSpeechDialogServicer",
    "RobonixSystemSpeechDialogServicer",
)

# -- Explicit mock mode ------------------------------------------------------

MOCK_MODE = os.environ.get("SPEECH_BACKEND", "").strip().lower() == "mock"

def check_torch_cuda():
    try:
        import torch
    except ImportError:
        log.info("Torch not installed; CUDA diagnostics skipped")
        return
    log.info("Torch: %s", torch.__version__)
    log.info("CUDA available: %s", torch.cuda.is_available())

    if torch.cuda.is_available():
        log.info("CUDA device count: %d", torch.cuda.device_count())
        log.info("Device name: %s", torch.cuda.get_device_name(0))
    else:
        log.info("GPU unavailable")

# -- ASR Backend (Whisper) ---------------------------------------------------

class WhisperASRBackend:
    """One-shot ASR backend using HuggingFace Whisper pipeline.

    Loads a Whisper model (default: openai/whisper-large-v3) onto GPU with FP16.
    Best suited for complete utterances -- not real-time streaming.

    Pipeline:
        raw PCM bytes -> numpy float32 -> transformers pipeline -> text
        + automatic traditional-to-simplified Chinese conversion (OpenCC t2s)

    Config (environment):
        ASR_MODEL       -- local model path or HuggingFace model ID
        ASR_DEVICE      -- "cuda" or "cpu"
        ASR_CHUNK_LENGTH -- long-form audio chunk length in seconds
        ASR_BATCH_SIZE  -- batch size for pipeline inference
    """

    def __init__(self):
        import torch
        from transformers import pipeline as hf_pipeline

        # Keep torch diagnostics off the streaming-only startup path.
        check_torch_cuda()
        model_path = os.environ.get("ASR_MODEL", "openai/whisper-large-v3")
        device = os.environ.get("ASR_DEVICE", "cuda")
        chunk_length = float(os.environ.get("ASR_CHUNK_LENGTH", "30.0"))
        batch_size = int(os.environ.get("ASR_BATCH_SIZE", "4"))

        log.info("Loading Whisper model from %s on %s ...", model_path, device)
        # `local_files_only` must be a top-level kwarg, not inside model_kwargs:
        # transformers>=5 reads it from kwargs into hub_kwargs and also forwards
        # model_kwargs to AutoConfig.from_pretrained — so duplicating it via
        # model_kwargs raises "got multiple values for keyword argument".
        self.pipe = hf_pipeline(
            "automatic-speech-recognition",
            model=model_path,
            device=device,
            torch_dtype=torch.float16,
            local_files_only=True,
        )
        self.chunk_length_s = chunk_length
        self.batch_size = batch_size
        log.info("Whisper model loaded (chunk_length=%.1fs, batch_size=%d)", chunk_length, batch_size)

    def recognize(self, audio_bytes: bytes, encoding: str, sample_rate: int, language: str) -> dict:
        """Run one-shot ASR on complete audio.

        Args:
            audio_bytes: Raw PCM audio (already adapted to 16kHz mono pcm_s16le
                by the servicer, but can handle other encodings too).
            encoding: Audio encoding string (e.g. "pcm_s16le").
            sample_rate: Sample rate of the audio data.
            language: BCP-47 language tag (reserved, Whisper auto-detects).

        Returns:
            dict with "text" (str) and "confidence" (float, fixed 0.9).
        """
        import numpy as np

        wav_data = self._to_wav_numpy(audio_bytes, encoding, sample_rate)
        gen_kwargs = {"chunk_length_s": self.chunk_length_s, "batch_size": self.batch_size}

        result = self.pipe(wav_data, **gen_kwargs)
        text = result.get("text", "")

        # Whisper outputs traditional Chinese by default; convert to simplified
        text = self._t2s(text)
        return {"text": text, "confidence": 0.9}

    @staticmethod
    def _to_wav_numpy(audio_bytes: bytes, encoding: str, sample_rate: int):
        """Convert raw audio bytes to numpy float32 array for the pipeline.

        Handles pcm_s16le, pcm_f32le, and falls back to WAV parsing via
        the stdlib wave module for container formats.
        """
        import numpy as np

        if encoding == "pcm_s16le":
            audio = np.frombuffer(audio_bytes, dtype=np.int16).astype(np.float32) / 32768.0
        elif encoding == "pcm_f32le":
            audio = np.frombuffer(audio_bytes, dtype=np.float32)
        else:
            buf = io.BytesIO(audio_bytes)
            with wave.open(buf, "rb") as wf:
                frames = wf.readframes(wf.getnframes())
                audio = np.frombuffer(frames, dtype=np.int16).astype(np.float32) / 32768.0
        return audio

    @staticmethod
    def _t2s(text: str) -> str:
        """Traditional Chinese -> Simplified Chinese."""
        try:
            from opencc import OpenCC
            cc = OpenCC("t2s")
            return cc.convert(text)
        except Exception:
            return text


class MockASRBackend:
    """Mock ASR -- returns a fixed canned response, no model loaded.

    Activated when SPEECH_BACKEND=mock. Useful for testing the gRPC layer
    without requiring GPU or model weights.
    """

    def recognize(self, audio_bytes: bytes, encoding: str, sample_rate: int, language: str) -> dict:
        return {"text": "[mock] hello world", "confidence": 1.0}


# -- ASR Backend (sherpa-onnx streaming) -------------------------------------

class SherpaStreamingBackend:
    """Paraformer with incremental partials and a complete final transcript."""

    def __init__(self):
        import numpy as np
        import sherpa_onnx

        package_root = Path(__file__).resolve().parents[1]
        model_dir = Path(os.environ.get(
            "SHERPA_ASR_DIR",
            str(package_root / "rbnx-build" / "models"
                / "sherpa-onnx-streaming-paraformer-bilingual-zh-en"),
        ))
        threads = max(1, int(os.environ.get("SHERPA_ASR_THREADS", "2")))
        provider = os.environ.get("SHERPA_ASR_PROVIDER", "cpu")
        log.info(
            "Loading sherpa-onnx streaming paraformer from %s (threads=%d)...",
            model_dir, threads,
        )
        self._recognizer = sherpa_onnx.OnlineRecognizer.from_paraformer(
            tokens=os.environ.get("SHERPA_ASR_TOKENS", str(model_dir / "tokens.txt")),
            encoder=os.environ.get("SHERPA_ASR_ENCODER", str(model_dir / "encoder.int8.onnx")),
            decoder=os.environ.get("SHERPA_ASR_DECODER", str(model_dir / "decoder.int8.onnx")),
            num_threads=threads,
            provider=provider,
        )
        self._np = np
        log.info("sherpa-onnx streaming ASR loaded (requested provider=%s).", provider)

    def recognize_stream(self, pcm_chunks: Iterable[bytes]) -> Iterator[dict]:
        np = self._np
        recognizer = self._recognizer
        stream = recognizer.create_stream()
        emitted = ""
        for chunk in pcm_chunks:
            if not chunk:
                continue
            samples = np.frombuffer(chunk, dtype=np.int16).astype(np.float32) / 32768.0
            stream.accept_waveform(16000, samples)
            while recognizer.is_ready(stream):
                recognizer.decode_stream(stream)
            text = recognizer.get_result(stream)
            # Revisions cannot be represented by append-only partial events.
            if text.startswith(emitted) and len(text) > len(emitted):
                yield {
                    "event_type": 0,
                    "text": text[len(emitted):],
                    "confidence": 0.9,
                    "is_final": False,
                }
                emitted = text

        # Flush Paraformer's lookahead before finalizing a stopped recording.
        stream.accept_waveform(16000, np.zeros(int(0.66 * 16000), dtype=np.float32))
        stream.input_finished()
        while recognizer.is_ready(stream):
            recognizer.decode_stream(stream)
        text = recognizer.get_result(stream)
        if not text and not emitted:
            return
        yield {"event_type": 1, "text": text, "confidence": 0.9, "is_final": True}



class MockASRStreamingBackend:
    """Mock streaming ASR -- returns empty results during streaming,
    canned result on is_final. No model loaded.
    """

    def recognize_stream(self, pcm_chunks: Iterable[bytes]) -> Iterator[dict]:
        """Consume the stream and return one deterministic final result."""
        seen = False
        for _ in pcm_chunks:
            seen = True
            yield {"event_type": 0, "text": "", "confidence": 0.0, "is_final": False}
        if seen:
            yield {
                "event_type": 1,
                "text": "[ci-mock-stream] hello world",
                "confidence": 1.0,
                "is_final": True,
            }

    def recognize_chunk(self, audio_chunk, cache, is_final=False, encoding="pcm_s16le", sample_rate=16000):
        if is_final:
            return [{"text": "[mock-stream] hello world", "confidence": 1.0}]
        return [{"text": "", "confidence": 0.0}]


# -- TTS Backend (Edge TTS) --------------------------------------------------

def _mp3_to_pcm_s16le_16k(mp3_bytes: bytes) -> bytes:
    """Decode an mp3 byte string to raw PCM s16le mono 16 kHz via ffmpeg.

    Why ffmpeg subprocess instead of pydub/audioread: the runtime venv
    has no native MP3 decoder, and adding torchaudio just to demux MP3
    is heavier than shelling out to ffmpeg, which is already a hard
    runtime dep on the box. Returns b'' on empty input.
    """
    import subprocess

    if not mp3_bytes:
        return b""
    proc = subprocess.run(
        [
            "ffmpeg",
            "-hide_banner", "-loglevel", "error",
            "-i", "pipe:0",
            "-f", "s16le", "-acodec", "pcm_s16le",
            "-ar", "16000", "-ac", "1",
            "pipe:1",
        ],
        input=mp3_bytes,
        capture_output=True,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"ffmpeg mp3→pcm failed (rc={proc.returncode}): "
            f"{proc.stderr.decode('utf-8', errors='replace')}"
        )
    return proc.stdout


class EdgeTTSBackend:
    """TTS backend using Microsoft Edge TTS (free, no API key required).

    Uses the edge-tts Python package which wraps Microsoft's Cognitive
    Services TTS endpoint. Outputs MP3 audio at 24kHz.

    Config (environment):
        TTS_VOICE -- voice name (default: zh-CN-XiaoxiaoNeural)
        Other voices: zh-CN-YunxiNeural, en-US-JennyNeural, ja-JP-NanamiNeural

    Speed control:
        speed parameter is a multiplier. Internally converted to Edge TTS
        rate string format: "+N%" or "-N%" where N = |speed-1| x 100.
    """

    def __init__(self):
        self.voice = os.environ.get("TTS_VOICE", "zh-CN-XiaoxiaoNeural")
        log.info("Edge TTS initialized with voice=%s", self.voice)

    async def synthesize(self, text: str, voice: str = "", speed: float = 1.0) -> bytes:
        """Synthesize text to PCM s16le mono 16 kHz (one-shot).

        Edge TTS only emits 24 kHz mono mp3 over the wire; the speaker
        primitive contract expects raw PCM at 16 kHz so the bridge /
        sounddevice path can play it without a codec. Decode once
        here via ffmpeg so callers don't need to know the wire format.

        Args:
            text: Text to synthesize.
            voice: Voice name override (uses TTS_VOICE env if empty).
            speed: Speed multiplier (1.0 = normal, 2.0 = 2x fast).

        Returns:
            Raw PCM bytes, signed-16-bit little-endian, mono, 16 kHz.
        """
        import edge_tts

        v = voice or self.voice
        sign = "+" if speed > 1 else "-"
        rate = f"{sign}{int(abs(speed - 1) * 100)}%" if speed != 1.0 else "+0%"
        chunks = []
        last_error: Exception | None = None
        for attempt in range(1, 4):
            if not tts_request_is_active():
                raise RuntimeError("Edge TTS synthesis cancelled")
            try:
                communicate = edge_tts.Communicate(text, v, rate=rate)
                chunks = []
                async for chunk in communicate.stream():
                    if chunk["type"] == "audio":
                        if not tts_request_is_active():
                            raise RuntimeError("Edge TTS synthesis cancelled")
                        chunks.append(chunk["data"])
                if chunks:
                    break
                raise RuntimeError("Edge TTS returned no audio chunks")
            except Exception as exc:  # noqa: BLE001 - preserve edge-tts details.
                if not tts_request_is_active():
                    # Cancelled: do not spend another attempt on a dead request.
                    raise RuntimeError("Edge TTS synthesis cancelled") from exc
                last_error = exc
                if attempt == 3:
                    raise
                log.warning("Edge TTS synthesize attempt %d failed: %s", attempt, exc)
                await asyncio.sleep(0.5 * attempt)
        mp3 = b"".join(chunks)
        pcm = _mp3_to_pcm_s16le_16k(mp3)
        if not pcm:
            raise RuntimeError(f"Edge TTS decoded to empty PCM audio: {last_error or 'no error'}")
        return pcm

    async def synthesize_stream(self, text: str, voice: str = "", speed: float = 1.0):
        """Yields PCM s16le mono 16 kHz chunks (one decode at the end).

        TODO: pipe through ffmpeg incrementally so playback can start
        before the whole utterance is synthesised. For now we collect
        all mp3 chunks, decode once, and yield PCM in 4 KiB slices —
        same wire format as the one-shot synthesize() above so the
        speaker primitive doesn't see a format jump between modes.

        Args:
            text: Text to synthesize.
            voice: Voice name override.
            speed: Speed multiplier.

        Yields:
            bytes -- raw PCM s16le mono 16 kHz, 4 KiB per yield.
        """
        import edge_tts

        v = voice or self.voice
        sign = "+" if speed > 1 else "-"
        rate = f"{sign}{int(abs(speed - 1) * 100)}%" if speed != 1.0 else "+0%"
        mp3_chunks: list[bytes] = []
        last_error: Exception | None = None
        for attempt in range(1, 4):
            if not tts_request_is_active():
                raise RuntimeError("Edge TTS stream synthesis cancelled")
            try:
                communicate = edge_tts.Communicate(text, v, rate=rate)
                mp3_chunks = []
                async for chunk in communicate.stream():
                    if chunk["type"] == "audio":
                        if not tts_request_is_active():
                            raise RuntimeError("Edge TTS stream synthesis cancelled")
                        mp3_chunks.append(chunk["data"])
                if mp3_chunks:
                    break
                raise RuntimeError("Edge TTS returned no audio chunks")
            except Exception as exc:  # noqa: BLE001 - preserve edge-tts details.
                if not tts_request_is_active():
                    # Cancelled: do not spend another attempt on a dead request.
                    raise RuntimeError("Edge TTS stream synthesis cancelled") from exc
                last_error = exc
                if attempt == 3:
                    raise
                log.warning("Edge TTS stream attempt %d failed: %s", attempt, exc)
                await asyncio.sleep(0.5 * attempt)
        pcm = await asyncio.to_thread(_mp3_to_pcm_s16le_16k, b"".join(mp3_chunks))
        if not pcm:
            raise RuntimeError(f"Edge TTS stream decoded to empty PCM audio: {last_error or 'no error'}")
        for i in range(0, len(pcm), 4096):
            yield pcm[i : i + 4096]


class MockTTSBackend:
    """Mock TTS -- returns a minimal valid WAV file (silence).
    Activated when SPEECH_BACKEND=mock.
    """

    async def synthesize(self, text: str, voice: str = "", speed: float = 1.0) -> bytes:
        # 100 ms of silence at 16 kHz s16le mono — matches the real backend's
        # PCM contract so callers never need to sniff the format in CI.
        return b"\x00\x00" * 1600

    async def synthesize_stream(self, text: str, voice: str = "", speed: float = 1.0):
        data = await self.synthesize(text, voice, speed)
        yield data


# -- Dialog Session Manager --------------------------------------------------
# Manages the lifecycle of voice dialog sessions. Each StartDialog call
# creates a session that tracks state (IDLE -> LISTENING -> PROCESSING ->
# SPEAKING) until the client disconnects.

class DialogSession:
    """Tracks state for a single voice dialog session.

    State machine:
        IDLE -> LISTENING -> PROCESSING -> SPEAKING -> IDLE (loop)
        Any state -> ERROR (on failure)

    Attributes:
        session_id: 8-char UUID prefix, unique per session.
        language: BCP-47 language tag for this session.
        enable_vad: Whether voice activity detection is active.
        state: Current state string.
        created_at: Unix timestamp of session creation.
    """

    def __init__(self, session_id: str, language: str, enable_vad: bool):
        self.session_id = session_id
        self.language = language
        self.enable_vad = enable_vad
        self.state = "IDLE"  # IDLE | LISTENING | PROCESSING | SPEAKING | ERROR
        self.created_at = time.time()

    STATE_MAP = {"IDLE": 0, "LISTENING": 1, "PROCESSING": 2, "SPEAKING": 3, "ERROR": 4}


class DialogManager:
    """Manages multiple concurrent voice dialog sessions.

    Thread-safe via dict operations (single-threaded gRPC server pool).
    Sessions are created by StartDialog and removed when the client
    disconnects (servicer finally block).
    """

    def __init__(self):
        self.sessions: dict[str, DialogSession] = {}

    def create_session(self, language: str, enable_vad: bool) -> DialogSession:
        sid = str(uuid.uuid4())[:8]
        session = DialogSession(sid, language, enable_vad)
        self.sessions[sid] = session
        log.info("Created dialog session %s (lang=%s, vad=%s)", sid, language, enable_vad)
        return session

    def get_session(self, session_id: str) -> Optional[DialogSession]:
        return self.sessions.get(session_id)

    def remove_session(self, session_id: str) -> bool:
        if session_id in self.sessions:
            del self.sessions[session_id]
            log.info("Removed dialog session %s", session_id)
            return True
        return False


# -- gRPC Servicers ----------------------------------------------------------
# These classes implement the gRPC service interfaces defined in
# robonix_contracts.proto. Each servicer wraps one or more backend engines.
# Note: the codegen service methods are named Call / Stream (not Recognize
# or Synthesize) because the contract RPC is always called "Call" or "Stream".

class SpeechAsrServicer(SpeechAsrBase):
    """ASR gRPC servicer -- handles the Call RPC for one-shot speech recognition.

    Delegates to WhisperASRBackend for transcription.

    If the backend is None (failed to load at startup), the RPC returns
    UNAVAILABLE with actionable instructions instead of crashing.
    """

    def __init__(self, asr_backend):
        self.asr_backend = asr_backend

    def Recognize(self, request, context):
        """Handle one-shot ASR: receive complete audio, return transcription.

        Request fields (from asr.proto Recognize_Request):
            audio_data     -- raw audio bytes
            encoding       -- audio encoding string (e.g. "pcm_s16le")
            sample_rate_hz -- sample rate in Hz
            language       -- BCP-47 language tag

        Returns asr_pb2.Recognize_Response with text, confidence, error.
        """
        if self.asr_backend is None:
            context.set_code(grpc.StatusCode.UNAVAILABLE)
            context.set_details(
                "ASR backend not available. "
                "Set ASR_MODEL to a local model path with pre-downloaded weights. "
                "Runtime downloads are disabled (local_files_only=True). "
                "Current ASR_MODEL="
                + os.environ.get("ASR_MODEL", "openai/whisper-large-v3")
            )
            return asr_pb2.Recognize_Response()

        from speech_service.audio_utils import adapt_audio

        encoding = request.encoding or "pcm_s16le"
        sample_rate = request.sample_rate_hz or 16000
        language = request.language

        try:
            audio_data, _ = adapt_audio(
                request.audio_data,
                encoding=encoding,
                sample_rate=sample_rate,
            )
            result = self.asr_backend.recognize(audio_data, "pcm_s16le", 16000, language)
            return asr_pb2.Recognize_Response(
                text=result["text"],
                confidence=result.get("confidence", 0.0),
                error="",
            )
        except Exception as e:
            log.exception("ASR recognize failed")
            return asr_pb2.Recognize_Response(text="", confidence=0.0, error=str(e))


class SpeechAsrStreamServicer(SpeechAsrStreamBase):
    """Streaming ASR gRPC servicer -- handles chunk-by-chunk speech recognition."""

    def __init__(self, stream_asr_backend):
        self.stream_asr_backend = stream_asr_backend

    def RecognizeStream(self, request_iterator, context):
        """Handle streaming ASR: receive audio chunks, yield partial/final results."""
        if self.stream_asr_backend is None:
            context.set_code(grpc.StatusCode.UNAVAILABLE)
            context.set_details(
                "Streaming ASR backend not available. "
                "Build the Speech package to download the local model, "
                "set SHERPA_ASR_DIR to an existing model directory, "
                "or set SPEECH_BACKEND=tencent/custom/mock."
            )
            return

        from speech_service.audio_utils import adapt_audio

        try:
            def adapted_chunks():
                input_gain = float(os.environ.get("INPUT_GAIN", "1.0"))
                dump_dir = os.environ.get("ROBONIX_ASR_DUMP_DIR", "").strip()
                dump_buf = bytearray() if dump_dir else None
                chunk_count = 0
                mic_sample_rate = 16000

                for req in request_iterator:
                    chunk_data = bytes(req.chunk.data) if req.chunk and req.chunk.data else None
                    if not chunk_data:
                        continue
                    if dump_buf is not None:
                        dump_buf.extend(chunk_data)
                    chunk_count += 1

                    if chunk_count == 1 and req.chunk and req.chunk.duration_s > 0 and len(chunk_data) >= 2:
                        est = int(len(chunk_data) / (req.chunk.duration_s * 2) + 0.5)
                        if est >= 8000:
                            mic_sample_rate = est
                            log.info(
                                "detected mic sample rate: %d Hz (from %dB / %.3fs)",
                                mic_sample_rate,
                                len(chunk_data),
                                req.chunk.duration_s,
                            )

                    adapted, _ = adapt_audio(
                        chunk_data,
                        encoding="pcm_s16le",
                        sample_rate=mic_sample_rate,
                        channels=1,
                        bits_per_sample=16,
                        gain=input_gain,
                    )
                    yield adapted

                if dump_buf is not None and len(dump_buf) > 0:
                    self._dump_stream_audio(dump_dir, bytes(dump_buf))
                if chunk_count == 0:
                    raise RuntimeError("No audio data received")

            for r in self.stream_asr_backend.recognize_stream(adapted_chunks()):
                text = r.get("text", "")
                if not text and not r.get("is_final", False):
                    continue
                yield asr_pb2.RecognizeStreamEvent(
                    event_type=int(r.get("event_type", 1 if r.get("is_final", False) else 0)),
                    text=text,
                    confidence=r.get("confidence", 0.0),
                    language="",
                    is_final=bool(r.get("is_final", False)),
                )
        except Exception as e:
            log.exception("ASR stream recognize failed")
            yield asr_pb2.RecognizeStreamEvent(event_type=2, error=str(e))

    @staticmethod
    def _dump_stream_audio(dump_dir: str, pcm: bytes) -> None:
        """Write the adapted ASR input stream to disk for offline inspection."""
        import numpy as np

        os.makedirs(dump_dir, exist_ok=True)
        ts = time.strftime("%H%M%S")
        path = os.path.join(dump_dir, f"asr_{ts}.wav")
        with wave.open(path, "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(16000)
            wf.writeframes(pcm)
        a = np.frombuffer(pcm, dtype=np.int16)
        peak = int(np.abs(a).max()) if a.size else 0
        rms = float(np.sqrt(np.mean(a.astype(np.float32) ** 2))) if a.size else 0.0
        log.info(
            "ASR dump %s: %d samples (%.1fs) RMS=%.0f peak=%d (%.1f%%)",
            path,
            a.size,
            a.size / 16000,
            rms,
            peak,
            peak / 327.67,
        )


class SpeechWakeWordServicer(SpeechWakeWordBase):
    """Client-streaming wake-word inference owned by the Speech service."""

    def __init__(self, backend):
        self.backend = backend

    def DetectWakeWord(self, request_iterator, context):
        if self.backend is None:
            context.set_code(grpc.StatusCode.UNAVAILABLE)
            context.set_details("wake-word backend is unavailable; run the speech package build")
            return speech_pb2.DetectWakeWord_Response(error="wake-word backend unavailable")
        try:
            # Robonix codegen unwraps the sole request field for a client-stream
            # RPC. gRPC therefore yields bare audio.AudioChunk messages here,
            # not DetectWakeWord_Request wrappers.
            keyword = self.backend.detect(
                bytes(chunk.data) for chunk in request_iterator if chunk.data
            )
            return speech_pb2.DetectWakeWord_Response(
                detected=bool(keyword),
                keyword=keyword,
                confidence=1.0 if keyword else 0.0,
                error="",
            )
        except Exception as exc:
            log.exception("wake-word stream failed")
            return speech_pb2.DetectWakeWord_Response(error=str(exc))


_TTS_CACHE_MAX_ENTRIES = 16
_TTS_CACHE_MAX_BYTES = 64 * 1024 * 1024


def _tts_response_metadata() -> tuple[str, int]:
    """Read and validate TTS response metadata before backend work starts."""
    encoding = os.environ.get("SPEECH_TTS_OUTPUT_ENCODING", "pcm_s16le").strip()
    if encoding != "pcm_s16le":
        raise ValueError("SPEECH_TTS_OUTPUT_ENCODING must be pcm_s16le")
    sample_rate_hz = int(os.environ.get("SPEECH_TTS_OUTPUT_SAMPLE_RATE", "16000"))
    if sample_rate_hz != 16000:
        raise ValueError("SPEECH_TTS_OUTPUT_SAMPLE_RATE must be 16000")
    return encoding, sample_rate_hz


class SpeechTtsServicer(SpeechTtsBase):
    """TTS gRPC servicer -- handles the Call RPC for one-shot text-to-speech.

    Delegates to the configured TTS backend for audio generation.
    Output format: 16 kHz mono pcm_s16le.

    TTS backends are asynchronous, but gRPC servicers are synchronous. Call
    uses asyncio.run().
    """

    def __init__(self, tts_backend):
        self.tts_backend = tts_backend
        self._cache: dict[tuple[str, str, float], bytes] = {}
        self._cache_lock = threading.Lock()

    def configure_backend(self, tts_backend) -> None:
        with self._cache_lock:
            self.tts_backend = tts_backend
            self._cache.clear()

    def cached_audio(self, text: str, voice: str, speed: float) -> Optional[bytes]:
        """Return cached PCM for this synthesis request, if present."""
        with self._cache_lock:
            return self._cache.get((text, voice, speed))

    def store_cached_audio(
        self, text: str, voice: str, speed: float, audio_data: bytes
    ) -> None:
        """Remember synthesized PCM while bounding this servicer's cache."""
        if len(audio_data) > _TTS_CACHE_MAX_BYTES:
            return
        with self._cache_lock:
            self._cache[(text, voice, speed)] = audio_data
            while self._cache and (
                len(self._cache) > _TTS_CACHE_MAX_ENTRIES
                or sum(len(value) for value in self._cache.values())
                > _TTS_CACHE_MAX_BYTES
            ):
                self._cache.pop(next(iter(self._cache)))

    def _synthesize_cached(
        self, text: str, voice: str, speed: float, is_active=None
    ) -> bytes:
        """Return cached audio while bounding this servicer's TTS cache."""
        cached = self.cached_audio(text, voice, speed)
        if cached is not None:
            return cached
        active_token = bind_tts_request_active(is_active)
        try:
            audio_data = asyncio.run(self.tts_backend.synthesize(text, voice, speed))
        finally:
            reset_tts_request_active(active_token)
        self.store_cached_audio(text, voice, speed, audio_data)
        return audio_data

    def prewarm(self, phrases: Iterable[str]) -> None:
        if self.tts_backend is None:
            return
        for phrase in phrases:
            text = str(phrase).strip()
            if not text:
                continue
            try:
                self._synthesize_cached(text, "", 1.0)
                log.info("TTS cache prewarmed for %d-character prompt", len(text))
            except Exception:
                log.exception("TTS cache prewarm failed for %d-character prompt", len(text))

    def Synthesize(self, request, context):
        """Handle one-shot TTS: receive text, return complete PCM audio.

        Request fields (from tts.proto Synthesize_Request):
            text     -- text to synthesize
            language -- BCP-47 language tag
            voice    -- voice name override
            speed    -- speed multiplier (1.0 = normal)

        Returns tts_pb2.Synthesize_Response with audio_data, encoding, sample_rate_hz.
        """
        if self.tts_backend is None:
            context.set_code(grpc.StatusCode.UNAVAILABLE)
            context.set_details(
                "TTS backend not available. "
                "Check backend configuration and network access, or set "
                "SPEECH_BACKEND=mock for local mock testing."
            )
            return tts_pb2.Synthesize_Response()

        text = request.text
        voice = request.voice
        speed = request.speed or 1.0

        try:
            encoding, sample_rate_hz = _tts_response_metadata()
            audio_data = self._synthesize_cached(
                text, voice, speed, is_active=context.is_active
            )
            return tts_pb2.Synthesize_Response(
                audio_data=audio_data,
                encoding=encoding,
                sample_rate_hz=sample_rate_hz,
                error="",
            )
        except TTSInputError as e:
            log.warning("TTS synthesize rejected invalid input: %s", e)
            return tts_pb2.Synthesize_Response(audio_data=b"", error=str(e))
        except Exception as e:
            if not context.is_active():
                # The client left: the synthesis was stopped on purpose, so it
                # is not a provider failure.
                log.info("TTS synthesize cancelled: the client left")
            else:
                log.exception("TTS synthesize failed")
            return tts_pb2.Synthesize_Response(audio_data=b"", error=str(e))


class SpeechTtsStreamServicer(SpeechTtsStreamBase):
    """Streaming TTS gRPC servicer -- handles the Stream RPC for chunk-by-chunk
    text-to-speech synthesis.

    Delegates to the configured TTS backend for audio generation.
    Output format: 16 kHz mono pcm_s16le.

    This is a server stream: unary request with text/voice/speed,
    streams back tts_pb2.SynthesizeAudioChunk messages.

    """

    def __init__(self, tts_backend):
        self.tts_backend = tts_backend

    async def SynthesizeStream(self, request, context):
        """Handle streaming TTS: receive text, yield PCM audio chunks.

        Request fields (from tts.proto SynthesizeStream_Request):
            text        -- text to synthesize
            language    -- BCP-47 language tag
            voice       -- voice name override
            speed       -- speed multiplier
            audio_config -- AudioConfig (reserved, not used by Edge TTS)

        Yields tts_pb2.SynthesizeAudioChunk (wrapping audio_pb2.AudioChunk).
        """
        if self.tts_backend is None:
            context.set_code(grpc.StatusCode.UNAVAILABLE)
            context.set_details(
                "TTS backend not available. "
                "Check backend configuration and network access."
            )
            return

        text = request.text
        voice = request.voice
        speed = request.speed or 1.0

        try:
            encoding, sample_rate_hz = _tts_response_metadata()
            seq = 0
            async with aclosing(self.tts_backend.synthesize_stream(text, voice, speed)) as chunks:
                while not context.cancelled():
                    try:
                        data = await anext(chunks)
                    except StopAsyncIteration:
                        yield tts_pb2.SynthesizeAudioChunk(
                            encoding=encoding, sample_rate_hz=sample_rate_hz, is_final=True,
                            chunk=audio_pb2.AudioChunk(data=b""),
                        )
                        return
                    yield tts_pb2.SynthesizeAudioChunk(
                        chunk=audio_pb2.AudioChunk(data=data, sequence=seq),
                        encoding=encoding, sample_rate_hz=sample_rate_hz, is_final=False,
                    )
                    seq += 1
        except TTSInputError as e:
            log.warning("TTS stream rejected invalid input: %s", e)
            context.set_code(grpc.StatusCode.INVALID_ARGUMENT)
            context.set_details(str(e))
        except Exception as e:
            log.exception("TTS stream synthesize failed")
            context.set_code(grpc.StatusCode.INTERNAL)
            context.set_details(str(e))


class SpeechDialogServicer(SpeechDialogBase):
    """Dialog gRPC servicer -- handles the Stream RPC for voice dialog sessions.

    Creates a DialogSession and streams DialogEvent updates to the client.
    The session stays alive until the client disconnects, then is
    automatically cleaned up.

    This is a foundation for future VAD + turn-taking logic. Currently
    it only tracks session state without active audio processing.
    """

    def __init__(self, dialog_manager):
        self.dialog_manager = dialog_manager

    async def StartDialog(self, request, context):
        """Handle dialog session: create session, stream state updates.

        Request fields (from speech.proto StartDialog_Request):
            language    -- BCP-47 language tag
            enable_vad  -- enable voice activity detection
            audio_config -- AudioConfig for the session

        Yields speech_pb2.StartDialog_Response wrapping speech_pb2.DialogEvent.
        """
        language = request.language or "zh-CN"
        enable_vad = request.enable_vad if hasattr(request, "enable_vad") else True

        session = self.dialog_manager.create_session(language, enable_vad)

        try:
            yield speech_pb2.StartDialog_Response(
                event=speech_pb2.DialogEvent(
                    session_id=session.session_id,
                    event_type=DialogSession.STATE_MAP["IDLE"],
                    text="",
                    confidence=0.0,
                    language=session.language,
                    is_final=False,
                    error="",
                )
            )
            await asyncio.Event().wait()
        finally:
            self.dialog_manager.remove_session(session.session_id)


# -- Atlas registration (optional) -------------------------------------------
# Registers the speech service with the Robonix Atlas control plane so that
# other nodes can discover it. If Atlas is unavailable or the runtime protos
# are not installed, the service runs in standalone mode.

from robonix_api import Service, Ok, Err, Deferred  # noqa: E402

speech = Service(id="speech", namespace="robonix/service/speech")


def _try_backend(name: str, factory):
    """Best-effort backend init; failed backends become None and the
    corresponding servicer returns UNAVAILABLE rather than bringing the
    whole package down."""
    try:
        return factory()
    except Exception as e:  # noqa: BLE001
        log.error("%s backend FAILED (%s); the contract will return UNAVAILABLE", name, str(e)[:120])
        return None


def _load_backend_class(env_name: str):
    """Load `module:Class` backend selectors for custom speech algorithms."""
    spec = os.environ.get(env_name, "").strip()
    if not spec:
        return None
    if ":" not in spec:
        raise RuntimeError(f"{env_name} must be module:Class, got {spec!r}")
    module_name, class_name = spec.split(":", 1)
    module = importlib.import_module(module_name)
    return getattr(module, class_name)


# Servicers attached with None backends; backends are loaded inside
# on_init(cfg) so the boot manifest's `system: speech: {...}` block can
# gate which engines come up. Each servicer's Recognize/Synthesize
# already returns UNAVAILABLE when its backend is None, which covers
# the small window between gRPC server start and Driver(CMD_INIT).
log.info("Starting speech service (mock_mode=%s)", MOCK_MODE)
_dialog_manager = DialogManager()
_asr_servicer        = SpeechAsrServicer(None)
_asr_stream_servicer = SpeechAsrStreamServicer(None)
_wake_word_servicer   = SpeechWakeWordServicer(None)
_tts_servicer        = SpeechTtsServicer(None)
_tts_stream_servicer = SpeechTtsStreamServicer(None)
_dialog_servicer     = SpeechDialogServicer(_dialog_manager)
speech.attach_grpc_servicer("robonix/service/speech/asr",        _asr_servicer)
speech.attach_grpc_servicer("robonix/service/speech/asr_stream", _asr_stream_servicer)
speech.attach_grpc_servicer("robonix/service/speech/wake_word",  _wake_word_servicer)
speech.attach_grpc_servicer("robonix/service/speech/tts",        _tts_servicer)
speech.attach_grpc_servicer("robonix/service/speech/tts_stream", _tts_stream_servicer)
speech.attach_grpc_servicer("robonix/service/speech/dialog",     _dialog_servicer)


# -- MCP tools: list_speakers + speak (TTS → chosen speaker primitive) -------
# Let Pilot / RTDL discover audio output devices and make the robot announce
# text aloud on a chosen speaker. speech here becomes a *consumer* of
# audio/speaker primitives (find via atlas, stream AudioChunk to its Speaker
# client-streaming RPC) — services consuming primitives is normal.
import json as _json  # noqa: E402
from robonix_api import ATLAS, Transport  # noqa: E402
from speech_mcp import (  # noqa: E402
    Speak_Request, Speak_Response,
    SetVolume_Request, SetVolume_Response,
    ListSpeakers_Request, ListSpeakers_Response,
    GetSpeakStatus_Request, GetSpeakStatus_Response,
    CancelSpeak_Request, CancelSpeak_Response,
)

_SPEAKER_CONTRACT = "robonix/primitive/audio/speaker"
_speak_tts = None
_default_speaker_provider_id = ""
# Playback volume percent per speaker provider_id (default 100). Kept in
# memory for the service lifetime; applied as software gain in playback.
_speaker_volumes: dict[str, int] = {}
_volume_guard = threading.Lock()


def _speaker_volume(provider_id: str) -> int:
    """Playback volume percent for `provider_id` (default 100)."""
    with _volume_guard:
        return _speaker_volumes.get(provider_id, 100)


@speech.mcp("robonix/service/speech/list_speakers")
def list_speakers(req: ListSpeakers_Request) -> ListSpeakers_Response:
    """List audio output devices (speaker primitives) registered in atlas, so
    you can pick a `target` for speak. Returns a JSON array of
    {provider_id, namespace, description, volume_percent}."""
    caps = ATLAS.find_capability(
        contract_id=_SPEAKER_CONTRACT,
        namespace_prefix=(req.namespace_prefix or ""),
        transport=Transport.GRPC,
    )
    seen: dict[str, dict] = {}
    for c in caps:
        seen.setdefault(c.provider_id, {
            "provider_id": c.provider_id,
            "namespace": getattr(c, "namespace", ""),
            "description": getattr(c, "description", ""),
            "volume_percent": _speaker_volume(c.provider_id),
        })
    return ListSpeakers_Response(
        speakers_json=_json.dumps(list(seen.values()), ensure_ascii=False)
    )


_backend_guard = threading.Lock()


def _tts_backend():
    """The TTS backend used for playback.

    Prefers the backend the Driver installed. Falls back to Edge TTS so a
    speech service that booted before Driver(INIT) can still speak.
    """
    global _speak_tts
    backend = _tts_servicer.tts_backend
    if backend is not None:
        return backend
    with _backend_guard:
        if _speak_tts is None:
            log.warning(
                "speech/speak called before Driver(INIT) installed a TTS "
                "backend; using direct Edge TTS fallback"
            )
            _speak_tts = EdgeTTSBackend()
        return _speak_tts


class _CachedPlaybackBackend:
    """The playback broker's view of the TTS backend, sharing its PCM cache.

    `prewarm()` fills `_tts_servicer`'s cache through the one-shot backend;
    without this adapter the broker called `synthesize_stream` directly and
    those warm phrases were ignored. A cache hit now yields PCM immediately
    (short prompts such as wake acknowledgements start playing without a
    provider round trip), while a miss still streams progressively and stores
    the complete utterance for the next run.
    """

    def __init__(self, backend) -> None:
        self._backend = backend

    async def synthesize_stream(self, text: str, voice: str = "", speed: float = 1.0):
        cached = _tts_servicer.cached_audio(text, voice, speed)
        if cached is not None:
            for offset in range(0, len(cached), 4096):
                if not tts_request_is_active():
                    raise RuntimeError("TTS synthesis cancelled")
                yield cached[offset : offset + 4096]
            return
        chunks: list[bytes] = []
        async for chunk in self._backend.synthesize_stream(text, voice, speed):
            chunks.append(chunk)
            yield chunk
        if chunks:
            _tts_servicer.store_cached_audio(text, voice, speed, b"".join(chunks))


def _speaker_capabilities(target: str):
    """Speaker primitives that serve `target`; all of them when target is empty."""
    caps = ATLAS.find_capability(contract_id=_SPEAKER_CONTRACT, transport=Transport.GRPC)
    target = (target or "").strip()
    if target:
        caps = [c for c in caps if c.provider_id == target]
    return caps


def _resolve_speaker_provider(target: str) -> str:
    """Provider id a speak/set_volume target resolves to; empty uses the default."""
    target = (target or _default_speaker_provider_id).strip()
    caps = _speaker_capabilities(target)
    if not caps:
        raise RuntimeError(f"no speaker provider (target={target!r})")
    return caps[0].provider_id


def _open_speaker(cap):
    """Open the speaker primitive's client stream for one run."""

    @contextlib.contextmanager
    def _connection():
        with (
            speech.connect_capability(cap, _SPEAKER_CONTRACT, Transport.GRPC) as ch,
            grpc.insecure_channel(ch.endpoint) as speaker_channel,
        ):
            yield contracts_grpc.RobonixPrimitiveAudioSpeakerStub(speaker_channel)

    return _connection()


def _play_run(run: Run) -> None:
    """Broker player — synthesise one run and play it on its speaker."""
    backend = _CachedPlaybackBackend(_tts_backend())
    caps = _speaker_capabilities(run.target)
    if not caps:
        raise RuntimeError(f"no speaker provider (target={run.target!r})")
    provider_id = caps[0].provider_id
    SpeakerPipeline(backend, lambda: _open_speaker(caps[0])).play(
        run, _speaker_volume(provider_id)
    )


_broker = PlaybackBroker(_play_run)


@speech.mcp("robonix/service/speech/speak")
async def speak(req: Speak_Request) -> Speak_Response:
    """Start speaking `text` on a speaker and return a run identifier.

    `target` is the speaker primitive's provider_id (from list_speakers).
    When it is empty, the configured default_speaker_provider_id is used;
    without a configured default the first available provider preserves
    legacy behavior.

    The call returns as soon as the run is registered — the utterance plays
    in the background. Track it with `speak/status` and stop it with
    `speak/cancel`, using the returned `run_id`.

    `ok` is a deprecated alias of `accepted`, kept for callers written
    against the earlier synchronous contract.
    """
    text = (req.text or "").strip()
    if not text:
        raise RuntimeError("empty text")
    provider_id = _resolve_speaker_provider(req.target)
    # Resolve the backend before registering the run: an unavailable backend
    # must fail the call itself, not surface later as an asynchronous failure.
    _tts_backend()
    run = _broker.start(provider_id, text)
    return Speak_Response(
        accepted=True,
        run_id=run.run_id,
        detail=f"queued {len(text)} chars on {provider_id}",
        ok=True,
    )


@speech.mcp("robonix/service/speech/set_volume")
async def set_volume(req: SetVolume_Request) -> SetVolume_Response:
    """Set the playback volume percent (0..100) for a speaker target.

    `target` follows speak: a speaker provider_id from list_speakers, or
    empty for the configured default. The setting persists for later speak
    runs on that speaker; 100 is full scale and 0 is silent.
    """
    volume = int(req.volume_percent)
    if not 0 <= volume <= 100:
        raise RuntimeError(f"volume_percent must be 0..100, got {volume}")
    provider_id = _resolve_speaker_provider(req.target)
    with _volume_guard:
        _speaker_volumes[provider_id] = volume
    return SetVolume_Response(
        ok=True,
        volume_percent=volume,
        detail=f"volume {volume}% on {provider_id}",
    )


@speech.mcp("robonix/service/speech/speak/status")
async def speak_status(req: GetSpeakStatus_Request) -> GetSpeakStatus_Response:
    """Read the state of a speech run.

    An empty `run_id` addresses the most recent run. An unknown run reports
    `known=false` with `state=FAILED`.
    """
    known, state, detail = _broker.status(req.run_id or "")
    return GetSpeakStatus_Response(known=known, state=state, detail=detail)


@speech.mcp("robonix/service/speech/speak/cancel")
async def speak_cancel(req: CancelSpeak_Request) -> CancelSpeak_Response:
    """Stop a speech run.

    An explicit `run_id` stops exactly that run. An empty `run_id` stops
    everything currently playing and discards everything queued, so the
    robot goes quiet instead of continuing the rest of a narration.
    """
    accepted, detail = await asyncio.to_thread(_broker.cancel, req.run_id or "")
    return CancelSpeak_Response(accepted=accepted, detail=detail)


# Map package_manifest cfg keys to the env vars that backend
# constructors read. Cfg wins; absent keys leave existing env intact so
# operators who export ASR_MODEL etc. in the start: block still work.
_CFG_ENV_MAP = {
    "speech_backend":    "SPEECH_BACKEND",
    "asr_model":         "ASR_MODEL",
    "asr_device":        "ASR_DEVICE",
    "asr_chunk_length":  "ASR_CHUNK_LENGTH",
    "asr_batch_size":    "ASR_BATCH_SIZE",
    "sherpa_asr_dir":    "SHERPA_ASR_DIR",
    "sherpa_asr_threads": "SHERPA_ASR_THREADS",
    "sherpa_asr_provider": "SHERPA_ASR_PROVIDER",
    "tts_voice":         "TTS_VOICE",
    "default_speaker_provider_id": "SPEECH_DEFAULT_SPEAKER_PROVIDER_ID",
    "tencent_asr_appid": "TENCENT_ASR_APPID",
    "tencent_asr_engine": "TENCENT_ASR_ENGINE",
    "tencent_asr_host": "TENCENT_ASR_HOST",
    "tencent_tts_voice_type": "TENCENT_TTS_VOICE_TYPE",
    "tencent_tts_region": "TENCENT_TTS_REGION",
    "tencent_tts_model_type": "TENCENT_TTS_MODEL_TYPE",
    "tencent_tts_sample_rate": "TENCENT_TTS_SAMPLE_RATE",
    "tencent_tts_codec": "TENCENT_TTS_CODEC",
    "tencent_tts_max_chars": "TENCENT_TTS_MAX_CHARS",
    "tencent_tts_max_total_chars": "TENCENT_TTS_MAX_TOTAL_CHARS",
    "tencent_tts_primary_language": "TENCENT_TTS_PRIMARY_LANGUAGE",
    "speech_asr_backend_class": "SPEECH_ASR_BACKEND_CLASS",
    "speech_asr_stream_backend_class": "SPEECH_ASR_STREAM_BACKEND_CLASS",
    "speech_tts_backend_class": "SPEECH_TTS_BACKEND_CLASS",
}


def _configured_strings(value, env_name: str, default: list[str]) -> list[str]:
    raw = value if value is not None else os.environ.get(env_name, "")
    if not raw:
        return list(default)
    if isinstance(raw, str):
        stripped = raw.strip()
        if stripped.startswith("["):
            raw = json.loads(stripped)
        else:
            raw = [item.strip() for item in stripped.replace("\n", ",").split(",")]
    if not isinstance(raw, (list, tuple)):
        raise ValueError(f"{env_name} must be a JSON list or comma-separated string")
    values = [str(item).strip() for item in raw if str(item).strip()]
    if not values:
        raise ValueError(f"{env_name} must contain at least one non-empty value")
    return values


def _apply_cfg_to_env(cfg: dict) -> None:
    for key, env in _CFG_ENV_MAP.items():
        if key not in cfg:
            continue
        v = cfg[key]
        os.environ[env] = v if isinstance(v, str) else json.dumps(v)


@speech.on_init
def init(cfg):
    global _default_speaker_provider_id
    log.info("Driver(INIT) cfg keys: %s", sorted(cfg.keys()))
    _apply_cfg_to_env(cfg)
    _default_speaker_provider_id = os.environ.get(
        "SPEECH_DEFAULT_SPEAKER_PROVIDER_ID", ""
    ).strip()
    if _default_speaker_provider_id:
        log.info("speech/speak default speaker provider: %s", _default_speaker_provider_id)

    disable_whisper = bool(cfg.get(
        "disable_whisper",
        os.environ.get("SPEECH_DISABLE_WHISPER", "").strip() in ("1", "true", "yes"),
    ))

    backend_name = os.environ.get("SPEECH_BACKEND", "local").strip().lower()
    asr_label = "unconfigured"
    asr_stream_label = "unconfigured"
    tts_label = "unconfigured"

    if MOCK_MODE:
        asr = MockASRBackend()
        asr_stream = MockASRStreamingBackend()
        tts = MockTTSBackend()
        asr_label = "mock ASR"
        asr_stream_label = "mock streaming ASR"
        tts_label = "mock TTS"
    elif backend_name == "tencent":
        from speech_service.tencent_cloud import TencentRealtimeASRBackend, TencentTTSBackend

        os.environ["SPEECH_TTS_OUTPUT_ENCODING"] = "pcm_s16le"
        os.environ["SPEECH_TTS_OUTPUT_SAMPLE_RATE"] = os.environ.get(
            "TENCENT_TTS_SAMPLE_RATE", "16000"
        )
        asr = _try_backend("Tencent Cloud ASR", TencentRealtimeASRBackend)
        asr_stream = asr
        tts = _try_backend("Tencent Cloud TTS", TencentTTSBackend)
        asr_label = "Tencent Cloud ASR"
        asr_stream_label = "Tencent Cloud ASR"
        tts_label = "Tencent Cloud TTS"
    elif backend_name == "custom":
        asr_cls = _load_backend_class("SPEECH_ASR_BACKEND_CLASS")
        asr_stream_cls = _load_backend_class("SPEECH_ASR_STREAM_BACKEND_CLASS") or asr_cls
        tts_cls = _load_backend_class("SPEECH_TTS_BACKEND_CLASS")

        asr = _try_backend("custom ASR", asr_cls) if asr_cls else None
        asr_stream = _try_backend("custom streaming ASR", asr_stream_cls) if asr_stream_cls else None
        tts = _try_backend("custom TTS", tts_cls) if tts_cls else None
        asr_label = os.environ.get("SPEECH_ASR_BACKEND_CLASS", "custom ASR")
        asr_stream_label = os.environ.get(
            "SPEECH_ASR_STREAM_BACKEND_CLASS", asr_label,
        )
        tts_label = os.environ.get("SPEECH_TTS_BACKEND_CLASS", "custom TTS")
    else:
        if disable_whisper:
            log.info("Whisper ASR disabled by config; asr contract will return UNAVAILABLE")
            asr = None
        else:
            asr = _try_backend("Whisper ASR", WhisperASRBackend)
        asr_stream = _try_backend("sherpa-onnx (streaming)", SherpaStreamingBackend)
        asr_stream_label = "sherpa-onnx streaming ASR"
        tts = _try_backend("Edge TTS", EdgeTTSBackend)
        asr_label = "Whisper ASR"
        tts_label = "Edge TTS"

    _asr_servicer.asr_backend = asr
    _asr_stream_servicer.stream_asr_backend = asr_stream
    try:
        from speech_service.wake_word import WakeWordBackend, prepare_keywords_file

        package_root = Path(__file__).resolve().parents[1]
        model_dir = Path(cfg.get("wake_word_model_dir") or package_root / "rbnx-build" / "models" / "sherpa-onnx-kws-zipformer-zh-en-3M-2025-12-20")
        # The default is a distinctive phrase validated with the bundled KWS
        # model and Tencent 16 kHz TTS. Deployments can replace it without
        # modifying Liaison through `wake_words` or `SPEECH_WAKE_WORDS`.
        wake_words = _configured_strings(
            cfg.get("wake_words"),
            "SPEECH_WAKE_WORDS",
            ["\u7f57\u4f2f\u7279"],
        )
        configured_keywords = cfg.get("wake_word_keywords_file")
        if configured_keywords:
            keywords_file = Path(configured_keywords)
        else:
            keywords_file = prepare_keywords_file(
                model_dir,
                package_root / "rbnx-build" / "runtime" / "wake_word",
                wake_words,
                boost=float(cfg.get("wake_word_boost") or 2.0),
                threshold=float(cfg.get("wake_word_threshold") or 0.45),
            )
        _wake_word_servicer.backend = WakeWordBackend(
            model_dir,
            keywords_file,
            max(1, int(cfg.get("wake_word_num_threads") or 2)),
        )
        log.info("wake-word backend ready: phrases=%s", wake_words)
    except Exception as exc:
        _wake_word_servicer.backend = None
        log.exception("wake-word backend unavailable: %s", exc)
    _tts_servicer.configure_backend(tts)
    _tts_stream_servicer.tts_backend = tts
    if tts is not None:
        warm_phrases = _configured_strings(
            cfg.get("tts_warm_phrases"),
            "SPEECH_TTS_WARM_PHRASES",
            ["\u6211\u5728", "\u6211\u60f3\u60f3", "\u7b49\u6211\u60f3\u4e00\u4e0b"],
        )
        _tts_servicer.prewarm(warm_phrases)

    log.info(
        "Backend status: mode=%s asr=%s (%s) asr_stream=%s (%s) tts=%s (%s)",
        "mock" if MOCK_MODE else backend_name,
        asr_label, "OK" if asr else "UNAVAILABLE",
        asr_stream_label, "OK" if asr_stream else "UNAVAILABLE",
        tts_label, "OK" if tts else "UNAVAILABLE",
    )

    if not any([asr, asr_stream, tts]):
        return Err(
            "all backends failed; set SPEECH_BACKEND=mock for local mock testing or fix "
            "model / network issues (see backend errors above)"
        )
    return Ok()


def main() -> int:
    speech.run()
    return 0


if __name__ == "__main__":
    main()
