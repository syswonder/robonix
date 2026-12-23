# SPDX-License-Identifier: MulanPSL-2.0
"""SenseVoice-small (FunASR) ASR backend -- one-shot and segment-based streaming.

SenseVoice is an offline encoder: it transcribes a whole buffer in one pass
instead of decoding incrementally. Streaming therefore re-transcribes the
accumulated buffer as it grows, emitting append-only partial deltas and a
final transcript that replaces them when the input ends -- the same partial
contract the speech service's sherpa-onnx backend satisfies. Pure CPU by
default (~1 GB RAM); output ships punctuation, and
`rich_transcription_postprocess` strips the model's emotion/event tags.

The build downloads the model into `rbnx-build/models/SenseVoiceSmall` so
runtime init needs no network.
"""
import logging
import os
import re
import threading
from pathlib import Path
from typing import Iterable, Iterator

log = logging.getLogger(__name__)

# SenseVoice's ITN can leak emotion markers as emoji (e.g. 😊 for <|HAPPY|>);
# downstream TTS and the LLM should not see them.
_EMOJI_RE = re.compile(
    "[\U0001F000-\U0001FAFF\U00002600-\U000027BF\U0001F1E6-\U0001F1FF️‍]+"
)


class SenseVoiceASRBackend:
    """ASR backend serving both `asr` and `asr_stream` from one funasr model.

    Config (environment):
        SENSEVOICE_MODEL  -- local model dir or ModelScope ID (default:
            rbnx-build/models/SenseVoiceSmall, falling back to
            iic/SenseVoiceSmall)
        SENSEVOICE_DEVICE -- torch device (default: cpu)
    """

    # SenseVoice-small was trained on utterances under 30 s; audio past the
    # cap is ignored rather than mis-transcribed (same cap as Whisper chunks).
    MAX_BUFFER_S = 30.0
    # Re-transcribe after this much new audio: smaller burns CPU, larger
    # coarsens the partials the dialog layer sees while the user speaks.
    PARTIAL_INTERVAL_S = 2.0
    SAMPLE_RATE = 16000

    def __init__(self):
        import numpy as np
        from funasr import AutoModel
        from funasr.utils.postprocess_utils import rich_transcription_postprocess

        package_root = Path(__file__).resolve().parents[1]
        default_model = package_root / "rbnx-build" / "models" / "SenseVoiceSmall"
        model = os.environ.get("SENSEVOICE_MODEL") or (
            str(default_model) if default_model.is_dir() else "iic/SenseVoiceSmall"
        )
        device = os.environ.get("SENSEVOICE_DEVICE", "cpu")
        log.info("Loading SenseVoice ASR from %s on %s ...", model, device)
        self._model = AutoModel(model=model, device=device, disable_update=True)
        self._postprocess = rich_transcription_postprocess
        self._np = np
        # The one-shot and streaming contracts share this instance, and a
        # funasr model does not survive concurrent generate() calls.
        self._lock = threading.Lock()
        log.info("SenseVoice ASR loaded.")

    def recognize(self, audio_bytes: bytes, encoding: str, sample_rate: int, language: str) -> dict:
        """Return `{"text", "confidence"}` for complete utterance audio.

        The servicer adapts audio to 16 kHz mono pcm_s16le before calling.
        """
        return {"text": self._transcribe(audio_bytes), "confidence": 0.9}

    def recognize_stream(self, pcm_chunks: Iterable[bytes]) -> Iterator[dict]:
        """Yield partial deltas while audio arrives, then one final transcript.

        `emitted` only grows by prefixes because partial events are deltas the
        consumer concatenates; a re-transcription that revises earlier text
        (SenseVoice frequently does) is held back for the final event, which
        replaces the accumulated partials wholesale.
        """
        buffer = bytearray()
        emitted = ""
        inferred_s = 0.0
        for chunk in pcm_chunks:
            if not chunk:
                continue
            buffer.extend(chunk[: int(self.MAX_BUFFER_S * self.SAMPLE_RATE * 2) - len(buffer)])
            audio_s = len(buffer) / (self.SAMPLE_RATE * 2)
            if audio_s - inferred_s >= self.PARTIAL_INTERVAL_S:
                inferred_s = audio_s
                text = self._transcribe(bytes(buffer))
                if text.startswith(emitted) and len(text) > len(emitted):
                    yield {
                        "event_type": 0,
                        "text": text[len(emitted):],
                        "confidence": 0.9,
                        "is_final": False,
                    }
                    emitted = text

        text = self._transcribe(bytes(buffer))
        if not text and not emitted:
            return
        yield {"event_type": 1, "text": text, "confidence": 0.9, "is_final": True}

    def _transcribe(self, pcm_s16le: bytes) -> str:
        """Run SenseVoice on one complete 16 kHz mono pcm_s16le buffer."""
        if not pcm_s16le:
            return ""
        wav = self._np.frombuffer(pcm_s16le, dtype=self._np.int16).astype(self._np.float32) / 32768.0
        with self._lock:
            res = self._model.generate(
                input=wav, cache={}, language="auto", use_itn=True, merge_length_s=15,
            )
        if not res or not res[0].get("text"):
            return ""
        return _EMOJI_RE.sub("", self._postprocess(res[0]["text"])).strip()
