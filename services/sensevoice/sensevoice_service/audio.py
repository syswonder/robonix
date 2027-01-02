# SPDX-License-Identifier: MulanPSL-2.0
"""Audio adaptation for the ASR contracts -- any supported input to 16 kHz mono
pcm_s16le, the format the SenseVoice backend consumes.

Streaming callers send raw mic chunks with no container metadata, so the
sample rate is estimated from the first chunk's declared duration (the same
scheme the speech service uses). One-shot callers declare their format
explicitly.
"""
import io
import logging
import wave
from math import gcd

import numpy as np
from scipy.signal import resample_poly

log = logging.getLogger(__name__)

TARGET_RATE = 16000


def estimate_sample_rate(data: bytes, duration_s: float) -> int:
    """Estimate a mono s16le stream's rate from one chunk's size and duration."""
    if duration_s > 0 and len(data) >= 2:
        rate = int(len(data) / (duration_s * 2) + 0.5)
        if rate >= 8000:
            return rate
    return TARGET_RATE


def adapt(audio_bytes: bytes, encoding: str = "pcm_s16le", sample_rate: int = TARGET_RATE) -> bytes:
    """Decode, mono-mix, resample and re-encode to 16 kHz mono pcm_s16le.

    Supported encodings: `pcm_s16le` and WAV containers. Unknown encodings
    fall back to s16le decoding with a warning, mirroring the speech
    service's adaptation contract.
    """
    if encoding not in ("pcm_s16le", "wav"):
        log.warning("unsupported ASR encoding %r; decoding as pcm_s16le", encoding)
    if encoding == "wav":
        with wave.open(io.BytesIO(audio_bytes), "rb") as wf:
            sample_rate = wf.getframerate()
            channels = wf.getnchannels()
            audio_bytes = wf.readframes(wf.getnframes())
    else:
        channels = 1

    samples = np.frombuffer(audio_bytes, dtype=np.int16)
    if channels > 1:
        samples = samples.reshape(-1, channels).mean(axis=1)
    if sample_rate != TARGET_RATE:
        d = gcd(sample_rate, TARGET_RATE)
        samples = resample_poly(samples.astype(np.float32), TARGET_RATE // d, sample_rate // d)
    return np.clip(samples, -32768, 32767).astype(np.int16).tobytes()
