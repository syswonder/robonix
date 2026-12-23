# SPDX-License-Identifier: MulanPSL-2.0
"""SenseVoice ASR service (robonix.service.sensevoice).

Serves the speech ASR contracts with SenseVoice-small (FunASR) on CPU:

  robonix/service/speech/asr         -- one-shot recognition
  robonix/service/speech/asr_stream  -- streaming recognition (partials + final)

Runs alongside the speech service, which keeps TTS, wake word and the speak
broker. Both services advertise the ASR contracts; callers pin this provider
(`sensevoice`) via the voice session's `asr_node_id` or an Atlas pin —
without a pin Atlas returns whichever ASR provider registered first.

Config: boot manifest `service: sensevoice: config: {model, device}` via
Driver(CMD_INIT), or the SENSEVOICE_MODEL / SENSEVOICE_DEVICE environment
variables. Driver(INIT) cfg keys take precedence.
"""
import logging
import os
import time
import wave
from pathlib import Path

import grpc
import asr_pb2
import audio_pb2  # for AudioChunk (lib/primitive/audio/msg/AudioChunk.msg)
import robonix_contracts_pb2_grpc as contracts_grpc

from sensevoice_service import audio


def _grpc_class(primary: str, fallback: str):
    cls = getattr(contracts_grpc, primary, None)
    if cls is not None:
        return cls
    return getattr(contracts_grpc, fallback)


AsrBase = _grpc_class(
    "RobonixServiceSpeechAsrServicer",
    "RobonixSystemSpeechAsrServicer",
)
AsrStreamBase = _grpc_class(
    "RobonixServiceSpeechAsrStreamServicer",
    "RobonixSystemSpeechAsrStreamServicer",
)

log = logging.getLogger(__name__)


class SenseVoiceAsrServicer(AsrBase):
    """One-shot ASR gRPC servicer -- transcribes one complete audio buffer."""

    def __init__(self):
        self.backend = None

    def Recognize(self, request, context):
        if self.backend is None:
            context.set_code(grpc.StatusCode.UNAVAILABLE)
            context.set_details(
                "SenseVoice backend not loaded; check rbnx logs -t sensevoice "
                "for the load error, or fix the model path."
            )
            return asr_pb2.Recognize_Response()

        encoding = request.encoding or "pcm_s16le"
        sample_rate = request.sample_rate_hz or 16000
        try:
            pcm = audio.adapt(bytes(request.audio_data), encoding, sample_rate)
            result = self.backend.recognize(pcm, "pcm_s16le", 16000, request.language)
            return asr_pb2.Recognize_Response(
                text=result["text"],
                confidence=result.get("confidence", 0.0),
                error="",
            )
        except Exception as e:  # noqa: BLE001 - surfaced through the contract's error field
            log.exception("ASR recognize failed")
            return asr_pb2.Recognize_Response(text="", confidence=0.0, error=str(e))


class SenseVoiceAsrStreamServicer(AsrStreamBase):
    """Streaming ASR gRPC servicer -- partial deltas while audio arrives, then
    a final transcript when the client half-closes."""

    def __init__(self):
        self.backend = None

    def RecognizeStream(self, request_iterator, context):
        if self.backend is None:
            context.set_code(grpc.StatusCode.UNAVAILABLE)
            context.set_details(
                "SenseVoice backend not loaded; check rbnx logs -t sensevoice "
                "for the load error, or fix the model path."
            )
            return

        input_gain = float(os.environ.get("INPUT_GAIN", "1.0"))
        dump_dir = os.environ.get("ROBONIX_ASR_DUMP_DIR", "").strip()

        def adapted_chunks():
            """Yield 16 kHz mono pcm_s16le per incoming chunk; rate comes from
            the first chunk's declared duration (mic chunks carry no header)."""
            import numpy as np

            mic_rate = 16000
            dump_buf = bytearray() if dump_dir else None
            first = True
            for req in request_iterator:
                data = bytes(req.chunk.data) if req.chunk and req.chunk.data else None
                if not data:
                    continue
                if first:
                    first = False
                    mic_rate = audio.estimate_sample_rate(data, req.chunk.duration_s)
                    if mic_rate != 16000:
                        log.info("detected mic sample rate: %d Hz", mic_rate)
                pcm = audio.adapt(data, "pcm_s16le", mic_rate)
                if input_gain != 1.0:
                    a = np.frombuffer(pcm, dtype=np.int16).astype(np.float32) * input_gain
                    pcm = np.clip(a, -32768, 32767).astype(np.int16).tobytes()
                if dump_buf is not None:
                    dump_buf.extend(pcm)
                yield pcm

            if dump_buf is not None and len(dump_buf) > 0:
                self._dump_stream_audio(dump_dir, bytes(dump_buf))

        try:
            for r in self.backend.recognize_stream(adapted_chunks()):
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
        except Exception as e:  # noqa: BLE001 - the stream's error event reports it
            log.exception("ASR stream recognize failed")
            yield asr_pb2.RecognizeStreamEvent(event_type=2, error=str(e))

    @staticmethod
    def _dump_stream_audio(dump_dir: str, pcm: bytes) -> None:
        """Write the adapted ASR input stream to disk for offline inspection."""
        import numpy as np

        os.makedirs(dump_dir, exist_ok=True)
        path = os.path.join(dump_dir, f"asr_{time.strftime('%H%M%S')}.wav")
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


def _load_backend(cfg: dict):
    """Build the SenseVoice backend from cfg keys (model, device), letting env
    stand in when the boot manifest does not set them."""
    if cfg.get("model"):
        os.environ["SENSEVOICE_MODEL"] = str(cfg["model"])
    if cfg.get("device"):
        os.environ["SENSEVOICE_DEVICE"] = str(cfg["device"])

    from sensevoice_service.backend import SenseVoiceASRBackend

    return SenseVoiceASRBackend()


from robonix_api import Err, Ok, Service  # noqa: E402

sensevoice = Service(id="sensevoice", namespace="robonix/service/sensevoice")

# Servicers attached with no backend; Driver(CMD_INIT) loads the model so a
# failed load surfaces as a per-call UNAVAILABLE instead of killing the
# process during the boot sequence.
_asr_servicer = SenseVoiceAsrServicer()
_asr_stream_servicer = SenseVoiceAsrStreamServicer()
sensevoice.attach_grpc_servicer("robonix/service/speech/asr", _asr_servicer)
sensevoice.attach_grpc_servicer("robonix/service/speech/asr_stream", _asr_stream_servicer)


@sensevoice.on_init
def init(cfg):
    log.info("Driver(INIT) cfg keys: %s", sorted(cfg.keys()))
    try:
        backend = _load_backend(cfg)
    except Exception as e:  # noqa: BLE001 - the contract reports UNAVAILABLE
        log.exception("SenseVoice backend load failed")
        return Err(f"sensevoice backend failed to load: {e}")
    _asr_servicer.backend = backend
    _asr_stream_servicer.backend = backend
    log.info(
        "Backend status: asr=SenseVoice (%s) asr_stream=SenseVoice OK",
        os.environ.get("SENSEVOICE_DEVICE", "cpu"),
    )
    return Ok()


def main() -> int:
    sensevoice.run()
    return 0


if __name__ == "__main__":
    main()
