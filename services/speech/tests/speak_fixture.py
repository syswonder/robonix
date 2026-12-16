# SPDX-License-Identifier: MulanPSL-2.0
"""Shared test double for the speak contract's speaker path.

Every speak test patches the same five seams — Atlas capability lookup,
TTS backend, speaker connection, gRPC channel and speaker stub — so the
patchers are built here once.
"""
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

from speech_service import service as service_module


def _call_with(thunk):
    """A stand-in for the stream-unary RPC handle the pipeline awaits.

    `result()` runs the wrapped consume; `cancel()` is the abort hook the
    broker fires on cancel.
    """
    call = Mock()
    call.result.side_effect = thunk
    return call


def speak_patches(backend, played_frames):
    """Patch Atlas, the TTS backend and the speaker primitive for `speak`.

    `played_frames` collects every frame the fake speaker stub receives.
    Returns the patcher tuple; start each one in order.
    """
    speaker_stub = Mock()

    def consume(frames):
        """Append each frame as it arrives, so a cancel is observable."""
        for frame in frames:
            played_frames.append(frame)

    speaker_stub.Speaker.future.side_effect = (
        lambda frames: _call_with(lambda: consume(frames))
    )
    capability = SimpleNamespace(provider_id="test-speaker")
    connection = nullcontext(SimpleNamespace(endpoint="test-endpoint"))
    return (
        patch.object(
            service_module.ATLAS, "find_capability", return_value=[capability]
        ),
        patch.object(service_module._tts_servicer, "tts_backend", backend),
        patch.object(
            service_module.speech, "connect_capability", return_value=connection
        ),
        patch.object(
            service_module.grpc, "insecure_channel", return_value=MagicMock()
        ),
        patch.object(
            service_module.contracts_grpc,
            "RobonixPrimitiveAudioSpeakerStub",
            return_value=speaker_stub,
        ),
    )
