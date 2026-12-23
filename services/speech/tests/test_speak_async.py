# SPDX-License-Identifier: MulanPSL-2.0
"""Tests for the speak run lifecycle exposed over MCP."""
import asyncio
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from speech_service import service as service_module
from speech_service.playback import PlaybackBroker
from speech_service.service import speak, speak_cancel, speak_status
from speech_service.tts_runtime import tts_request_is_active

from speak_fixture import _call_with, speak_patches


class _FakeBackend:
    """TTS backend that yields PCM in two pieces.

    `hold_s` keeps the run open for that many seconds — or until the run is
    cancelled, whichever comes first. A test that cancels a run needs the run
    to still be playing when the cancel arrives; a two-chunk utterance
    otherwise finishes before the cancel is dispatched.
    """

    def __init__(self):
        self.hold_s = 0.0

    async def synthesize_stream(self, text, voice="", speed=1.0):
        """Yield two PCM chunks, holding the run open while `hold_s` lasts."""
        yield b"\x00\x01" * 32
        await asyncio.sleep(0)
        if self.hold_s:
            deadline = time.monotonic() + self.hold_s
            while tts_request_is_active() and time.monotonic() < deadline:
                time.sleep(0.005)
        yield b"\x02\x03" * 32


class SpeakRunTest(unittest.TestCase):
    def setUp(self):
        self.played = []
        self.backend = _FakeBackend()
        # Playback shares the servicer's TTS cache, so a phrase played by one
        # test would otherwise skip synthesis in the next.
        with service_module._tts_servicer._cache_lock:
            service_module._tts_servicer._cache.clear()
        for patcher in speak_patches(self.backend, self.played):
            patcher.start()
            self.addCleanup(patcher.stop)
        self.broker = PlaybackBroker(service_module._play_run)
        self.addCleanup(setattr, service_module, "_broker", service_module._broker)
        service_module._broker = self.broker

    def test_speak_returns_a_run_id_and_the_run_succeeds(self):
        response = asyncio.run(
            speak(SimpleNamespace(text="hello", target="test-speaker"))
        )
        self.assertTrue(response.accepted)
        # `ok` is the deprecated alias of `accepted`, kept for older callers.
        self.assertTrue(response.ok)
        self.assertTrue(response.run_id)
        self.assertTrue(self.broker.wait_for_terminal(response.run_id, 5.0))
        known, state, detail = self.broker.status(response.run_id)
        self.assertTrue(known)
        self.assertEqual(state, "SUCCEEDED")
        self.assertIn("spoke 5 chars on test-speaker", detail)
        self.assertEqual(len(self.played), 2)

    def test_status_reports_the_running_state(self):
        self.backend.hold_s = 0.5
        response = asyncio.run(
            speak(SimpleNamespace(text="hello", target="test-speaker"))
        )
        known, state, _ = self.broker.status(response.run_id)
        self.assertTrue(known)
        self.assertIn(state, ("PENDING", "RUNNING"))
        status = asyncio.run(speak_status(SimpleNamespace(run_id=response.run_id)))
        self.assertTrue(status.known)
        self.assertIn(status.state, ("PENDING", "RUNNING", "SUCCEEDED"))
        # Let the run finish before the patchers are torn down, so the worker
        # thread cannot reach the real backend after this test ends.
        self.assertTrue(self.broker.wait_for_terminal(response.run_id, 5.0))

    def test_status_for_an_unknown_run_reports_failed(self):
        status = asyncio.run(speak_status(SimpleNamespace(run_id="speak-nope")))
        self.assertFalse(status.known)
        self.assertEqual(status.state, "FAILED")

    def test_cancel_stops_the_run_and_reports_canceled(self):
        # Hold the run open so the cancel lands while it is still playing.
        self.backend.hold_s = 5.0
        response = asyncio.run(
            speak(SimpleNamespace(text="hello", target="test-speaker"))
        )
        cancel = asyncio.run(speak_cancel(SimpleNamespace(run_id=response.run_id)))
        self.assertTrue(cancel.accepted)
        known, state, _ = self.broker.status(response.run_id)
        self.assertTrue(known)
        self.assertEqual(state, "CANCELED")

    def test_cancel_of_an_unknown_run_is_not_accepted(self):
        cancel = asyncio.run(speak_cancel(SimpleNamespace(run_id="speak-nope")))
        self.assertFalse(cancel.accepted)

    def test_empty_text_is_rejected(self):
        with self.assertRaises(RuntimeError):
            asyncio.run(speak(SimpleNamespace(text="   ", target="test-speaker")))

    def test_speaker_busy_retries_without_losing_frames(self):
        stub = service_module.contracts_grpc.RobonixPrimitiveAudioSpeakerStub.return_value
        original = stub.Speaker.future.side_effect
        calls = []

        def flaky(frames):
            calls.append(1)
            if len(calls) == 1:
                class Busy(Exception):
                    def code(self):
                        return SimpleNamespace(name="RESOURCE_EXHAUSTED")

                def fail():
                    # Simulate the gRPC sender pulling a frame before the
                    # server rejects the stream as busy.
                    next(frames)
                    raise Busy("speaker is already in use by another stream")

                return _call_with(fail)
            return original(frames)

        stub.Speaker.future.side_effect = flaky
        response = asyncio.run(
            speak(SimpleNamespace(text="hello", target="test-speaker"))
        )
        self.assertTrue(self.broker.wait_for_terminal(response.run_id, 5.0))
        known, state, _ = self.broker.status(response.run_id)
        self.assertTrue(known)
        self.assertEqual(state, "SUCCEEDED")
        self.assertEqual(len(calls), 2)
        self.assertEqual(
            [frame.data for frame in self.played],
            [b"\x00\x01" * 32, b"\x02\x03" * 32],
        )

    def test_prewarmed_phrase_plays_from_cache_without_streaming(self):
        class WarmBackend:
            def __init__(self):
                self.streamed = []
                self.pcm = b"\x10\x11" * 2500

            async def synthesize(self, text, voice="", speed=1.0):
                return self.pcm

            async def synthesize_stream(self, text, voice="", speed=1.0):
                self.streamed.append(text)
                yield b"unexpected"

        backend = WarmBackend()
        for patcher in speak_patches(backend, self.played):
            patcher.start()
            self.addCleanup(patcher.stop)
        service_module._tts_servicer.prewarm(["我在"])  # i18n-ok: default Mandarin warm phrase
        response = asyncio.run(
            speak(SimpleNamespace(text="我在", target="test-speaker"))  # i18n-ok: default Mandarin acknowledgement
        )
        self.assertTrue(self.broker.wait_for_terminal(response.run_id, 5.0))
        known, state, _ = self.broker.status(response.run_id)
        self.assertTrue(known)
        self.assertEqual(state, "SUCCEEDED")
        self.assertEqual(backend.streamed, [])
        self.assertEqual(b"".join(frame.data for frame in self.played), backend.pcm)

    def test_streamed_playback_populates_the_tts_cache(self):
        response = asyncio.run(
            speak(SimpleNamespace(text="hello", target="test-speaker"))
        )
        self.assertTrue(self.broker.wait_for_terminal(response.run_id, 5.0))
        self.assertEqual(
            service_module._tts_servicer.cached_audio("hello", "", 1.0),
            b"\x00\x01" * 32 + b"\x02\x03" * 32,
        )


class EdgeLivenessTest(unittest.TestCase):
    def test_edge_synthesis_stops_when_the_request_is_no_longer_active(self):
        """A cancelled run must not keep downloading from Edge."""
        from speech_service import service as module

        chunks = []

        class FakeCommunicate:
            def __init__(self, text, voice, rate=""):
                self.text = text

            async def stream(self):
                for index in range(100):
                    chunks.append(index)
                    yield {"type": "audio", "data": b"x"}

        fake_edge_tts = SimpleNamespace(Communicate=FakeCommunicate)
        backend = module.EdgeTTSBackend()
        with patch.dict(sys.modules, {"edge_tts": fake_edge_tts}):
            token = module.bind_tts_request_active(lambda: False)
            try:
                with self.assertRaises(RuntimeError):
                    asyncio.run(backend.synthesize("hello"))
            finally:
                module.reset_tts_request_active(token)
        self.assertEqual(len(chunks), 0)


if __name__ == "__main__":
    unittest.main()
