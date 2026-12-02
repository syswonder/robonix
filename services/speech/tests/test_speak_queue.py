# SPDX-License-Identifier: MulanPSL-2.0
"""Tests for the queued, cancellable speech run against Tencent TTS."""
import asyncio
import base64
import os
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from speech_service import service as service_module
from speech_service.playback import PlaybackBroker
from speech_service.service import speak
from speech_service.tencent_cloud import TencentTTSBackend
from speech_service.tts_runtime import tts_request_is_active

from speak_fixture import speak_patches

_HAN_CHAR = "\N{CJK UNIFIED IDEOGRAPH-7532}"
_SHORT_CJK_TEXT = _HAN_CHAR * 6

_ENVIRONMENT = {
    "TENCENTCLOUD_SECRET_ID": "test-id",
    "TENCENTCLOUD_SECRET_KEY": "test-key",
    "TENCENT_TTS_MAX_CHARS": "140",
}


class SpeakTencentTest(unittest.IsolatedAsyncioTestCase):
    async def _run_speak(self, text):
        """Run one speech run through Tencent TTS and capture provider/playback data."""
        provider_payloads = []
        played_frames = []

        def provider_response(payload):
            if len(payload["Text"]) > 140:
                raise RuntimeError("UnsupportedOperation.TextTooLong")
            provider_payloads.append(payload)
            pcm = b"\x00\x00" * len(payload["Text"])
            return {"Audio": base64.b64encode(pcm).decode("ascii")}

        with patch.dict(os.environ, _ENVIRONMENT, clear=True):
            backend = TencentTTSBackend()
            backend._post_json = provider_response
            for patcher in speak_patches(backend, played_frames):
                patcher.start()
                self.addCleanup(patcher.stop)
            broker = PlaybackBroker(service_module._play_run)
            self.addCleanup(setattr, service_module, "_broker", service_module._broker)
            service_module._broker = broker
            response = await speak(SimpleNamespace(text=text, target="test-speaker"))
            self.assertTrue(broker.wait_for_terminal(response.run_id, 10.0))
        return provider_payloads, played_frames, response

    async def test_speak_plays_every_long_text_segment_in_order(self):
        """The run plays the whole utterance, segment by segment."""
        text = _HAN_CHAR * 244
        provider_payloads, played_frames, response = await self._run_speak(text)

        sent = [payload["Text"] for payload in provider_payloads]
        self.assertEqual([len(segment) for segment in sent], [140, 104])
        self.assertEqual("".join(sent), text)
        self.assertEqual(
            b"".join(frame.data for frame in played_frames), b"\x00\x00" * 244
        )
        self.assertTrue(response.accepted)
        self.assertTrue(response.run_id)

    async def test_speak_keeps_short_text_single_request_behavior(self):
        """A short utterance still costs one provider request."""
        text = _SHORT_CJK_TEXT
        provider_payloads, played_frames, response = await self._run_speak(text)

        self.assertEqual([payload["Text"] for payload in provider_payloads], [text])
        self.assertEqual(
            b"".join(frame.data for frame in played_frames),
            b"\x00\x00" * len(text),
        )
        self.assertTrue(response.accepted)

    async def test_cancel_stops_the_run_after_the_first_segment(self):
        """A cancelled run requests no later Tencent segment and plays nothing."""
        text = _HAN_CHAR * 244
        # A threading.Event, not an asyncio one: the provider runs on a worker
        # thread and sets it from there.
        first_started = threading.Event()
        provider_payloads = []
        played_frames = []

        def provider_response(payload):
            provider_payloads.append(payload)
            if len(provider_payloads) == 1:
                first_started.set()
                # Hold the first segment until the run is cancelled, so the
                # cancel is guaranteed to land before the next segment.
                deadline = time.monotonic() + 3.0
                while tts_request_is_active() and time.monotonic() < deadline:
                    time.sleep(0.01)
            pcm = b"\x00\x00" * len(payload["Text"])
            return {"Audio": base64.b64encode(pcm).decode("ascii")}

        with patch.dict(os.environ, _ENVIRONMENT, clear=True):
            backend = TencentTTSBackend()
            backend._post_json = provider_response
            for patcher in speak_patches(backend, played_frames):
                patcher.start()
                self.addCleanup(patcher.stop)
            broker = PlaybackBroker(service_module._play_run)
            self.addCleanup(setattr, service_module, "_broker", service_module._broker)
            service_module._broker = broker
            response = await speak(SimpleNamespace(text=text, target="test-speaker"))
            self.assertTrue(await asyncio.to_thread(first_started.wait, 3.0))
            accepted, _ = await asyncio.to_thread(broker.cancel, response.run_id, 5.0)

        self.assertTrue(accepted)
        # The second segment is never requested: the Tencent backend checks
        # the liveness flag before every segment.
        self.assertEqual(len(provider_payloads), 1)
        self.assertEqual(provider_payloads[0]["Text"], _HAN_CHAR * 140)
        # The cancel landed while the first segment was still being
        # synthesised, so no audio reached the speaker at all.
        self.assertEqual(played_frames, [])
        self.assertEqual(broker.status(response.run_id)[1], "CANCELED")


if __name__ == "__main__":
    unittest.main()
