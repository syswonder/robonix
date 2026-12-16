# SPDX-License-Identifier: MulanPSL-2.0
"""Tests for the speech set_volume MCP tool and software gain playback."""
import asyncio
import json
import unittest
from types import SimpleNamespace

from speech_service import service as service_module
from speech_service.playback import PlaybackBroker, _scale_volume
from speech_service.service import list_speakers, set_volume, speak

from speak_fixture import speak_patches
from test_speak_async import _FakeBackend


class SetVolumeTest(unittest.TestCase):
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
        service_module._speaker_volumes.clear()
        self.addCleanup(service_module._speaker_volumes.clear)
        self.broker = PlaybackBroker(service_module._play_run)
        self.addCleanup(setattr, service_module, "_broker", service_module._broker)
        service_module._broker = self.broker

    def test_set_volume_persists_and_is_reported_by_list_speakers(self):
        response = asyncio.run(
            set_volume(SimpleNamespace(target="test-speaker", volume_percent=40))
        )
        self.assertTrue(response.ok)
        self.assertEqual(response.volume_percent, 40)
        self.assertIn("test-speaker", response.detail)

        speakers = json.loads(list_speakers(SimpleNamespace(namespace_prefix="")).speakers_json)
        self.assertEqual(len(speakers), 1)
        self.assertEqual(speakers[0]["provider_id"], "test-speaker")
        self.assertEqual(speakers[0]["volume_percent"], 40)

    def test_default_target_uses_the_discovered_speaker(self):
        response = asyncio.run(
            set_volume(SimpleNamespace(target="", volume_percent=25))
        )
        self.assertEqual(response.volume_percent, 25)
        self.assertIn("test-speaker", response.detail)

    def test_out_of_range_volume_is_rejected(self):
        for volume in (-1, 101):
            with self.assertRaises(RuntimeError):
                asyncio.run(
                    set_volume(SimpleNamespace(target="test-speaker", volume_percent=volume))
                )

    def test_unknown_target_is_rejected(self):
        with self.assertRaises(RuntimeError):
            asyncio.run(
                set_volume(SimpleNamespace(target="no-such-speaker", volume_percent=50))
            )

    def test_speak_applies_the_configured_volume_as_software_gain(self):
        asyncio.run(set_volume(SimpleNamespace(target="test-speaker", volume_percent=50)))
        response = asyncio.run(
            speak(SimpleNamespace(text="hello", target="test-speaker"))
        )
        self.assertTrue(self.broker.wait_for_terminal(response.run_id, 5.0))
        self.assertEqual(len(self.played), 2)
        # Input chunks are 32 copies of s16le 256 and 770; 50% halves them.
        self.assertEqual(self.played[0].data, (128).to_bytes(2, "little") * 32)
        self.assertEqual(self.played[1].data, (385).to_bytes(2, "little") * 32)

    def test_default_volume_leaves_pcm_unchanged(self):
        response = asyncio.run(
            speak(SimpleNamespace(text="hello", target="test-speaker"))
        )
        self.assertTrue(self.broker.wait_for_terminal(response.run_id, 5.0))
        self.assertEqual(self.played[0].data, b"\x00\x01" * 32)


class ScaleVolumeTest(unittest.TestCase):
    def test_full_volume_is_a_passthrough(self):
        self.assertEqual(_scale_volume(b"\x00\x01", 100), b"\x00\x01")

    def test_zero_volume_is_silence(self):
        self.assertEqual(_scale_volume(b"\x00\x01" * 4, 0), b"\x00\x00" * 4)

    def test_scaling_rounds_samples_and_keeps_a_trailing_odd_byte(self):
        # 770 (0x0302) at 50% is 385 (0x0181), little-endian bytes 81 01.
        self.assertEqual(_scale_volume(b"\x02\x03\xff", 50), b"\x81\x01\xff")


if __name__ == "__main__":
    unittest.main()
