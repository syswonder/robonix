# SPDX-License-Identifier: MulanPSL-2.0
import os
import sys
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from sensevoice_service import audio
from sensevoice_service.backend import SenseVoiceASRBackend


class AudioAdaptTest(unittest.TestCase):
    def test_resample_and_mono_mix(self):
        rate = 32000
        t = np.arange(rate, dtype=np.float32) / rate
        tone = (np.sin(2 * np.pi * 440 * t) * 16000).astype(np.int16).tobytes()
        adapted = audio.adapt(tone, "pcm_s16le", rate)
        self.assertEqual(len(adapted), 2 * 16000)  # 1 s of 16 kHz s16le
        out = np.frombuffer(adapted, dtype=np.int16).astype(np.float32) / 32768.0
        # 440 Hz tone preserved after 32k→16k resampling.
        spectrum = np.abs(np.fft.rfft(out))
        self.assertEqual(int(np.argmax(spectrum)), round(440 / (16000 / out.size)))

    def test_wav_container_is_decoded(self):
        import io
        import wave

        rate = 8000
        tone = (np.sin(2 * np.pi * 440 * np.arange(2 * rate)) * 16000).astype(np.int16)
        buf = io.BytesIO()
        with wave.open(buf, "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(rate)
            wf.writeframes(tone.tobytes())
        adapted = audio.adapt(buf.getvalue(), "wav")
        self.assertEqual(len(adapted), 4 * 16000)  # 2 s upsampled to 16 kHz

    def test_estimate_sample_rate_falls_back_on_bad_metadata(self):
        self.assertEqual(audio.estimate_sample_rate(b"\0" * 3200, 0.1), 16000)
        self.assertEqual(audio.estimate_sample_rate(b"\0" * 3200, 0.0), 16000)


class SenseVoiceBackendTest(unittest.TestCase):
    # 2 s of 16 kHz mono s16le: one chunk just reaches the re-transcribe
    # threshold, so each fed chunk triggers exactly one inference.
    CHUNK = b"\0" * (2 * 16000 * 2)

    def backend(self, results):
        backend = SenseVoiceASRBackend.__new__(SenseVoiceASRBackend)
        backend._np = np
        backend._model = Mock()
        # Consume the scripted results in order, repeating the last one so
        # partial schedules that depend on inference count stay deterministic.
        scripted = iter(results)

        def generate(**kwargs):
            return [{"text": next(scripted, results[-1])}]

        backend._model.generate.side_effect = generate
        backend._postprocess = lambda text: text
        backend._lock = threading.Lock()
        return backend

    def test_partials_are_appended_and_final_replaces(self):
        for final in ("你好，世界。", ""):  # i18n-ok: Chinese transcript fixture
            with self.subTest(final=final):
                backend = self.backend(["你好，", "你好，世界。", final])  # i18n-ok: Chinese transcript fixture
                events = list(backend.recognize_stream([self.CHUNK, self.CHUNK]))
                self.assertEqual([event["text"] for event in events[:-1]], ["你好，", "世界。"])  # i18n-ok: Chinese transcript fixture
                self.assertTrue(events[-1]["is_final"])
                self.assertEqual(events[-1]["text"], final)
                wav = backend._model.generate.call_args.kwargs["input"]
                self.assertEqual(wav.size, 4 * 16000)  # both chunks buffered
                self.assertTrue((wav >= -1.0).all() and (wav <= 1.0).all())

    def test_revised_partial_is_held_back_for_the_final(self):
        backend = self.backend(["你好，", "您好世界。", "您好世界。"])  # i18n-ok: Chinese transcript fixture
        events = list(backend.recognize_stream([self.CHUNK, self.CHUNK]))
        # "您好世界。" does not extend "你好，", so only the final may revise.  # i18n-ok: Chinese transcript fixture
        self.assertEqual([event["text"] for event in events[:-1]], ["你好，"])  # i18n-ok: Chinese transcript fixture
        self.assertEqual(events[-1]["text"], "您好世界。")  # i18n-ok: Chinese transcript fixture
        self.assertTrue(events[-1]["is_final"])

    def test_silence_emits_nothing(self):
        backend = self.backend(["", ""])
        self.assertEqual(list(backend.recognize_stream([self.CHUNK, self.CHUNK])), [])

    def test_emotion_emoji_is_stripped(self):
        backend = self.backend(["你好世界😊"])  # i18n-ok: Chinese transcript fixture
        self.assertEqual(backend.recognize(b"\0\0", "pcm_s16le", 16000, "")["text"], "你好世界")  # i18n-ok: Chinese transcript fixture

    def test_buffer_cap_drops_audio_beyond_thirty_seconds(self):
        backend = self.backend(["x"])
        list(backend.recognize_stream([self.CHUNK] * 20))
        wav = backend._model.generate.call_args.kwargs["input"]
        self.assertEqual(wav.size, 30 * 16000)

    def test_model_env_override_and_id_fallback(self):
        funasr = SimpleNamespace(AutoModel=Mock())
        from funasr.utils import postprocess_utils

        with patch.dict(sys.modules, {"funasr": funasr, "funasr.utils.postprocess_utils": postprocess_utils}), \
             patch.dict(os.environ, {"SENSEVOICE_MODEL": "/models/custom"}, clear=True):
            SenseVoiceASRBackend()
        self.assertEqual(funasr.AutoModel.call_args.kwargs["model"], "/models/custom")

        funasr = SimpleNamespace(AutoModel=Mock())
        with patch.dict(sys.modules, {"funasr": funasr, "funasr.utils.postprocess_utils": postprocess_utils}), \
             patch.dict(os.environ, {}, clear=True), \
             patch("pathlib.Path.is_dir", return_value=False):
            SenseVoiceASRBackend()
        self.assertEqual(funasr.AutoModel.call_args.kwargs["model"], "iic/SenseVoiceSmall")
        self.assertEqual(funasr.AutoModel.call_args.kwargs["device"], "cpu")
        self.assertTrue(funasr.AutoModel.call_args.kwargs["disable_update"])


if __name__ == "__main__":
    unittest.main()
