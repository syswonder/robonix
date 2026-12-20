"""Regression tests for cancelling speaker playback after the request stream ends."""
import sys
import threading
import types
import unittest
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from audio_driver.speaker_driver import SpeakerDriver  # noqa: E402


class FakeStdin:
    def __init__(self, on_close=None):
        self.closed = threading.Event()
        self._on_close = on_close

    def write(self, data):
        pass

    def flush(self):
        pass

    def close(self):
        self.closed.set()
        if self._on_close is not None:
            self._on_close()


class FakeProcess:
    """Stays alive until terminated, modelling an aplay drain that can stall."""

    def __init__(self, stdin):
        self.stdin = stdin
        self._terminated = threading.Event()

    def poll(self):
        return 0 if self._terminated.is_set() else None

    def wait(self, timeout=None):
        if self._terminated.wait(timeout):
            return 0
        raise __import__("subprocess").TimeoutExpired("fake-aplay", timeout)

    def terminate(self):
        self._terminated.set()

    def kill(self):
        self._terminated.set()


class FakeContext:
    def __init__(self):
        self.active = True
        self._callbacks = []

    def add_callback(self, fn):
        self._callbacks.append(fn)

    def is_active(self):
        return self.active

    def cancel(self):
        self.active = False
        for fn in self._callbacks:
            fn()

    def set_code(self, code):
        pass

    def set_details(self, details):
        pass


def load_main_with_stubs():
    robonix_api = types.ModuleType("robonix_api")

    class Primitive:
        def __init__(self, **kwargs):
            pass

        def grpc(self, *args, **kwargs):
            def decorator(fn):
                return fn
            return decorator

        def on_init(self, fn):
            return fn

        def on_shutdown(self, fn):
            return fn

        def run(self):
            pass

    robonix_api.Primitive = Primitive
    robonix_api.Ok = lambda *a, **k: None
    robonix_api.Err = lambda *a, **k: None
    robonix_api.Deferred = lambda *a, **k: None

    audio_pb2 = types.ModuleType("audio_pb2")
    audio_pb2.AudioDevice = lambda **kwargs: kwargs
    audio_pb2.ListAudioDevices_Response = lambda **kwargs: kwargs
    audio_pb2.SelectAudioDevice_Response = lambda **kwargs: kwargs

    std_msgs_pb2 = types.ModuleType("std_msgs_pb2")
    std_msgs_pb2.Empty = lambda: types.SimpleNamespace(kind="Empty")

    alsa_utils = types.ModuleType("audio_driver.alsa_utils")
    alsa_utils.scan_alsa_devices = lambda: []
    alsa_utils.find_default_mic = lambda devices: None
    alsa_utils.find_default_speaker = lambda devices: None

    mic_driver = types.ModuleType("audio_driver.mic_driver")
    mic_driver.MicDriver = object
    mic_driver.probe_mic_sample_rate = lambda device_id: 48000

    grpc = types.ModuleType("grpc")
    grpc.StatusCode = types.SimpleNamespace(
        RESOURCE_EXHAUSTED="RESOURCE_EXHAUSTED", UNAVAILABLE="UNAVAILABLE"
    )

    sys.modules["robonix_api"] = robonix_api
    sys.modules["audio_pb2"] = audio_pb2
    sys.modules["std_msgs_pb2"] = std_msgs_pb2
    sys.modules["grpc"] = grpc
    sys.modules["audio_driver.alsa_utils"] = alsa_utils
    sys.modules["audio_driver.mic_driver"] = mic_driver

    import audio_driver.main as main_module
    return main_module


class SpeakerStreamCancellationTest(unittest.TestCase):
    def setUp(self):
        self.main = load_main_with_stubs()
        self.main.speaker_driver = SpeakerDriver(device_id="null")
        self.main._speaker_stream_lock = threading.Lock()

    def _run_eof_with_drain(self, terminate_on_cancel):
        stdin_closed = threading.Event()
        process = FakeProcess(FakeStdin(stdin_closed.set))
        self.main.speaker_driver._process = process
        context = FakeContext()
        result = {}

        def run():
            chunks = iter([types.SimpleNamespace(data=b"\x00\x00")])
            result["value"] = self.main.speaker_stream(chunks, context)

        thread = threading.Thread(target=run)
        thread.start()
        self.assertTrue(stdin_closed.wait(timeout=1), "drain did not start")
        if terminate_on_cancel:
            context.cancel()
        else:
            process.terminate()
        thread.join(timeout=1)
        self.assertFalse(thread.is_alive(), "speaker_stream did not finish in time")
        return process, context, result

    def test_cancel_after_eof_aborts_stalled_drain(self):
        process, _, result = self._run_eof_with_drain(terminate_on_cancel=True)
        self.assertTrue(process.poll() is not None)
        self.assertEqual(result["value"].kind, "Empty")
        self.assertTrue(self.main._speaker_stream_lock.acquire(blocking=False))
        self.main._speaker_stream_lock.release()

    def test_normal_eof_drains_and_releases_stream(self):
        process, _, result = self._run_eof_with_drain(terminate_on_cancel=False)
        self.assertIsNotNone(process.poll())
        self.assertEqual(result["value"].kind, "Empty")
        self.assertTrue(self.main._speaker_stream_lock.acquire(blocking=False))
        self.main._speaker_stream_lock.release()


if __name__ == "__main__":
    unittest.main()
