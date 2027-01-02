# SPDX-License-Identifier: MulanPSL-2.0
"""Unit tests for the speech playback broker.

The broker is deliberately free of Atlas / gRPC imports, so these tests
exercise the queue, the lease and the cancel semantics directly.
"""
import queue
import threading
import time
import unittest
from contextlib import nullcontext
from unittest.mock import Mock

from speech_service.playback import (
    MAX_TRACKED_RUNS,
    WIRE_FRAME_BYTES,
    PlaybackBroker,
    Run,
    RunCancelled,
    SpeakerPipeline,
)
from speech_service.tts_runtime import tts_request_is_active


class FakePlayer:
    """A player the test controls: it blocks until released or cancelled."""

    def __init__(self):
        self.started = threading.Event()
        self.released = threading.Event()
        self.cancelled = threading.Event()
        self.runs = []

    def __call__(self, run):
        self.runs.append(run)
        self.started.set()
        while not self.released.wait(0.01):
            if run.cancel.is_set():
                self.cancelled.set()
                raise RunCancelled(f"run {run.run_id} cancelled")


class FakeBackend:
    """TTS backend whose stream yields one chunk before the test releases it."""

    def __init__(self):
        self.release = threading.Event()
        self.finished = threading.Event()

    async def synthesize_stream(self, text, voice="", speed=1.0):
        yield b"\x01\x02" * 64
        self.release.wait(5.0)
        yield b"\x03\x04" * 64
        self.finished.set()


class FloodingBackend:
    """A backend that never stops producing, so the chunk queue stays full."""

    async def synthesize_stream(self, text, voice="", speed=1.0):
        while True:
            yield b"\x05\x06" * 64


def consume_into(played):
    """Return a consume side effect that appends each frame as it arrives.

    The frames are pulled one at a time, so a test can observe that the
    first chunk reached the speaker while the synthesis was still running.
    """

    def _consume(frames):
        for frame in frames:
            played.append(frame)

    return _consume


def speaker_stub(consume):
    """A speaker stub shaped like the generated stream-unary one.

    `stub.Speaker.future(frames)` returns a call whose `result()` runs the
    consume side effect, mirroring the RPC handle the pipeline registers
    so a cancel can abort the call itself.
    """
    stub = Mock()

    def _future(frames):
        call = Mock()

        def _result():
            consume(frames)

        call.result.side_effect = _result
        return call

    stub.Speaker.future.side_effect = _future
    return stub


class BrokerTest(unittest.TestCase):
    def test_run_starts_pending_and_reaches_succeeded(self):
        player = FakePlayer()
        broker = PlaybackBroker(player)
        run = broker.start("speaker-a", "hello")
        known, state, _ = broker.status(run.run_id)
        self.assertTrue(known)
        self.assertIn(state, ("PENDING", "RUNNING"))
        self.assertTrue(player.started.wait(2.0))
        player.released.set()
        self.assertTrue(broker.wait_for_terminal(run.run_id, 2.0))
        known, state, detail = broker.status(run.run_id)
        self.assertTrue(known)
        self.assertEqual(state, "SUCCEEDED")
        self.assertEqual(detail, "spoke 5 chars on speaker-a")

    def test_second_run_on_same_target_waits_for_the_first(self):
        player = FakePlayer()
        broker = PlaybackBroker(player)
        first = broker.start("speaker-a", "one")
        self.assertTrue(player.started.wait(2.0))
        second = broker.start("speaker-a", "two")
        self.assertEqual(broker.status(first.run_id)[1], "RUNNING")
        self.assertEqual(broker.status(second.run_id)[1], "PENDING")
        player.released.set()
        self.assertTrue(broker.wait_for_terminal(first.run_id, 2.0))
        self.assertTrue(broker.wait_for_terminal(second.run_id, 2.0))
        self.assertEqual(broker.status(second.run_id)[1], "SUCCEEDED")

    def test_runs_on_different_targets_do_not_block_each_other(self):
        player = FakePlayer()
        broker = PlaybackBroker(player)
        broker.start("speaker-a", "one")
        self.assertTrue(player.started.wait(2.0))
        broker.start("speaker-b", "two")
        deadline = time.monotonic() + 2.0
        while len(player.runs) < 2 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(len(player.runs), 2)
        player.released.set()

    def test_cancel_truncates_playback_and_marks_the_run_canceled(self):
        player = FakePlayer()
        broker = PlaybackBroker(player)
        run = broker.start("speaker-a", "one")
        self.assertTrue(player.started.wait(2.0))
        accepted, _ = broker.cancel(run.run_id)
        self.assertTrue(accepted)
        self.assertTrue(player.cancelled.wait(2.0))
        self.assertTrue(broker.wait_for_terminal(run.run_id, 2.0))
        known, state, _ = broker.status(run.run_id)
        self.assertTrue(known)
        self.assertEqual(state, "CANCELED")

    def test_cancel_drops_the_in_flight_speaker_rpc(self):
        # Frames already buffered inside the gRPC client cannot be recalled,
        # so stopping frame production alone plays the utterance out in full;
        # the broker must also fire the player's abort hook.
        killed = threading.Event()

        class HookedPlayer(FakePlayer):
            def __call__(self, run):
                run.kill = killed.set
                super().__call__(run)

        player = HookedPlayer()
        broker = PlaybackBroker(player)
        run = broker.start("speaker-a", "one")
        self.assertTrue(player.started.wait(2.0))
        accepted, _ = broker.cancel(run.run_id)
        self.assertTrue(accepted)
        self.assertTrue(
            killed.wait(2.0),
            "cancel must abort the in-flight speaker RPC",
        )
        self.assertTrue(broker.wait_for_terminal(run.run_id, 2.0))
        self.assertEqual(broker.status(run.run_id)[1], "CANCELED")

    def test_cancel_with_empty_run_id_stops_playing_and_drops_queued(self):
        player = FakePlayer()
        broker = PlaybackBroker(player)
        playing = broker.start("speaker-a", "one")
        self.assertTrue(player.started.wait(2.0))
        queued = broker.start("speaker-a", "two")
        accepted, _ = broker.cancel("")
        self.assertTrue(accepted)
        self.assertTrue(broker.wait_for_terminal(playing.run_id, 2.0))
        self.assertTrue(broker.wait_for_terminal(queued.run_id, 2.0))
        self.assertEqual(broker.status(queued.run_id)[1], "CANCELED")

    def test_cancel_of_a_queued_run_settles_it_without_reaching_the_player(self):
        player = FakePlayer()
        broker = PlaybackBroker(player)
        first = broker.start("speaker-a", "one")
        self.assertTrue(player.started.wait(2.0))
        second = broker.start("speaker-a", "two")
        self.assertEqual(broker.status(second.run_id)[1], "PENDING")
        # The predecessor keeps playing past the cancel budget, so a cancel
        # that had to wait for the worker to reach the queued run would time
        # out instead of reporting a cancellation that is already decided.
        accepted, _ = broker.cancel(second.run_id, timeout=1.0)
        self.assertTrue(accepted)
        self.assertEqual(broker.status(second.run_id)[1], "CANCELED")
        self.assertEqual(
            [run.run_id for run in player.runs],
            [first.run_id],
            "the cancelled run must never reach the player",
        )
        # The playing run is untouched by its neighbour's cancel.
        self.assertEqual(broker.status(first.run_id)[1], "RUNNING")
        player.released.set()
        self.assertTrue(broker.wait_for_terminal(first.run_id, 2.0))
        self.assertEqual(broker.status(first.run_id)[1], "SUCCEEDED")

    def test_cancel_of_a_finished_run_is_not_accepted(self):
        player = FakePlayer()
        broker = PlaybackBroker(player)
        run = broker.start("speaker-a", "one")
        self.assertTrue(player.started.wait(2.0))
        player.released.set()
        self.assertTrue(broker.wait_for_terminal(run.run_id, 2.0))
        accepted, detail = broker.cancel(run.run_id)
        self.assertFalse(accepted)
        self.assertIn("SUCCEEDED", detail)

    def test_status_for_an_unknown_run_reports_failed(self):
        broker = PlaybackBroker(FakePlayer())
        known, state, detail = broker.status("speak-does-not-exist")
        self.assertFalse(known)
        self.assertEqual(state, "FAILED")
        self.assertIn("no such run", detail)

    def test_status_with_empty_run_id_addresses_the_most_recent_run(self):
        player = FakePlayer()
        broker = PlaybackBroker(player)
        run = broker.start("speaker-a", "one")
        known, state, _ = broker.status("")
        self.assertTrue(known)
        self.assertIn(state, ("PENDING", "RUNNING"))
        self.assertEqual(broker.status(run.run_id), broker.status(""))
        player.released.set()

    def test_a_failing_player_settles_the_run_as_failed(self):
        class ExplodingPlayer:
            def __call__(self, run):
                raise RuntimeError("speaker exploded")

        broker = PlaybackBroker(ExplodingPlayer())
        # The failure is reported through the log; capture it so the run
        # failure does not print a traceback over the test output.
        with self.assertLogs("speech.playback", level="ERROR"):
            run = broker.start("speaker-a", "one")
            self.assertTrue(broker.wait_for_terminal(run.run_id, 2.0))
        known, state, detail = broker.status(run.run_id)
        self.assertTrue(known)
        self.assertEqual(state, "FAILED")
        self.assertIn("speaker exploded", detail)

    def test_cancel_raises_when_the_run_does_not_settle(self):
        class StubbornPlayer:
            def __init__(self):
                self.started = threading.Event()

            def __call__(self, run):
                self.started.set()
                # Ignores the cancel, so the run never settles in time.
                while not run.cancel.is_set():
                    time.sleep(0.01)
                time.sleep(5.0)

        player = StubbornPlayer()
        broker = PlaybackBroker(player)
        run = broker.start("speaker-a", "one")
        # The cancel must land on a running run: a cancel that arrives
        # earlier drops the run from the queue and settles it at once.
        self.assertTrue(player.started.wait(2.0))
        with self.assertRaises(RuntimeError):
            broker.cancel(run.run_id, timeout=0.2)
        run.cancel.set()

    def test_the_registry_drops_old_finished_runs(self):
        player = FakePlayer()
        player.released.set()
        broker = PlaybackBroker(player)
        runs = [broker.start("speaker-a", "x") for _ in range(MAX_TRACKED_RUNS + 1)]
        self.assertTrue(broker.wait_for_terminal(runs[-1].run_id, 60.0))
        broker.start("speaker-a", "y")
        self.assertLessEqual(len(broker._runs), MAX_TRACKED_RUNS)
        known, _, _ = broker.status(runs[-1].run_id)
        self.assertTrue(known)
        known, _, _ = broker.status(runs[0].run_id)
        self.assertFalse(known)


class PipelineTest(unittest.TestCase):
    def test_first_chunk_reaches_the_speaker_before_synthesis_finishes(self):
        backend = FakeBackend()
        played = []
        stub = speaker_stub(consume_into(played))
        pipeline = SpeakerPipeline(backend, lambda: nullcontext(stub))
        run = Run(run_id="speak-test", target="speaker-a", text="hello")
        worker = threading.Thread(target=pipeline.play, args=(run,))
        worker.start()
        deadline = time.monotonic() + 2.0
        while not played and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(len(played), 1)
        self.assertFalse(backend.finished.is_set())
        backend.release.set()
        worker.join(timeout=3.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(len(played), 2)

    def test_cancel_raises_run_cancelled(self):
        backend = FakeBackend()
        stub = speaker_stub(consume_into([]))
        pipeline = SpeakerPipeline(backend, lambda: nullcontext(stub))
        run = Run(run_id="speak-test", target="speaker-a", text="hello")
        run.cancel.set()
        with self.assertRaises(RunCancelled):
            pipeline.play(run)

    def test_a_dead_speaker_stream_leaves_no_synthesiser_thread(self):
        # The backend never stops producing, so the synthesiser parks on a
        # full queue — the state that used to leak a spinning thread.
        backend = FloodingBackend()
        def _die(frames):
            raise RuntimeError("speaker stream died")

        stub = speaker_stub(_die)
        pipeline = SpeakerPipeline(backend, lambda: nullcontext(stub))
        run = Run(run_id="speak-dead-speaker", target="speaker-a", text="hello")
        with self.assertRaises(RuntimeError):
            pipeline.play(run)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            alive = [
                t
                for t in threading.enumerate()
                if t.name == "speech-synth-speak-dead-speaker"
            ]
            if not alive:
                break
            time.sleep(0.01)
        self.assertEqual(
            [
                t
                for t in threading.enumerate()
                if t.name == "speech-synth-speak-dead-speaker"
            ],
            [],
            "the synthesiser thread outlived the failed playback",
        )

    def test_the_consumer_stops_when_the_synthesiser_is_gone(self):
        pipeline = SpeakerPipeline(FakeBackend(), lambda: nullcontext(Mock()))
        run = Run(run_id="speak-test", target="speaker-a", text="hello")
        chunks = queue.Queue(maxsize=2)
        producer_done = threading.Event()
        producer_done.set()
        self.assertEqual(list(pipeline._frames(run, chunks, producer_done, [])), [])

    def test_a_large_chunk_is_split_into_bounded_wire_frames(self):
        pipeline = SpeakerPipeline(FakeBackend(), lambda: nullcontext(Mock()))
        run = Run(run_id="speak-split", target="speaker-a", text="hello")
        chunks = queue.Queue(maxsize=2)
        chunks.put(b"x" * (WIRE_FRAME_BYTES * 2 + 10))
        chunks.put(None)
        producer_done = threading.Event()
        producer_done.set()
        frames = list(pipeline._frames(run, chunks, producer_done, []))
        self.assertEqual(
            [len(frame.data) for frame in frames],
            [WIRE_FRAME_BYTES, WIRE_FRAME_BYTES, 10],
        )


class LivenessCallbackTest(unittest.TestCase):
    """The callback the pipeline binds for the backend must report both a
    cancelled run and an abandoned playback as inactive."""

    def test_an_abandoned_playback_reports_inactive(self):
        observed = []

        class RecordingBackend:
            async def synthesize_stream(self, text, voice="", speed=1.0):
                yield b"\x01" * 16
                # The consumer died after the first frame. Wait for the
                # pipeline to notice the abandoned playback and report it.
                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline:
                    if not tts_request_is_active():
                        observed.append(False)
                        return
                    time.sleep(0.01)
                observed.append(True)

        def consume_then_die(frames):
            for _frame in frames:
                raise RuntimeError("speaker stream died")

        stub = speaker_stub(consume_then_die)
        pipeline = SpeakerPipeline(RecordingBackend(), lambda: nullcontext(stub))
        run = Run(run_id="speak-liveness", target="speaker-a", text="hello")
        with self.assertRaises(RuntimeError):
            pipeline.play(run)
        deadline = time.monotonic() + 5.0
        while not observed and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(
            observed,
            [False],
            "the liveness callback did not report the abandonment",
        )

    def test_a_cancelled_run_reports_inactive(self):
        observed = []
        started = threading.Event()

        class RecordingBackend:
            async def synthesize_stream(self, text, voice="", speed=1.0):
                started.set()
                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline:
                    if not tts_request_is_active():
                        observed.append(False)
                        return
                    time.sleep(0.01)
                observed.append(True)
                yield b"\x01" * 16

        stub = speaker_stub(lambda frames: list(frames))
        pipeline = SpeakerPipeline(RecordingBackend(), lambda: nullcontext(stub))
        run = Run(run_id="speak-liveness-cancel", target="speaker-a", text="hello")

        def play_quietly():
            try:
                pipeline.play(run)
            except RunCancelled:
                pass

        worker = threading.Thread(target=play_quietly)
        worker.start()
        self.assertTrue(started.wait(2.0))
        run.cancel.set()
        worker.join(timeout=5.0)
        self.assertEqual(observed, [False])


class CancelledRunLoggingTest(unittest.TestCase):
    """A run that asked to be stopped must not be logged as a failure."""

    def test_a_cancelled_synthesis_is_not_logged_as_an_error(self):
        started = threading.Event()

        class CancellingBackend:
            async def synthesize_stream(self, text, voice="", speed=1.0):
                started.set()
                # The backend waits for the request to die, then aborts the
                # way the Edge backend aborts.
                while tts_request_is_active():
                    time.sleep(0.01)
                raise RuntimeError("Edge TTS synthesis cancelled")
                yield b""  # unreachable: marks this an async generator

        stub = speaker_stub(lambda frames: list(frames))
        pipeline = SpeakerPipeline(CancellingBackend(), lambda: nullcontext(stub))
        run = Run(run_id="speak-cancel-log", target="speaker-a", text="hello")
        outcome = []

        def play_quietly():
            try:
                pipeline.play(run)
            except RunCancelled as error:
                outcome.append(error)

        worker = threading.Thread(target=play_quietly)
        worker.start()
        self.assertTrue(started.wait(2.0))
        with self.assertNoLogs("speech.playback", level="ERROR"):
            run.cancel.set()
            worker.join(timeout=5.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(len(outcome), 1)


if __name__ == "__main__":
    unittest.main()
