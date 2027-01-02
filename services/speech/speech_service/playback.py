# SPDX-License-Identifier: MulanPSL-2.0
"""Playback broker — the single owner of speech playback.

`speech/speak` starts a run; this module owns the run registry, the
per-speaker FIFO queue and the one-run-per-speaker lease. `speech/speak/status`
reads a run and `speech/speak/cancel` stops one.

The broker imports no Atlas, gRPC or generated-proto symbol at module scope:
the player is injected and the wire chunk is built lazily. That keeps the
queueing and cancel semantics unit-testable without the service scaffolding.
"""

from __future__ import annotations

import array
import asyncio
import logging
import queue
import sys
import threading
import time
import uuid
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Deque, Dict, List, Optional

from speech_service.tts_runtime import (
    bind_tts_request_active,
    reset_tts_request_active,
)

log = logging.getLogger("speech.playback")

# Run states, verbatim from the dev guide's long-running-task table
# (docs/docs/developer-guide.md §14.5). The framework reads `state`
# directly and fails the calling node when it is missing or unknown.
STATE_PENDING = "PENDING"
STATE_RUNNING = "RUNNING"
STATE_SUCCEEDED = "SUCCEEDED"
STATE_FAILED = "FAILED"
STATE_CANCELED = "CANCELED"
# A dev-guide state the broker never produces: a caller whose wait budget
# expires reports it on its own side.
STATE_TIMEOUT = "TIMEOUT"

# Terminal states.
TERMINAL_STATES = frozenset(
    {STATE_SUCCEEDED, STATE_FAILED, STATE_CANCELED, STATE_TIMEOUT}
)

# The framework's own channel-close budget (system/atlas/src/client/channel.rs:626).
# A cancel that has not settled inside this window is reported as a failure
# rather than as a cancellation that did not happen.
CANCEL_TIMEOUT_S = 5.0

# How long the player waits for the synthesiser thread to notice a cancel
# before it settles the run anyway.
PRODUCER_JOIN_TIMEOUT_S = 1.0

# PCM chunks buffered between the synthesiser and the speaker stream. A bounded
# queue keeps an unbounded utterance from ballooning memory.
SYNTH_QUEUE_DEPTH = 8

# How long playback waits for a just-cancelled speaker stream to release its
# hardware lock before giving up on a new run.
SPEAKER_BUSY_RETRY_S = 5.0
# Delay between retries while the speaker primitive is still busy.
SPEAKER_BUSY_BACKOFF_S = 0.1

# 100 ms of 16 kHz mono s16le. TTS backends may hand over an entire utterance
# as one chunk; splitting it on the wire lets the speaker primitive observe a
# cancelled stream (and drop its playback buffer) within this frame instead of
# playing the rest of the interrupted utterance.
WIRE_FRAME_BYTES = 3200

# How many finished runs stay addressable. A long-lived robot would
# otherwise accumulate one registry entry per utterance forever; the
# recent ones are the ones a caller still polls.
MAX_TRACKED_RUNS = 256


class RunCancelled(Exception):
    """Raised inside the player when a run is cancelled mid-playback."""


def _speaker_busy(error: BaseException) -> bool:
    """True when the speaker primitive rejected a stream another holds."""
    code = getattr(error, "code", None)
    if not callable(code):
        return False
    try:
        status = code()
    except Exception:  # noqa: BLE001 - a malformed error is just not busy.
        return False
    return getattr(status, "name", "") == "RESOURCE_EXHAUSTED" and "already in use" in str(error)


def _scale_volume(chunk: bytes, volume_percent: int) -> bytes:
    """Scale s16le PCM by `volume_percent` (0..100) without touching hardware.

    Software gain works on every speaker primitive (local audio driver and
    reverse client bridge alike), where ALSA mixer controls do not exist.
    """
    if volume_percent >= 100:
        return chunk
    gain = max(0, volume_percent) / 100.0
    even = len(chunk) // 2 * 2
    samples = array.array("h")
    samples.frombytes(chunk[:even])
    if sys.byteorder != "little":
        samples.byteswap()
    if gain == 0:
        scaled = bytes(even)
    else:
        out = array.array("h", (
            max(-32768, min(32767, round(sample * gain))) for sample in samples
        ))
        if sys.byteorder != "little":
            out.byteswap()
        scaled = out.tobytes()
    # Keep a stray odd trailing byte (malformed chunk) instead of dropping audio.
    return scaled + chunk[even:]


@dataclass
class Run:
    """One utterance in flight through the broker."""

    # Stable, non-empty identifier addressing this run.
    run_id: str
    # Speaker provider id this run plays on.
    target: str
    # The utterance, kept for diagnostics.
    text: str
    # Current state — one of the STATE_* constants.
    state: str = STATE_PENDING
    # Human-readable progress or terminal note.
    detail: str = "queued"
    # Set to request that this run stops.
    cancel: threading.Event = field(default_factory=threading.Event)
    # Set once the run has reached a terminal state.
    finished: threading.Event = field(default_factory=threading.Event)
    # Abort hook the player registers once its speaker RPC is in flight.
    # Cancelling via end-of-stream alone cannot overtake frames already
    # buffered inside the gRPC client, so a mid-playback cancel must drop
    # the RPC itself; None until the RPC exists and after it ends.
    kill: Optional[Callable[[], None]] = None


class PlaybackBroker:
    """Owns speech runs: the registry, the per-target queue and the lease.

    One run per speaker target plays at a time. A second run on the same
    target waits behind the first; runs on different targets never block
    each other. A run cancelled while it is still queued never reaches the
    speaker at all.
    """

    def __init__(self, player: Callable[[Run], None]) -> None:
        """player — called on the target's worker thread with one run. It
        blocks until the utterance has been played or cancelled, and raises
        `RunCancelled` when the run was cancelled."""
        self._player = player
        # Serialises registry, queue and lease mutations; reentrant so the
        # helpers can call each other while holding it.
        self._guard = threading.RLock()
        # Insertion order is creation order, so the last entry is the most recent run.
        self._runs: Dict[str, Run] = {}
        # Per-target FIFO of runs a worker has not claimed yet.
        self._queues: Dict[str, Deque[Run]] = {}
        # The run currently holding each target's one-at-a-time lease.
        self._active: Dict[str, Run] = {}
        # The one daemon worker thread per target that drains its queue.
        self._workers: Dict[str, threading.Thread] = {}
        # Woken whenever a run is queued, so an idle worker claims it.
        self._changed = threading.Condition(self._guard)

    def start(self, target: str, text: str) -> Run:
        """Register a run and queue it on `target`. Returns immediately."""
        run = Run(run_id=f"speak-{uuid.uuid4().hex[:12]}", target=target, text=text)
        with self._guard:
            self._runs[run.run_id] = run
            self._queues.setdefault(target, deque()).append(run)
            self._evict_old_runs()
            self._ensure_worker(target)
            self._changed.notify_all()
        return run

    def status(self, run_id: str) -> tuple[bool, str, str]:
        """Return `(known, state, detail)` for `run_id`.

        An empty `run_id` addresses the most recent run. An unknown run
        reports `state=FAILED`: the framework reads `state` directly and
        fails the calling node when it is absent, so a status reply always
        carries a valid state.
        """
        with self._guard:
            run = self._runs.get(run_id) if run_id else self._most_recent()
        if run is None:
            return False, STATE_FAILED, f"no such run: {run_id!r}"
        return True, run.state, run.detail

    def cancel(self, run_id: str, timeout: float = CANCEL_TIMEOUT_S) -> tuple[bool, str]:
        """Stop a run and wait for it to settle.

        An explicit `run_id` stops exactly that run — runs queued behind it
        still play, because the caller cancelled one utterance and not the
        utterance sequence. An empty `run_id` stops everything currently
        playing and discards everything queued, so the robot goes quiet
        instead of continuing the rest of a narration. A run that is still
        queued settles at once, because it never reaches the speaker.

        Raises `RuntimeError` when the run has not settled within `timeout`.
        """
        with self._guard:
            if run_id:
                run = self._runs.get(run_id)
                if run is None:
                    return False, f"no such run: {run_id}"
                if run.state in TERMINAL_STATES:
                    return False, f"run {run_id} already {run.state}"
                self._abort(run)
                targets = [run]
            else:
                targets = list(self._active.values())
                for queued in self._queues.values():
                    targets.extend(queued)
                if not targets:
                    return False, "no active run"
                for run in targets:
                    self._abort(run)
            # A run still queued on its target never reaches the player, so it
            # settles inline; only runs already claimed need a bounded wait.
            waiting = [run for run in targets if not self._settle_queued(run)]
        # The guard is released before waiting: the worker needs it to settle.
        deadline = time.monotonic() + timeout
        for run in waiting:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not self.wait_for_terminal(run.run_id, remaining):
                raise RuntimeError(
                    f"speech run {run.run_id} did not stop within {timeout:.0f}s"
                )
        return True, "cancel requested"

    def _abort(self, run: Run) -> None:
        """Ask one run to stop and drop its in-flight speaker RPC.

        `run.kill` (when the speaker RPC has started) tears the RPC down from
        the client side so the speaker primitive stops draining buffered audio
        instead of playing the run to its natural end. Cancel the RPC first:
        setting `run.cancel` makes the frame generator return, which half-closes
        the request stream cleanly, and a server that only sees end-of-stream
        treats it as a normal finish and drains the speaker.
        """
        kill = run.kill
        if kill is not None:
            try:
                kill()
            except Exception:  # noqa: BLE001 - the wait below reports the outcome.
                log.exception("abort hook failed for run %s", run.run_id)
        run.cancel.set()

    def wait_for_terminal(self, run_id: str, timeout: float = 30.0) -> bool:
        """Block until the run is terminal. False when it times out."""
        with self._guard:
            run = self._runs.get(run_id)
        if run is None:
            return False
        return run.finished.wait(timeout)

    def _settle_queued(self, run: Run) -> bool:
        """Cancel a still-queued run inline; True when it had not been claimed.

        `_next_run` pops a run and marks it RUNNING under the same guard, so a
        run is either still queued or already claimed. Settling the queued one
        here keeps a successful cancellation from waiting out the predecessor
        that is still playing.
        """
        queued = self._queues.get(run.target)
        if queued is None:
            return False
        try:
            queued.remove(run)
        except ValueError:
            return False
        run.state = STATE_CANCELED
        run.detail = "cancelled before playback"
        run.finished.set()
        return True

    def _most_recent(self) -> Optional[Run]:
        """The most recently started run — dict order is insertion order."""
        if not self._runs:
            return None
        return self._runs[next(reversed(self._runs))]

    def _evict_old_runs(self) -> None:
        """Drop the oldest finished runs so the registry does not grow forever.

        Only finished runs are evicted — a queued or playing run must stay
        addressable — and the newest run is never among them.
        """
        if len(self._runs) <= MAX_TRACKED_RUNS:
            return
        for run_id, run in list(self._runs.items()):
            if len(self._runs) <= MAX_TRACKED_RUNS:
                break
            if run.state in TERMINAL_STATES:
                del self._runs[run_id]

    def _ensure_worker(self, target: str) -> None:
        """Start the worker thread for `target` if it is not already running."""
        worker = self._workers.get(target)
        if worker is not None and worker.is_alive():
            return
        worker = threading.Thread(
            target=self._run_target,
            args=(target,),
            name=f"speech-playback-{target}",
            daemon=True,
        )
        self._workers[target] = worker
        worker.start()

    def _next_run(self, target: str) -> Run:
        """Block until a run is queued on `target`, claim the lease and return it.

        A run cancelled while queued never reaches the speaker: it settles
        as CANCELED here and the worker moves on to the next one. Claiming
        the lease under the same lock that pops the run keeps a run from
        being invisible to a cancel that arrives in between.
        """
        with self._guard:
            while True:
                queued = self._queues.get(target)
                if queued:
                    run = queued.popleft()
                    if run.cancel.is_set():
                        run.state = STATE_CANCELED
                        run.detail = "cancelled before playback"
                        run.finished.set()
                        continue
                    run.state = STATE_RUNNING
                    run.detail = "playing"
                    self._active[target] = run
                    return run
                self._changed.wait()

    def _run_target(self, target: str) -> None:
        """Play one run at a time for `target`, for the life of the process."""
        while True:
            run = self._next_run(target)
            try:
                self._player(run)
            except RunCancelled:
                state, detail = STATE_CANCELED, "cancelled during playback"
            except Exception as exc:  # noqa: BLE001 - the run reports its own failure.
                log.exception("speech playback failed for run %s", run.run_id)
                state, detail = STATE_FAILED, str(exc)
            else:
                if run.cancel.is_set():
                    state, detail = STATE_CANCELED, "cancelled during playback"
                else:
                    state, detail = (
                        STATE_SUCCEEDED,
                        f"spoke {len(run.text)} chars on {target}",
                    )
            with self._guard:
                run.state = state
                run.detail = detail
                self._active.pop(target, None)
            run.finished.set()


class SpeakerPipeline:
    """Synthesise one run and play it on a speaker, cancellable mid-stream.

    The synthesiser runs on its own thread and pushes PCM into a bounded
    queue; the speaker primitive's client stream consumes that queue, so
    playback starts as soon as the first chunk exists instead of after the
    whole utterance has been synthesised.
    """

    def __init__(
        self,
        backend: Any,
        open_speaker: Callable[[], Any],
        queue_depth: int = SYNTH_QUEUE_DEPTH,
    ) -> None:
        """backend — TTS backend exposing `synthesize_stream(text, voice, speed)`.
        open_speaker — zero-argument callable returning a context manager
        that yields a speaker stub with a `Speaker(frames)` method.
        queue_depth — chunks buffered between the synthesiser and the speaker."""
        self._backend = backend
        self._open_speaker = open_speaker
        self._queue_depth = queue_depth

    def play(self, run: Run, volume_percent: int = 100) -> None:
        """Play `run` to completion, scaled to `volume_percent`. Raises
        `RunCancelled` if it was cancelled."""
        chunks: "queue.Queue[Optional[bytes]]" = queue.Queue(maxsize=self._queue_depth)
        failure: List[BaseException] = []
        aborted = threading.Event()
        producer_done = threading.Event()
        producer = threading.Thread(
            target=self._produce,
            args=(run, chunks, failure, aborted, producer_done, volume_percent),
            name=f"speech-synth-{run.run_id}",
            daemon=True,
        )
        producer.start()
        sent: List[bytes] = []
        deadline = time.monotonic() + SPEAKER_BUSY_RETRY_S
        try:
            while True:
                frames = self._frames(run, chunks, producer_done, sent)
                try:
                    with self._open_speaker() as stub:
                        # `future` hands the call object back before the response, so
                        # the broker can cancel the RPC itself. A plain blocking
                        # `stub.Speaker(...)` cannot be stopped by another thread, and
                        # merely stopping frame production leaves every frame already
                        # buffered in the gRPC client to play out in full.
                        call = stub.Speaker.future(frames)
                        run.kill = call.cancel
                        try:
                            call.result()
                        except Exception as exc:  # noqa: BLE001 - RPC errors carry the state below.
                            # A cancelled RPC surfaces here before end-of-stream is
                            # observed; that is the requested stop, not a failure.
                            if not run.cancel.is_set():
                                raise
                        finally:
                            run.kill = None
                    break
                except Exception as exc:  # noqa: BLE001 - retried only when busy.
                    try:
                        frames.close()
                    except Exception:  # noqa: BLE001 - the stream already ended.
                        pass
                    if run.cancel.is_set() or not _speaker_busy(exc):
                        raise
                    if time.monotonic() >= deadline:
                        raise
                    log.info(
                        "speaker busy, retrying run %s in %.1fs",
                        run.run_id,
                        SPEAKER_BUSY_BACKOFF_S,
                    )
                    time.sleep(SPEAKER_BUSY_BACKOFF_S)
        finally:
            # The speaker stream can die before the run is cancelled. The
            # synthesiser would then block forever on a queue nobody drains,
            # so it needs its own stop signal — `run.cancel` cannot carry it,
            # because a failed playback must not be reported as a cancellation.
            aborted.set()
            producer.join(timeout=PRODUCER_JOIN_TIMEOUT_S)
        if run.cancel.is_set():
            # A cancelled run reports CANCELED even when the synthesis failed
            # as a consequence of the cancellation.
            raise RunCancelled(f"run {run.run_id} cancelled during playback")
        if failure:
            raise failure[0]

    def _produce(
        self,
        run: Run,
        chunks: "queue.Queue[Optional[bytes]]",
        failure: List[BaseException],
        aborted: threading.Event,
        producer_done: threading.Event,
        volume_percent: int,
    ) -> None:
        """Synthesise `run` into `chunks`; the sentinel ends the stream."""
        token = bind_tts_request_active(
            lambda: not run.cancel.is_set() and not aborted.is_set()
        )
        loop = asyncio.new_event_loop()
        try:
            asyncio.set_event_loop(loop)
            generator = self._backend.synthesize_stream(run.text, "", 1.0)
            while True:
                if run.cancel.is_set() or aborted.is_set():
                    return
                try:
                    chunk = loop.run_until_complete(generator.__anext__())
                except StopAsyncIteration:
                    break
                if volume_percent < 100:
                    chunk = _scale_volume(chunk, volume_percent)
                if not self._offer(chunks, chunk, run, aborted):
                    return
        except Exception as exc:  # noqa: BLE001 - reported on the run.
            if run.cancel.is_set() or aborted.is_set():
                # The run asked for this stop, so the backend's abort is the
                # expected consequence, not a synthesis failure.
                log.info("speech synthesis stopped for run %s: %s", run.run_id, exc)
            else:
                log.exception("speech synthesis failed for run %s", run.run_id)
            failure.append(exc)
        finally:
            try:
                reset_tts_request_active(token)
                asyncio.set_event_loop(None)
                loop.close()
            finally:
                # The sentinel ends the consumer's stream and must be
                # delivered even when the teardown above fails, or the
                # consumer waits for a chunk that will never arrive.
                try:
                    chunks.put(None, timeout=1.0)
                except queue.Full:
                    pass
                producer_done.set()

    def _offer(
        self,
        chunks: "queue.Queue[Optional[bytes]]",
        chunk: bytes,
        run: Run,
        aborted: threading.Event,
    ) -> bool:
        """Push one chunk, waiting for room.

        False when the run is cancelled or the playback was abandoned.
        """
        while not run.cancel.is_set() and not aborted.is_set():
            try:
                chunks.put(chunk, timeout=0.1)
                return True
            except queue.Full:
                continue
        return False

    def _frames(
        self,
        run: Run,
        chunks: "queue.Queue[Optional[bytes]]",
        producer_done: threading.Event,
        sent: List[bytes],
    ):
        """Yield fixed-size wire frames until the run ends or is cancelled.

        `sent` records chunks already pulled from the queue so a retry after a
        rejected busy speaker stream can replay them.
        """
        import audio_pb2

        sequence = 0
        replayed = 0
        replay_until = len(sent)
        while True:
            if run.cancel.is_set():
                return
            if replayed < replay_until:
                chunk = sent[replayed]
                replayed += 1
            else:
                try:
                    chunk = chunks.get(timeout=0.1)
                except queue.Empty:
                    if producer_done.is_set():
                        # The synthesiser is gone without a sentinel — nothing
                        # more will arrive, so end the stream rather than wait.
                        return
                    continue
                if chunk is None:
                    return
                if run.cancel.is_set():
                    # The cancel landed while this chunk was waiting. Drop it, so
                    # no audio reaches the speaker after the cancel was asked for.
                    return
                sent.append(chunk)
            for offset in range(0, len(chunk), WIRE_FRAME_BYTES):
                if run.cancel.is_set():
                    return
                sequence += 1
                yield audio_pb2.AudioChunk(
                    data=chunk[offset : offset + WIRE_FRAME_BYTES],
                    timestamp_ns=0,
                    sequence=sequence,
                    duration_s=0.0,
                )
