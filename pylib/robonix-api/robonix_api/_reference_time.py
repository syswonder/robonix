# SPDX-License-Identifier: MulanPSL-2.0
"""Selected reference readings for the Webots primitive workers."""

import asyncio
import json
import logging
import threading
import time
from uuid import uuid4

import grpc

from .atlas import ATLAS

log = logging.getLogger(__name__)
_CONTRACT = "robonix/system/chronos/reference_time"


class _ReferenceClock:
    def __init__(self, config, consumer):
        config = config or {}
        self.kind = config.get("kind", "linux_system")
        if self.kind not in ("linux_system", "ros_time"):
            raise ValueError("reference kind must be linux_system or ros_time")
        self.provider = config.get("provider_id", "chronos")
        if not isinstance(self.provider, str) or not self.provider or self.provider.strip() != self.provider:
            raise ValueError("reference provider_id must be nonempty and whitespace-normalized")
        self.consumer = f"{consumer}/{uuid4().hex}"
        self._lock = threading.Lock()
        self._reading = None
        self._received_at = 0.0
        self._failure = None
        self._connection = 0
        self._closed = threading.Event()
        self._loop = None
        self._task = None
        self._thread = None
        if self.kind == "ros_time":
            from robonix_contracts_pb2_grpc import RobonixSystemChronosReferenceTimeStub
            self._stub_type = RobonixSystemChronosReferenceTimeStub
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def read(self):
        """Return (nanoseconds, generation, connection), or None while unavailable."""
        if self._closed.is_set():
            raise RuntimeError("reference subscription stopped")
        if self.kind == "linux_system":
            from robonix_chronos_clock import reference_time

            sample = reference_time()
            return (sample.timestamp_ns, sample.generation, 0) if sample.available else None
        with self._lock:
            if self._failure is not None:
                raise RuntimeError(f"reference subscription failed: {self._failure}")
            if time.monotonic() - self._received_at >= 5.0:
                return None
            return self._reading

    def close(self):
        self._closed.set()
        with self._lock:
            loop, task = self._loop, self._task
            if loop is not None and not loop.is_closed():
                loop.call_soon_threadsafe(task.cancel)
        if self._thread is not None:
            self._thread.join(timeout=8.0)
            if self._thread.is_alive():
                raise RuntimeError("reference subscription did not stop")
        with self._lock:
            if self._failure is not None:
                raise RuntimeError(f"reference subscription failed: {self._failure}")

    def _release(self, channel_id):
        stub, wire = ATLAS._wire_stub, ATLAS._wire_pb
        if channel_id is not None:
            stub.DisconnectCapability(wire.DisconnectCapabilityRequest(channel_id=channel_id), timeout=1.0)
            return

        # A lost Connect reply may have allocated an edge. This subscriber has its own ID.
        response = stub.InspectAtlas(wire.InspectAtlasRequest(), timeout=2.0)
        for channel_id, channel in json.loads(response.json)["channels"].items():
            if (channel["consumer_id"] == self.consumer and channel["provider_id"] == self.provider
                    and channel["contract_id"] == _CONTRACT
                    and channel["transport"] == "TRANSPORT_GRPC"):
                stub.DisconnectCapability(wire.DisconnectCapabilityRequest(channel_id=channel_id), timeout=1.0)

    async def _release_with_retry(self, channel_id):
        # A failed disconnect may leave an edge open in Atlas.
        while True:
            try:
                await asyncio.to_thread(self._release, channel_id)
                return
            except grpc.RpcError as exc:
                log.warning("Chronos reference channel cleanup failed: %s", exc.code())
            if self._closed.is_set():
                return
            await asyncio.sleep(1.0)

    def _run(self):
        try:
            asyncio.run(self._follow())
        except asyncio.CancelledError:
            pass
        except Exception as exc:
            with self._lock:
                self._failure = exc
            log.exception("Chronos reference subscription failed")

    async def _follow(self):
        with self._lock:
            self._loop = asyncio.get_running_loop()
            self._task = asyncio.current_task()
        try:
            while not self._closed.is_set():
                edge = None
                try:
                    connect = asyncio.create_task(asyncio.to_thread(
                        ATLAS._allocate_channel, self.consumer, self.provider,
                        _CONTRACT, "grpc", timeout=2.0,
                    ))
                    try:
                        edge = await asyncio.shield(connect)
                    except asyncio.CancelledError:
                        result, = await asyncio.gather(connect, return_exceptions=True)
                        if not isinstance(result, BaseException):
                            edge = result
                        raise
                    self._connection += 1
                    await self._read_samples(edge.endpoint)
                except (grpc.RpcError, OSError, asyncio.TimeoutError) as exc:
                    log.warning("Chronos reference unavailable: %s", exc)
                finally:
                    with self._lock:
                        self._reading = None
                    await self._release_with_retry(edge.channel_id if edge else None)
                if not self._closed.is_set():
                    await asyncio.sleep(1.0)
        finally:
            with self._lock:
                self._loop = self._task = None

    async def _read_samples(self, endpoint):
        from google.protobuf.empty_pb2 import Empty

        options = [("grpc.enable_http_proxy", 0)]
        channel = (
            grpc.aio.secure_channel(endpoint.removeprefix("https://"), grpc.ssl_channel_credentials(), options=options)
            if endpoint.startswith("https://") else
            grpc.aio.insecure_channel(endpoint.removeprefix("http://"), options=options)
        )
        previous = None
        continuous = True
        async with channel:
            call = self._stub_type(channel).ReferenceTime(Empty())
            try:
                while not self._closed.is_set():
                    sample = await asyncio.wait_for(call.read(), timeout=5.0)
                    if sample is grpc.aio.EOF:
                        raise OSError("Chronos reference stream ended")
                    reading = None
                    if sample.available:
                        if sample.timestamp_ns < 0 or sample.generation == 0:
                            raise OSError("invalid Chronos reference reading")
                        if (previous is not None and sample.generation == previous[1]
                                and sample.timestamp_ns < previous[0]):
                            raise OSError("Chronos reference moved backwards within a generation")
                        if not continuous:
                            # A consumer may miss the unavailable sample between its polls.
                            self._connection += 1
                        reading = previous = sample.timestamp_ns, sample.generation, self._connection
                    continuous = sample.available
                    with self._lock:
                        self._reading = reading
                        self._received_at = time.monotonic()
            finally:
                call.cancel()
