# SPDX-License-Identifier: MulanPSL-2.0
import asyncio
import threading
from collections import deque

import grpc


class _Subscription:
    def __init__(self):
        self.pending = deque()
        self.size = 0
        self.ready = asyncio.Event()
        self.overflow = False


class GrpcPublisher:
    """Publish protobuf messages to the current subscribers of a gRPC topic_out."""

    def __init__(self, max_messages, max_bytes):
        if any(type(limit) is not int or limit < 1 for limit in (max_messages, max_bytes)):
            raise ValueError("gRPC publisher queue limits must be positive integers")
        self._max_messages = max_messages
        self._max_bytes = max_bytes
        self._lock = threading.Lock()
        self._subscribers = {}
        self.message_type = None

    def publish(self, message):
        """Snapshot a message once, including when called by a ROS or hardware thread."""
        if self.message_type is None:
            raise RuntimeError("bootstrap the provider before publishing")
        if not isinstance(message, self.message_type):
            raise TypeError(f"expected {self.message_type.DESCRIPTOR.full_name}")
        with self._lock:
            if not self._subscribers:
                return
        size = message.ByteSize()
        snapshot = None
        if size <= self._max_bytes:
            snapshot = self.message_type()
            snapshot.CopyFrom(message)
        with self._lock:
            for sub, (loop, pump) in self._subscribers.items():
                if sub.overflow:
                    continue
                if len(sub.pending) >= self._max_messages or sub.size + size > self._max_bytes:
                    sub.overflow = True
                    sub.pending.clear()
                    loop.call_soon_threadsafe(pump.cancel)
                    continue
                if not sub.pending:
                    loop.call_soon_threadsafe(sub.ready.set)
                sub.pending.append((snapshot, size))
                sub.size += size

    async def stream(self, request, context):
        sub = _Subscription()

        async def send():
            await context.send_initial_metadata(())
            while True:
                await sub.ready.wait()
                with self._lock:
                    if not sub.pending:
                        sub.ready.clear()
                        continue
                    message, size = sub.pending.popleft()
                    sub.size -= size
                    if not sub.pending:
                        sub.ready.clear()
                await context.write(message)

        loop = asyncio.get_running_loop()
        pump = loop.create_task(send())
        with self._lock:
            self._subscribers[sub] = (loop, pump)
        try:
            await pump
        except asyncio.CancelledError:
            if sub.overflow:
                await context.abort(grpc.StatusCode.RESOURCE_EXHAUSTED, "gRPC subscriber queue is full")
            raise
        finally:
            with self._lock:
                del self._subscribers[sub]
