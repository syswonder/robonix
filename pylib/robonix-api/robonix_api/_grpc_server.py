# SPDX-License-Identifier: MulanPSL-2.0
"""Async gRPC transport for Python providers."""
import asyncio
import inspect
import logging
import threading
from concurrent.futures import ThreadPoolExecutor
from contextlib import aclosing
from functools import partial

import grpc
from anyio.from_thread import BlockingPortal, start_blocking_portal

from .channel_grpc import _receive_options

log = logging.getLogger(__name__)
_COMPANION_SLOTS = 2


class _SyncContext:
    """Let synchronous handlers call the aio context on its event-loop thread."""

    def __init__(self, context, portal, callback_pool, completion_slots):
        self.context = context
        self.portal = portal
        self._loop = asyncio.get_running_loop()
        self._callback_pool = callback_pool
        self._completion_slots = completion_slots
        self._lock = threading.Lock()
        self._callbacks = []
        self.active = threading.Event()
        self.active.set()
        self.task = asyncio.current_task()
        context.add_done_callback(self._finish)

    def is_active(self):
        return self.active.is_set()

    def add_callback(self, callback):
        with self._lock:
            if self._callbacks is None:
                return False
            self._callbacks.append(callback)
            return True

    def _finish(self, context):
        self.active.clear()
        with self._lock:
            callbacks, self._callbacks = self._callbacks, None
        if callbacks is None:
            return
        if not callbacks:
            self._completion_slots.release()
            return

        def finish():
            try:
                for callback in callbacks:
                    try:
                        callback()
                    except Exception:
                        log.exception("gRPC completion callback failed")
            finally:
                try:
                    self._loop.call_soon_threadsafe(self._completion_slots.release)
                except RuntimeError:
                    pass

        self._callback_pool.submit(finish)

    def release_if_empty(self):
        """Return unused completion capacity once, even if aio finishes later."""
        with self._lock:
            if self._callbacks is None or self._callbacks:
                return
            self._callbacks = None
        self._completion_slots.release()

    def cancel(self):
        self.portal.call(self.task.cancel)

    def __getattr__(self, name):
        method = getattr(self.context, name)
        return lambda *args, **kwargs: self.portal.call(partial(method, *args, **kwargs))


class _SyncWorkers:
    def __init__(self, size, name, *, wait=False):
        self.pool = ThreadPoolExecutor(size, thread_name_prefix=name)
        self.slots = asyncio.Semaphore(size)
        self.completion_slots = asyncio.Semaphore(size)
        self.wait = wait

    async def run(self, fn, *args, context=None):
        if context is not None and not self.wait and self.slots.locked():
            await context.abort(grpc.StatusCode.RESOURCE_EXHAUSTED, "All synchronous gRPC workers are busy")
        await self.slots.acquire()
        work = asyncio.get_running_loop().run_in_executor(self.pool, fn, *args)

        def finished(result):
            self.slots.release()
            result.exception()  # Observe failures even when the caller has disconnected.

        work.add_done_callback(finished)
        return await asyncio.shield(work)

    async def rpc(self, fn, request, context, handler, callback_pool):
        async with BlockingPortal() as portal:
            if not self.wait and self.completion_slots.locked():
                await context.abort(grpc.StatusCode.RESOURCE_EXHAUSTED, "All synchronous RPC slots are busy")
            await self.completion_slots.acquire()
            sync = _SyncContext(context, portal, callback_pool, self.completion_slots)

            def invoke():
                argument = iter(sync.read, grpc.aio.EOF) if handler.request_streaming else request
                result = fn(argument, sync)
                if handler.response_streaming:
                    try:
                        for message in result:
                            sync.write(message)
                    finally:
                        close = getattr(result, "close", None)
                        if close:
                            close()
                else:
                    return result

            try:
                return await self.run(invoke, context=context)
            finally:
                sync.active.clear()
                sync.release_if_empty()
                await portal.stop(cancel_remaining=True)


class _Admission(grpc.aio.ServerInterceptor):
    def __init__(self, driver_route, companion_routes, data_limit, legacy_workers):
        companion_workers = min(data_limit, legacy_workers) + _COMPANION_SLOTS
        self.driver_route = driver_route
        self.companion_routes = companion_routes
        self.driver = asyncio.Semaphore(1)
        self.shared = asyncio.Semaphore(data_limit + _COMPANION_SLOTS)
        self.companion_workers = _SyncWorkers(companion_workers, "grpc-companion", wait=True)
        self.data = asyncio.Semaphore(data_limit)
        self.legacy = _SyncWorkers(legacy_workers, "grpc-legacy")
        self.control = _SyncWorkers(1, "grpc-driver")
        # A legacy handler may wait for its cancellation callback to release a device.
        self.legacy_completions = ThreadPoolExecutor(2, thread_name_prefix="grpc-completion")
        # A blocked data callback must not hold up Status or Cancel slot release.
        self.companion_completions = ThreadPoolExecutor(
            companion_workers, thread_name_prefix="grpc-companion-completion")

    async def intercept_service(self, continuation, details):
        handler = await continuation(details)
        if handler is None:
            return None
        kind = ("stream" if handler.request_streaming else "unary") + "_" + (
            "stream" if handler.response_streaming else "unary")
        fn = getattr(handler, kind)
        is_async_gen = inspect.isasyncgenfunction(fn)
        is_coroutine = inspect.iscoroutinefunction(fn)
        if details.method == self.driver_route:
            limits = (self.driver,)
        elif details.method in self.companion_routes:
            limits = (self.shared,)
            workers, completions = self.companion_workers, self.companion_completions
        else:
            limits = (self.shared, self.data)
            workers, completions = self.legacy, self.legacy_completions
        if any(limit.locked() for limit in limits):
            async def reject(requests, context):
                await context.abort(grpc.StatusCode.RESOURCE_EXHAUSTED, "Provider RPC capacity exhausted")

            # A streaming request handler can reject at headers, before reading a unary body.
            return grpc.stream_stream_rpc_method_handler(reject)
        # The RPC can end before dispatch, including during unary deserialization.
        for limit in limits:
            await limit.acquire()
            asyncio.current_task().add_done_callback(lambda _, held=limit: held.release())

        async def dispatch(request, context):
            if details.method == self.driver_route:
                return await self.control.rpc(fn, request, context, handler, self.control.pool)
            if is_async_gen:
                async with aclosing(fn(request, context)) as responses:
                    async for message in responses:
                        await context.write(message)
            elif is_coroutine:
                return await fn(request, context)
            else:
                return await workers.rpc(fn, request, context, handler, completions)

        return handler._replace(**{kind: dispatch})


class ProviderServer:
    """Own the aio server and its event loop for the synchronous provider API."""

    def __init__(self, address, driver_route, register, *, companion_routes=(), data_limit=128, legacy_workers=8):
        options = _receive_options()
        self._portal_cm = start_blocking_portal()
        self._portal = self._portal_cm.__enter__()
        self._lock = threading.Lock()
        self._closed = False
        self._admission = _Admission(driver_route, companion_routes, data_limit, legacy_workers)
        self.callbacks = _SyncWorkers(8, "grpc-topic")

        self._server = None

        async def start():
            threading.current_thread().name = "robonix-grpc"
            self._server = grpc.aio.server(interceptors=(self._admission,), options=options)
            register(self._server)
            port = self._server.add_insecure_port(address)
            if not port:
                raise RuntimeError(f"cannot bind gRPC provider to {address}")
            await self._server.start()
            return port

        try:
            self.port = self._portal.call(start)
        except BaseException:
            self.stop(0)
            raise

    def stop(self, grace):
        with self._lock:
            if self._closed:
                return
            self._closed = True
        try:
            if self._server is not None:
                self._portal.call(self._server.stop, grace)
        finally:
            self._portal_cm.__exit__(None, None, None)
            for workers in (self.callbacks, self._admission.legacy, self._admission.companion_workers, self._admission.control):
                workers.pool.shutdown(wait=False)
            self._admission.legacy_completions.shutdown(wait=False)
            self._admission.companion_completions.shutdown(wait=False)
