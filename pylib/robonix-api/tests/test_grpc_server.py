# SPDX-License-Identifier: MulanPSL-2.0
import asyncio
from contextlib import contextmanager
from threading import Event
from types import SimpleNamespace

import grpc
import pytest

from google.protobuf.wrappers_pb2 import BytesValue
from robonix_api._grpc_server import ProviderServer
from robonix_api._grpc_topic import GrpcPublisher


@contextmanager
def local_channel(handlers, *, data_limit=128, legacy_workers=1):
    def register(server):
        server.add_generic_rpc_handlers((grpc.method_handlers_generic_handler("test", handlers),))

    server = ProviderServer("127.0.0.1:0", "/test/Unary", register,
                            companion_routes={"/test/Status", "/test/Cancel"},
                            data_limit=data_limit, legacy_workers=legacy_workers)
    port = server.port
    try:
        with grpc.insecure_channel(f"127.0.0.1:{port}") as channel:
            yield channel
    finally:
        server.stop(0)


def test_provider_receive_limit(monkeypatch):
    handlers = {"Unary": grpc.unary_unary_rpc_method_handler(lambda request, context: b"ok")}
    payload = b"x" * (4 * 1024 * 1024 + 1)
    key = "ROBONIX_GRPC_MAX_RECEIVE_MESSAGE_BYTES"
    monkeypatch.delenv(key, raising=False)
    with local_channel(handlers) as channel:
        with pytest.raises(grpc.RpcError) as error:
            channel.unary_unary("/test/Unary")(payload, timeout=5)
        assert error.value.code() == grpc.StatusCode.RESOURCE_EXHAUSTED

    monkeypatch.setenv(key, str(len(payload)))
    with local_channel(handlers) as channel:
        assert channel.unary_unary("/test/Unary")(payload, timeout=5) == b"ok"


def test_invalid_receive_limit_rejects_provider_startup(monkeypatch):
    monkeypatch.setenv("ROBONIX_GRPC_MAX_RECEIVE_MESSAGE_BYTES", "0")
    with pytest.raises(ValueError, match="ROBONIX_GRPC_MAX_RECEIVE_MESSAGE_BYTES"), local_channel({}):
        pass


@pytest.mark.parametrize("asynchronous", [True, False])
@pytest.mark.parametrize("first", ["Status", "Data"])
def test_companions_share_capacity_with_data(asynchronous, first):
    entered, release = Event(), Event()

    async def async_hold(request, context):
        entered.set()
        await asyncio.to_thread(release.wait, 10)
        return request

    def sync_hold(request, context):
        entered.set()
        release.wait(10)
        return request

    hold = async_hold if asynchronous else sync_hold
    handlers = {name: grpc.unary_unary_rpc_method_handler(hold) for name in ("Data", "Status", "Cancel")}
    handlers["Unary"] = grpc.unary_unary_rpc_method_handler(lambda request, context: request)
    with local_channel(handlers, data_limit=1) as wire:
        calls = []
        try:
            for name in (first, "Status", "Cancel"):
                entered.clear()
                call = wire.unary_unary(f"/test/{name}").future(b"held", timeout=10)
                calls.append(call)
                assert entered.wait(3), call.exception(timeout=1)
            for name in ("Status", "Data"):
                with pytest.raises(grpc.RpcError) as error:
                    wire.unary_unary(f"/test/{name}")(b"full", timeout=3)
                assert error.value.code() == grpc.StatusCode.RESOURCE_EXHAUSTED
            assert wire.unary_unary("/test/Unary")(b"driver", timeout=3) == b"driver"
        finally:
            release.set()
        for call in calls:
            assert call.result(timeout=3) == b"held"


def test_sync_companions_queue_beyond_worker_pool():
    release = Event()
    started = {b"s1": Event(), b"s2": Event(), b"s3": Event()}
    admitted = {key: Event() for key in (b"cancelled", b"c1", b"c2")}
    completed = {key: Event() for key in (*started, b"c1", b"c2")}
    executed = set()

    def decode(payload):
        if payload in admitted:
            admitted[payload].set()
        return payload

    def companion(request, context):
        executed.add(request)
        assert context.add_callback(completed[request].set)
        if request in started:
            started[request].set()
            release.wait(10)
        return request

    handlers = {
        "Status": grpc.unary_unary_rpc_method_handler(companion),
        "Cancel": grpc.unary_unary_rpc_method_handler(companion, request_deserializer=decode),
        "Unary": grpc.unary_unary_rpc_method_handler(lambda request, context: request),
    }
    with local_channel(handlers, data_limit=4, legacy_workers=1) as wire:
        held = [wire.unary_unary("/test/Status").future(key, timeout=10) for key in started]
        queued = []
        try:
            for ready in started.values():
                assert ready.wait(3)
            cancelled = wire.unary_unary("/test/Cancel").future(b"cancelled", timeout=10)
            assert admitted[b"cancelled"].wait(3)
            cancelled.cancel()
            with pytest.raises(grpc.FutureCancelledError):
                cancelled.result(timeout=3)
            queued = [wire.unary_unary("/test/Cancel").future(key, timeout=10) for key in (b"c1", b"c2")]
            assert all(admitted[key].wait(3) for key in (b"c1", b"c2"))
            assert executed == set(started)
            assert wire.unary_unary("/test/Unary")(b"driver", timeout=3) == b"driver"
        finally:
            release.set()
        assert [call.result(timeout=3) for call in held] == list(started)
        assert [call.result(timeout=3) for call in queued] == [b"c1", b"c2"]
        assert executed == {*started, b"c1", b"c2"}
        assert all(done.wait(3) for done in completed.values())


def test_input_stream_limit_keeps_unary_calls_available():
    entered, release = Event(), Event()
    unary_entered, unary_release = Event(), Event()

    def receive(requests, context):
        first = next(requests)
        entered.set()
        return first + b"".join(requests)

    def messages():
        yield b"first"
        if release.wait(10):
            yield b"last"

    def unary(request, context):
        unary_entered.set()
        unary_release.wait(10)
        return request

    with local_channel({
        "Input": grpc.stream_unary_rpc_method_handler(receive),
        "Unary": grpc.unary_unary_rpc_method_handler(unary),
    }) as channel:
        try:
            send = channel.stream_unary("/test/Input")
            first = send.future(messages(), timeout=10)
            assert entered.wait(5)
            with pytest.raises(grpc.RpcError) as error:
                send(iter([b"second"]), timeout=5)
            assert error.value.code() == grpc.StatusCode.RESOURCE_EXHAUSTED
            call = channel.unary_unary("/test/Unary").future(b"ok", timeout=10)
            assert unary_entered.wait(5)
            with pytest.raises(grpc.RpcError) as error:
                send(iter([b"busy"]), timeout=5)
            assert error.value.code() == grpc.StatusCode.RESOURCE_EXHAUSTED
            unary_release.set()
            assert call.result(timeout=5) == b"ok"
            release.set()
            assert first.result(timeout=5) == b"firstlast"
            assert send(iter([b"retry"]), timeout=5) == b"retry"
        finally:
            release.set()
            unary_release.set()


def test_handler_error_releases_input_stream_slot():
    def receive(requests, context):
        message = next(requests)
        if message == b"invalid":
            context.abort_with_status(SimpleNamespace(code=grpc.StatusCode.INVALID_ARGUMENT,
                                                      details="invalid input", trailing_metadata=(("reason", "test"),)))
        return message

    with local_channel({"Input": grpc.stream_unary_rpc_method_handler(receive)}) as channel:
        send = channel.stream_unary("/test/Input")
        with pytest.raises(grpc.RpcError) as error:
            send(iter([b"invalid"]), timeout=5)
        assert error.value.code() == grpc.StatusCode.INVALID_ARGUMENT
        assert error.value.details() == "invalid input"
        assert ("reason", "test") in error.value.trailing_metadata()
        assert send(iter([b"valid"]), timeout=5) == b"valid"


def test_concurrent_input_and_output_streams_keep_driver_available():
    publisher = GrpcPublisher(8, 1024)
    publisher.message_type = BytesValue

    async def input_stream(messages, context):
        await context.send_initial_metadata(())
        return b"".join([message async for message in messages])

    decoded = Event()

    def decode(payload):
        decoded.set()
        return payload

    handlers = {
        "Data": grpc.unary_unary_rpc_method_handler(lambda request, context: request,
                                                     request_deserializer=decode),
        "Input": grpc.stream_unary_rpc_method_handler(input_stream),
        "Output": grpc.unary_stream_rpc_method_handler(
            publisher.stream, response_serializer=BytesValue.SerializeToString),
        "Unary": grpc.unary_unary_rpc_method_handler(lambda request, context: request),
        "Status": grpc.unary_unary_rpc_method_handler(lambda request, context: request),
    }
    with local_channel(handlers, data_limit=66) as wire:
        outputs = [wire.unary_stream("/test/Output", response_deserializer=BytesValue.FromString)(
            b"", timeout=20) for _ in range(33)]
        for call in outputs:
            call.initial_metadata()
        release = Event()

        def messages():
            yield b"first"
            if release.wait(20):
                yield b"last"

        inputs = []
        try:
            for _ in range(33):
                call = wire.stream_unary("/test/Input").future(messages(), timeout=20)
                inputs.append(call)
                call.initial_metadata()
            with pytest.raises(grpc.RpcError) as error:
                wire.stream_unary("/test/Input")(iter(()), timeout=3)
            assert error.value.code() == grpc.StatusCode.RESOURCE_EXHAUSTED
            assert wire.unary_unary("/test/Unary")(b"driver", timeout=3) == b"driver"
            assert wire.unary_unary("/test/Status")(b"status", timeout=3) == b"status"
            with pytest.raises(grpc.RpcError) as error:
                wire.unary_unary("/test/Data")(b"full", timeout=3)
            assert error.value.code() == grpc.StatusCode.RESOURCE_EXHAUSTED
            assert not decoded.is_set()
            for value in (b"a", b"b"):
                publisher.publish(BytesValue(value=value))
            for output in outputs:
                assert [next(output).value, next(output).value] == [b"a", b"b"]
            release.set()
            assert all(call.result(5) == b"firstlast" for call in inputs)
        finally:
            release.set()
            for call in outputs:
                call.cancel()


def test_slow_subscriber_overflow_leaves_other_subscriber_live():
    class Context:
        def __init__(self, slow):
            self.slow = slow
            self.ready = asyncio.Event()
            self.written = asyncio.Queue()

        async def send_initial_metadata(self, metadata):
            self.ready.set()

        async def write(self, message):
            await self.written.put(message.value)
            if self.slow:
                await asyncio.Event().wait()

        async def abort(self, code, details):
            assert code == grpc.StatusCode.RESOURCE_EXHAUSTED
            raise OverflowError(details)

    async def exercise():
        publisher = GrpcPublisher(1, 16)
        publisher.message_type = BytesValue
        fast, slow = Context(False), Context(True)
        live, stalled = [asyncio.create_task(publisher.stream(None, ctx)) for ctx in (fast, slow)]
        await asyncio.gather(fast.ready.wait(), slow.ready.wait())
        try:
            for value in (b"a", b"b", b"c", b"d"):
                await asyncio.to_thread(publisher.publish, BytesValue(value=value))
                assert await fast.written.get() == value
            with pytest.raises(OverflowError):
                await stalled
        finally:
            live.cancel()
            await asyncio.gather(live, stalled, return_exceptions=True)

    asyncio.run(asyncio.wait_for(exercise(), 5))


def test_cancelled_legacy_handler_can_wait_for_its_completion_callback():
    entered, released, exited = Event(), Event(), Event()

    def stream(request, context):
        assert context.add_callback(released.set)
        entered.set()
        try:
            if released.wait(10):
                return
            yield b"unexpected timeout"
        finally:
            exited.set()

    with local_channel({"Legacy": grpc.unary_stream_rpc_method_handler(stream)}) as wire:
        call = wire.unary_stream("/test/Legacy")(b"", timeout=10)
        try:
            assert entered.wait(3)
            call.cancel()
            assert exited.wait(3)
        finally:
            released.set()


def test_slow_legacy_cleanup_is_bounded():
    entered, release = Event(), Event()

    def cleanup():
        entered.set()
        release.wait(10)

    def legacy(payload, context):
        assert context.add_callback(cleanup)
        return payload

    with local_channel({"Legacy": grpc.unary_unary_rpc_method_handler(legacy)}) as wire:
        call = wire.unary_unary("/test/Legacy")
        try:
            assert call(b"first", timeout=3) == b"first"
            assert entered.wait(3)
            with pytest.raises(grpc.RpcError) as error:
                call(b"second", timeout=3)
            assert error.value.code() == grpc.StatusCode.RESOURCE_EXHAUSTED
        finally:
            release.set()


def test_blocked_data_callbacks_leave_status_and_cancel_available():
    release = Event()
    started = {b"a": Event(), b"b": Event()}
    completed = {b"a": Event(), b"b": Event()}

    def data(request, context):
        def cleanup():
            started[request].set()
            release.wait(10)

        assert context.add_callback(cleanup)
        return request

    def companion(request, context):
        assert context.add_callback(completed[request].set)
        return request

    with local_channel({
        "Data": grpc.unary_unary_rpc_method_handler(data),
        "Status": grpc.unary_unary_rpc_method_handler(companion),
        "Cancel": grpc.unary_unary_rpc_method_handler(companion),
    }, legacy_workers=2) as wire:
        try:
            for key in started:
                assert wire.unary_unary("/test/Data")(key, timeout=3) == key
                assert started[key].wait(3)
            for key in completed:
                assert wire.unary_unary("/test/Status")(key, timeout=3) == key
            for done in completed.values():
                assert done.wait(3)
                done.clear()
            assert wire.unary_unary("/test/Cancel")(b"a", timeout=3) == b"a"
            assert wire.unary_unary("/test/Status")(b"b", timeout=3) == b"b"
            assert all(done.wait(3) for done in completed.values())
        finally:
            release.set()
