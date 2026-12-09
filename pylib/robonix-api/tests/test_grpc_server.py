# SPDX-License-Identifier: MulanPSL-2.0
from contextlib import contextmanager
from threading import Event

import grpc
import pytest

from robonix_api._grpc_server import create_provider_server


@contextmanager
def local_channel(handlers):
    server = create_provider_server(stream_workers=1)
    server.add_generic_rpc_handlers((grpc.method_handlers_generic_handler("test", handlers),))
    port = server.add_insecure_port("127.0.0.1:0")
    server.start()
    try:
        with grpc.insecure_channel(f"127.0.0.1:{port}") as channel:
            yield channel
    finally:
        server.stop(0).wait(5)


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
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, "invalid input")
        return message

    with local_channel({"Input": grpc.stream_unary_rpc_method_handler(receive)}) as channel:
        send = channel.stream_unary("/test/Input")
        with pytest.raises(grpc.RpcError) as error:
            send(iter([b"invalid"]), timeout=5)
        assert error.value.code() == grpc.StatusCode.INVALID_ARGUMENT
        assert send(iter([b"valid"]), timeout=5) == b"valid"
