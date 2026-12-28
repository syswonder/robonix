# SPDX-License-Identifier: MulanPSL-2.0
"""Generated gRPC bindings and calls owned by an execution Channel."""
from __future__ import annotations

import importlib
import os
import threading
import time

from .atlas_types import GrpcParams


def binding(params, mode, contract_id):
    from google.protobuf.message_factory import GetMessageClass

    if not isinstance(params, GrpcParams):
        raise ValueError("Missing gRPC transport parameters")
    # Some providers advertise the source contract path. Codegen puts its service in the shared proto.
    proto_file = "robonix_contracts.proto" if params.proto_file.endswith(".toml") else params.proto_file
    module = importlib.import_module(proto_file.removesuffix(".proto").replace("/", ".") + "_pb2")
    name = params.service_name
    if "." not in name and module.DESCRIPTOR.package == "robonix.contracts":
        from .lifecycle import contract_id_to_pascal
        if name != contract_id_to_pascal(contract_id):
            raise ValueError(f"gRPC service does not match contract: {name}")
        name = module.DESCRIPTOR.services_by_name[name].full_name
    service = module.DESCRIPTOR.pool.FindServiceByName(name)
    method = service.FindMethodByName(params.method.rsplit("/", 1)[-1])
    route = f"/{service.full_name}/{method.name}"
    if params.method not in (method.name, route):
        raise ValueError(f"gRPC method does not match service: {params.method}")
    expected = {
        "rpc": (False, False),
        "rpc_server_stream": (False, True), "topic_out": (False, True),
        "rpc_client_stream": (True, False), "topic_in": (True, False),
        "rpc_bidirectional_stream": (True, True),
    }
    if expected.get(mode) != (method.client_streaming, method.server_streaming):
        raise ValueError(f"gRPC method does not match contract mode: {mode}")
    # GetMessageClass is a function that returns a class that corresponds to the message type
    return GetMessageClass(method.input_type), GetMessageClass(method.output_type), method, route


def raw_response(message):
    from google.protobuf.json_format import MessageToDict
    return MessageToDict(message, preserving_proto_field_name=True,
                         always_print_fields_with_no_presence=True)


def _max_receive_message_bytes():
    raw = os.environ.get("ROBONIX_GRPC_MAX_RECEIVE_MESSAGE_BYTES")
    if raw is None:
        return None
    try:
        limit = int(raw.strip())
    except ValueError:
        limit = 0
    if not 1 <= limit <= 2**31 - 1:
        raise ValueError("ROBONIX_GRPC_MAX_RECEIVE_MESSAGE_BYTES must be an integer from 1 to 2147483647")
    return limit


def _receive_options():
    limit = _max_receive_message_bytes()
    return [] if limit is None else [("grpc.max_receive_message_length", limit)]


class _Grpc:
    """Reuse the connection while each RPC owns its request and response state."""

    def __init__(self, execution):
        self.execution = execution
        self.connection = None
        self.active_call = None

    def prepare(self, deadline):
        import grpc
        from .channel import _remaining
        execution = self.execution
        ch = execution.channel
        input_cls, output_cls, self.method, route = binding(ch.params, execution.descriptor.mode, ch.contract_id)
        execution.binding = (input_cls, output_cls)
        options = [("grpc.enable_http_proxy", 0), *_receive_options()]
        if ch.endpoint.startswith("https://"):
            self.connection = grpc.secure_channel(ch.endpoint[8:], grpc.ssl_channel_credentials(), options=options)
        else:
            self.connection = grpc.insecure_channel(ch.endpoint.removeprefix("http://"), options=options)
        grpc.channel_ready_future(self.connection).result(timeout=_remaining(deadline))
        shape = ("stream" if self.method.client_streaming else "unary") + "_" + (
            "stream" if self.method.server_streaming else "unary")
        self.invoke = getattr(self.connection, shape)(
            route, request_serializer=input_cls.SerializeToString,
            response_deserializer=output_cls.FromString,
        )

    def _message(self, value):
        """Accept a dict or the bound protobuf request type for the same RPC. And return the protobuf."""
        from google.protobuf.json_format import ParseDict
        cls = self.execution.binding[0]
        if isinstance(value, dict):
            return ParseDict(value, cls()) # Change value to protobuf
        if not isinstance(value, cls):
            raise TypeError(f"Expected {cls.__name__} or dict")
        return value

    def call(self, request, timeout):
        call = _GrpcCall(self)
        args = call.requests(iter(request)) if self.method.client_streaming else self._message(request)
        execution = self.execution
        try:
            with execution.companion_lock, execution.lock:
                if self.active_call is not None:
                    raise RuntimeError("Channel already has an active call")
                execution.start()
                self.active_call = call
                try:
                    if self.method.server_streaming:
                        call.rpc = self.invoke(args, timeout=timeout)
                        if not call.rpc.add_callback(call.finished):
                            call.finished()
                        return call.responses()
                    # A late reply to an async start still carries the run_id needed to
                    # cancel the work, so only calls without companions get a deadline.
                    detached = bool(execution.companions) and not self.method.client_streaming
                    call.rpc = self.invoke.future(args, timeout=None if detached else timeout)
                    call.rpc.add_done_callback(call.finished)
                except Exception:
                    call.retire(finished=True)
                    raise
            if not call.done.wait(timeout):
                if not execution.companions:
                    call.stop()
                raise TimeoutError("gRPC response timed out")
            if call.error is not None:
                raise call.error
            return call.result
        except Exception as exc:
            raise execution._error(f"gRPC request failed: {exc}") from exc

    def finish(self, timeout):
        deadline = time.monotonic() + timeout
        with self.execution.lock:
            call = self.active_call
        if call is not None:
            call.stop()
            call.finish(deadline)

    def close(self):
        if self.connection is not None:
            self.connection.close()


class _GrpcCall:
    """Track one native RPC and any request producer that can outlive it."""

    def __init__(self, protocol):
        self.protocol = protocol
        self.rpc = None
        self.done = threading.Event()
        self.stop_requests = threading.Event()
        self.error = None
        self.result = None
        self.source_lock = threading.Lock()
        self.source_active = False

    def retire(self, *, finished=False):
        execution = self.protocol.execution
        with execution.lock, self.source_lock:
            if finished:
                self.stop_requests.set()
                self.done.set()
            if self.done.is_set() and not self.source_active and self.protocol.active_call is self:
                if not execution.companions:
                    execution.terminal = True
                self.protocol.active_call = None

    def requests(self, source):
        while True:
            with self.source_lock:
                if self.stop_requests.is_set():
                    return
                self.source_active = True
            try:
                value = next(source)
            except StopIteration:
                return
            except Exception as exc:
                self.error = exc
                raise
            finally:
                with self.source_lock:
                    self.source_active = False
                self.retire()
            if self.stop_requests.is_set():
                return
            try:
                yield self.protocol._message(value)
            except Exception as exc:
                self.error = exc
                raise

    def finished(self, future=None):
        try:
            if not self.protocol.method.server_streaming:
                self.result = future.result()
                self.protocol.execution.complete(self.result, raw_response(self.result))
        except Exception as exc:
            self.error = self.error or exc
        finally:
            self.retire(finished=True)

    def responses(self):
        try:
            yield from self.rpc
        except Exception as exc:
            raise self.protocol.execution._error(f"gRPC stream failed: {self.error or exc}") from exc
        finally:
            if not self.done.is_set():
                self.rpc.cancel()
                # An iterator can see the final status before the done callback runs.
                self.retire(finished=True)

    def stop(self):
        with self.source_lock:
            self.stop_requests.set()
            blocked = self.source_active
        if not blocked:
            self.rpc.cancel()

    def finish(self, deadline):
        self.done.wait(max(0, deadline - time.monotonic()))
        with self.source_lock:
            if self.source_active:
                raise self.protocol.execution._error(
                    "Request iterator is still blocked; stop its producer before closing",
                )
        if not self.done.is_set():
            raise self.protocol.execution._error("Execution termination is unconfirmed")
