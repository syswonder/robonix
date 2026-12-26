import threading
import time
import unittest
from concurrent import futures
from types import SimpleNamespace
from unittest.mock import patch

import grpc
from google.protobuf.wrappers_pb2 import StringValue

from robonix_api.atlas_types import GrpcParams
from robonix_api.channel_grpc import _Grpc, binding


class DescriptorPool:
    def FindServiceByName(self, name):
        if name not in {"robonix.contracts.RobonixPrimitiveChassisMove"}:
            raise KeyError(name)
        method = SimpleNamespace(
            name="ExecuteMoveCommand", client_streaming=False, server_streaming=False,
            input_type=object(), output_type=object(),
        )
        return SimpleNamespace(full_name=name, FindMethodByName=lambda candidate:
                               method if candidate == method.name else None)


class TestGrpcBinding(unittest.TestCase):
    def test_fully_qualified_service_name_is_bound(self):
        module = SimpleNamespace(DESCRIPTOR=SimpleNamespace(
            package="robonix.contracts", pool=DescriptorPool()))
        params = GrpcParams(service_name="robonix.contracts.RobonixPrimitiveChassisMove",
                            method="ExecuteMoveCommand",
                            proto_file="robonix_contracts.proto")
        with patch("google.protobuf.message_factory.GetMessageClass", side_effect=lambda value: value, create=True), \
             patch("robonix_api.channel_grpc.importlib.import_module", return_value=module):
            _, _, _, route = binding(params, "rpc", "robonix/primitive/chassis/move")
        self.assertEqual(route, "/robonix.contracts.RobonixPrimitiveChassisMove/ExecuteMoveCommand")


class TestUnaryTimeout(unittest.TestCase):
    """A local timeout must reach the provider unless a late reply is still needed."""

    def setUp(self):
        self.time_remaining = None
        self.server_released = threading.Event()
        self.cancelled = threading.Event()
        self.entered = threading.Event()

        def handler(_request, context):
            self.time_remaining = context.time_remaining()
            self.entered.set()
            while context.is_active() and not self.server_released.wait(0.01):
                pass
            if not context.is_active():
                self.cancelled.set()
            return StringValue(value="done")

        server = grpc.server(futures.ThreadPoolExecutor(max_workers=2))
        server.add_generic_rpc_handlers((grpc.method_handlers_generic_handler("demo.Slow", {
            "Run": grpc.unary_unary_rpc_method_handler(
                handler, request_deserializer=StringValue.FromString,
                response_serializer=StringValue.SerializeToString),
        }),))
        port = server.add_insecure_port("127.0.0.1:0")
        server.start()
        self.addCleanup(lambda: server.stop(grace=1).wait())
        self.addCleanup(self.server_released.set)
        self.connection = grpc.insecure_channel(f"127.0.0.1:{port}")
        self.addCleanup(self.connection.close)

    def protocol(self, companions):
        self.completed = []
        protocol = _Grpc(SimpleNamespace(
            lock=threading.RLock(), companion_lock=threading.RLock(), companions=companions,
            binding=(StringValue, StringValue), start=lambda: None,
            complete=lambda result, _raw: self.completed.append(result.value), _error=RuntimeError,
        ))
        protocol.connection = self.connection
        protocol.method = SimpleNamespace(client_streaming=False, server_streaming=False)
        protocol.invoke = self.connection.unary_unary(
            "/demo.Slow/Run", request_serializer=StringValue.SerializeToString,
            response_deserializer=StringValue.FromString)
        return protocol

    def wait_until_idle(self, protocol):
        deadline = time.monotonic() + 5
        while protocol.active_call is not None and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertIsNone(protocol.active_call)

    def test_timeout_reaches_provider_and_frees_the_channel(self):
        protocol = self.protocol(companions={})
        with self.assertRaises(RuntimeError):
            protocol.call(StringValue(value="hi"), timeout=0.5)
        self.assertTrue(self.entered.wait(5))
        self.assertLessEqual(self.time_remaining, 0.55)
        self.assertTrue(self.cancelled.wait(5))
        self.wait_until_idle(protocol)
        self.server_released.set()
        self.assertEqual(protocol.call(StringValue(value="hi"), timeout=5).value, "done")

    def test_async_start_keeps_waiting_for_its_run_id(self):
        protocol = self.protocol(companions={"status": "s", "cancel": "c"})
        with self.assertRaisesRegex(RuntimeError, "timed out"):
            protocol.call(StringValue(value="hi"), timeout=0.2)
        self.assertTrue(self.entered.wait(5))
        self.assertFalse(self.cancelled.is_set())
        self.server_released.set()
        self.wait_until_idle(protocol)
        self.assertEqual(self.completed, ["done"])
        self.assertFalse(self.cancelled.is_set())


if __name__ == "__main__":
    unittest.main()
