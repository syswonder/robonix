import unittest
from types import SimpleNamespace
from unittest.mock import patch

from robonix_api.atlas_types import GrpcParams
from robonix_api.channel_grpc import binding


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

if __name__ == "__main__":
    unittest.main()
