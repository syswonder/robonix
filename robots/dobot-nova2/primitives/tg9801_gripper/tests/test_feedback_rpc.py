"""Local gRPC server and generated gripper messages; no serial device."""
import sys
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import Mock, patch

import grpc
from google.protobuf.empty_pb2 import Empty

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from deployment_packages import source_root

build = Path(__file__).resolve().parents[1] / "rbnx-build/codegen"
sys.path[:0] = [str(build / "proto_gen"), str(build / "robonix_mcp_types")]

sys.path.insert(0, str(source_root(build.parents[3]) / "skills/pick"))
import gripper_pb2
import robonix_contracts_pb2_grpc as api
from robonix_api.lifecycle import bind_user_handler, resolve_servicer
from tg9801 import driver
from rbnx_pick.wire import AtlasClient


class GripperFeedbackTest(unittest.TestCase):
    def test_measured_feedback(self):
        server = grpc.server(ThreadPoolExecutor(max_workers=2))
        for name, callback in (("get_state", driver.measured_state), ("state", driver.state_stream)):
            cls, method, add, _ = resolve_servicer("robonix/primitive/gripper/"+name, api)
            add(bind_user_handler(cls, method, callback)(), server)
        port = server.add_insecure_port("127.0.0.1:0")
        hardware = Mock()
        hardware.pick_state.return_value = dict(faults=[], moving=False, holding=True,
                                                sampled_at_unix_s=1234.25)
        server.start()
        self.addCleanup(lambda: server.stop(0).wait())
        with patch.object(driver, "controller", hardware), grpc.insecure_channel(f"127.0.0.1:{port}") as channel:
            stub = api.RobonixPrimitiveGripperGetStateStub(channel)
            result = stub.GetGripperState(gripper_pb2.GetGripperState_Request(), timeout=2)
            self.assertTrue(result.ok)
            self.assertEqual(result.state.grasp_state, 2)
            self.assertFalse(result.state.opening_width_valid)
            self.assertEqual(result.state.stamp.nanosec, 250_000_000)
            frames = api.RobonixPrimitiveGripperStateStub(channel).State(Empty(), timeout=2)
            self.assertEqual(next(frames), result.state)
            frames.cancel()

            with patch("rbnx_pick.wire.ATLAS") as atlas:
                edge = atlas.connect_capability.return_value
                edge.endpoint = f"127.0.0.1:{port}"
                measured = AtlasClient(Mock(id="pick"), {"gripper": "tool"}).gripper_state()
                self.assertEqual(measured["state"]["grasp_state"], result.state.grasp_state)
                edge.close.assert_called_once()
