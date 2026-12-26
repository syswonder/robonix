"""Real gRPC and TCP fake-controller integration, without Atlas or hardware."""
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import grpc
from fake_robot import FakeRobot
from nova2_arm.controller import Controller
from nova2_arm.standard import register

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from deployment_packages import source_root

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG/'rbnx-build/codegen/proto_gen'),
               str(source_root(PKG.parents[1]) / "services/arm_manipulation")]

from robonix_api.lifecycle import bind_user_handler, resolve_servicer
from rbnx_arm_manipulation.grpc_arm import arm_rpc
from rbnx_arm_manipulation.arm_protocol import ArmProtocol
import robonix_contracts_pb2_grpc as contracts


class Provider:
    def __init__(self):
        self.id = 'test_consumer'
        self.handlers = {}

    def grpc(self, contract):
        def decorate(handler):
            self.handlers[contract] = handler
            return handler
        return decorate

    def connect_capability(self, *args, **kwargs):
        return SimpleNamespace(endpoint=self.endpoint, close=lambda: None)


class GrpcContractTests(unittest.TestCase):
    def test_typed_state_enable_motion_and_arrival(self):
        robot = FakeRobot()
        controller = Controller({**robot.config, 'pick_trial': True})
        temporary = tempfile.TemporaryDirectory()
        controller.config['request_journal_path'] = str(Path(temporary.name)/'journal.json')
        provider = Provider()
        server = grpc.server(ThreadPoolExecutor(max_workers=4))
        try:
            controller.start()
            register(provider, lambda: controller)
            for contract, handler in provider.handlers.items():
                cls, method, add, _ = resolve_servicer(contract, contracts)
                add(bind_user_handler(cls, method, handler)(), server)
            port = server.add_insecure_port('127.0.0.1:0')
            provider.endpoint = f'127.0.0.1:{port}'
            server.start()
            from google.protobuf.empty_pb2 import Empty
            with grpc.insecure_channel(provider.endpoint) as channel:
                for stub, method in (("State", "State"), ("JointStates", "JointStates"),
                                     ("EndPoseStamped", "EndPoseStamped")):
                    client = getattr(contracts, "RobonixPrimitiveArm" + stub + "Stub")(channel)
                    iterator = getattr(client, method)(Empty(), timeout=3)
                    self.assertTrue(next(iterator).ByteSize())
                    iterator.cancel()
            with patch('rbnx_arm_manipulation.grpc_arm.ATLAS.find_unique_capability', return_value=object()), \
                 patch('rbnx_arm_manipulation.grpc_arm.ATLAS.connect_capability', side_effect=provider.connect_capability):
                client = ArmProtocol(lambda method, args: arm_rpc(provider, 'test_arm', method, args))
                self.assertTrue(client.call('arm_capabilities')['native_linear_move'])
                self.assertFalse(client.call('state_snapshot')['enabled'])
                self.assertTrue(client.call('ensure_enabled')['enabled'])
                solution = client.exchange('check_pose', {'pose': {
                    'frame_id': 'base', 'position_m': [.32, .05, .25], 'quaternion_xyzw': [0, 0, 0, 1]}})
                self.assertEqual(len(solution['joints_rad']), 6)
                response = client.exchange('native_move_joints', {'joints_rad': [.1,-.3,.7,0,.7,0], 'speed_scale': .05})
                self.assertEqual(controller.motion_status(response['run_id'], 3)['state'], 'SUCCEEDED')
                result = client.exchange('native_motion_status', {'operation_id': response['run_id']})
                self.assertEqual(result['state'], 'SUCCEEDED')
                self.assertTrue(client.call('stop_motion')['stopped'])
        finally:
            server.stop(0).wait()
            controller.close()
            robot.close()
            temporary.cleanup()
