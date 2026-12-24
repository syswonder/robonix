import time
import threading
from rbnx_arm_manipulation.protocol import invoke
import unittest
from unittest.mock import Mock, patch
from rbnx_arm_manipulation.arm_protocol import ArmProtocol


class ProtocolTests(unittest.TestCase):
    def metadata(self):
        return dict(instance_id='instance', joint_names=['a','b'], operations=['move_joints'],
                    path_types=[], base_frame_id='base', controlled_frame_id='flange')

    def test_reserved_motion_replay_returns_same_outcome(self):
        component = Mock(lock=threading.RLock(), requests={}, journal=None)
        component.move_to_pose.return_value = dict(operation_id="task", state="RUNNING")
        req = dict(request_id="key", deadline_unix_s=time.time()+10)
        response = invoke(component, "move_to_pose", req)
        self.assertEqual(response["outcome"], "PENDING_RESULT")
        self.assertEqual(invoke(component, "move_to_pose", req), response)
        component.move_to_pose.assert_called_once()
        with self.assertRaisesRegex(ValueError, "REQUEST_CONFLICT"):
            invoke(component, "move_to_pose", dict(req, speed_scale=.1))

    def test_deadline_after_reservation_blocks_dispatch(self):
        component = Mock(lock=threading.RLock(), requests={}, journal=None)
        with patch("rbnx_arm_manipulation.protocol.time.time", side_effect=[1., 3.]):
            with self.assertRaisesRegex(ValueError, "deadline elapsed"):
                invoke(component, "move_to_pose", dict(request_id="test", deadline_unix_s=2.))
        component.move_to_pose.assert_not_called()

    def test_missing_ack_is_queried_without_resubmission(self):
        rpc = Mock(side_effect=[self.metadata(), ConnectionError('lost reply'),
            dict(known=True, request_id='sent', run_id='original', state='RUNNING', outcome='PENDING_RESULT')])
        client = ArmProtocol(rpc)
        with patch("rbnx_arm_manipulation.arm_protocol.uuid4", return_value=Mock(hex="sent")):
            result = client.exchange('native_move_joints', dict(joints_rad=[.1,.2], speed_scale=.1))
        self.assertEqual(result['run_id'], 'original')
        self.assertEqual([c.args[0] for c in rpc.call_args_list], ['info','move_joints','move_joints/status'])
        self.assertEqual(rpc.call_args_list[1].args[1]['request_id'],rpc.call_args_list[2].args[1]['request_id'])

    def test_unknown_ack_does_not_replay(self):
        rpc = Mock(side_effect=[self.metadata(), ConnectionError('lost reply'), dict(known=False)])
        with self.assertRaisesRegex(RuntimeError, 'OUTCOME_UNKNOWN'):
            ArmProtocol(rpc).exchange('native_move_joints', dict(joints_rad=[.1,.2],speed_scale=.1))
        self.assertEqual(rpc.call_count, 3)

    def test_joint_feedback_reordered_and_stale_feedback_rejected(self):
        raw = dict(instance_id='instance', sampled_at_unix_s=time.time(), joint_names=['b','a'],
                   positions_rad=[.2,.1], motion_state='IDLE', faults=[], fault_state='CLEAR',
                   control_source='EXTERNAL', drive_state='ENABLED', pose_valid=False)
        rpc = Mock(side_effect=[self.metadata(), raw])
        measured = ArmProtocol(rpc).call('state_snapshot')
        self.assertEqual(measured['joints_rad'], [.1,.2])
        self.assertNotIn('pose', measured)
        raw['sampled_at_unix_s'] = time.time()-10
        with self.assertRaisesRegex(ValueError, 'STALE_STATE'):
            ArmProtocol(Mock(side_effect=[self.metadata(),raw])).call('state_snapshot')

    def test_timed_trajectory_uses_its_own_status_family(self):
        info = dict(self.metadata(), operations=["execute_trajectory"])
        rpc = Mock(side_effect=[info, dict(run_id="run", accepted=True),
                                dict(known=True, state="SUCCEEDED", outcome="CONFIRMED")])
        client = ArmProtocol(rpc)
        def point(n):
            return dict(positions=[.1, .2], time_from_start=dict(sec=n, nanosec=0))
        trajectory = dict(joint_names=["a", "b"], points=[point(0), point(0)])
        payload = dict(trajectory=trajectory, speed_scale=.2)
        with self.assertRaisesRegex(ValueError, "INVALID_TRAJECTORY"):
            client.exchange("execute_trajectory", payload)
        trajectory["points"][1] = point(1)
        client.exchange("execute_trajectory", payload)
        self.assertEqual(rpc.call_args.args[1]["speed_scale"], 1.0)
        self.assertEqual(client.exchange("trajectory_status", {"operation_id": "run"})["state"], "OUTCOME_UNKNOWN")
        self.assertEqual(rpc.call_args.args[0], "execute_trajectory/status")
