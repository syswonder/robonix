import time
import unittest
from unittest.mock import Mock
from unittest.mock import patch
import threading
from rbnx_pick.end_effector import EndEffector
from rbnx_pick.tasks import PickTasks, OutcomeUnknown


class ToolEvidenceTests(unittest.TestCase):
    def engine(self):
        task = PickTasks.__new__(PickTasks)
        task.lock = threading.RLock()
        task.tool = Mock(kind='gripper')
        task.active_profile = {}
        task.carrying = {'handle_id':'held-object'}
        task._stage = Mock()
        task._check_cancel = Mock()
        return task

    def test_release_without_confirmation_preserves_handle(self):
        task = self.engine()
        with self.assertRaises(OutcomeUnknown):
            task._tool_action_once({'state':'RUNNING'}, 'RELEASE', holding=False, timeout=0, action={})
        self.assertIsNotNone(task.carrying)

    def test_only_three_new_samples_confirm_release(self):
        task = self.engine()
        stamp = time.time()
        task._tool_state = Mock(side_effect=[
            {'sampled_at_unix_s':stamp-1, 'moving':False},
            *[{'sampled_at_unix_s':stamp+i, 'moving':False} for i in (1,1,2,3)]])
        task.tool.settled.return_value = True
        with patch('rbnx_pick.tasks.time.sleep'):
            task._tool_action_once({'state':'RUNNING'}, 'RELEASE', holding=False, timeout=1, action={})
        self.assertIsNone(task.carrying)
        self.assertEqual(task.tool.settled.call_count, 3)

    def test_slipping_is_neither_empty_nor_held(self):
        client = Mock()
        now = time.time()
        client.topic_snapshot.return_value = dict(grasp_state=3, motion_state=2,
            stamp=dict(sec=int(now), nanosec=int(now%1*1e9)), opening_width_valid=False,
            opening_width_m=0)
        tool = EndEffector(client, {"gripper_feedback_transport": "ros2"})
        with self.assertRaisesRegex(ValueError, "GRASP_SLIPPING"):
            tool.state()

    def test_unknown_contact_is_rejected(self):
        client = Mock()
        client.topic_snapshot.return_value = dict(grasp_state=0, motion_state=2)
        with self.assertRaisesRegex(ValueError, "STALE_FEEDBACK"):
            EndEffector(client, {"gripper_feedback_transport": "ros2"}).state()

    def test_width_required_by_profile_is_checked_before_preshape(self):
        client = Mock()
        client.call.return_value = dict(opening_width_range_valid=False,
            grip_with_expected_object_width_supported=True,
            grip_without_expected_object_width_supported=True)
        tool = EndEffector(client, {})
        with patch.object(tool, "state", return_value={}):
            tool.require({"end_effector": {"kind": "gripper", "use_expected_width": True}})
        with self.assertRaisesRegex(ValueError, "width"):
            tool.validate_action({})
        client.call.assert_called_once_with("gripper", "info")

    def test_release_needs_contact_clear_even_at_open_posture(self):
        from rbnx_pick.end_effector import EndEffector
        tool = EndEffector(None, {"end_effector_kind": "hand"})
        profile = dict(end_effector=dict(release="open", postures=dict(open={"a": 0.}),
                       tolerance=.05, holding=dict(mode="contact", minimum_contacts=2, minimum_force_n=.1)))
        state = dict(moving=False, joints=[dict(name="a", value=0.)], contact_forces_n={"a": 1., "b": 1.})
        self.assertFalse(tool.settled(state, "RELEASE", {}, profile))
        state["contact_forces_n"] = {"a": 0., "b": 0.}
        self.assertTrue(tool.settled(state, "RELEASE", {}, profile))

    def test_hand_get_state_uses_only_valid_distinct_contacts(self):
        client = Mock()
        contact = dict(name="pad", force_n=1.5)
        result = dict(state=dict(joints=[dict(name="index", value=.2)]), moving=False,
                      sampled_at_unix_s=time.time(), faults=[], contact_forces_valid=True,
                      contacts=[contact])
        client.call.return_value = result
        tool = EndEffector(client, {"end_effector_kind": "hand"})
        self.assertEqual(tool.state()["contact_forces_n"], {"pad": 1.5})
        client.call.assert_called_once_with("hand", "get_state")
        result["contacts"].append(contact)
        with self.assertRaisesRegex(ValueError, "contact"):
            tool.state()
        result.update(contact_forces_valid=False, contacts=[])
        self.assertNotIn("contact_forces_n", tool.state())

    def test_hand_contact_not_inferred_from_joint_positions(self):
        client = Mock()
        client.call.return_value = dict(joints=[{"name": "index"}])
        client.call.side_effect = lambda group, method: (dict(joints=[{"name": "index"}]) if method == "info" else
            dict(state=dict(joints=[dict(name="index", value=.2)]), moving=False, faults=[],
                 contacts=[], contact_forces_valid=False, sampled_at_unix_s=time.time()))
        tool = EndEffector(client, {"end_effector_kind": "hand"})
        profile = dict(end_effector=dict(kind="hand", postures=dict(close={"index": .95}),
                                         holding=dict(mode="contact", minimum_contacts=2, minimum_force_n=.1)))
        with self.assertRaisesRegex(ValueError, "contact_forces_n"):
            tool.require(profile)
        profile["end_effector"]["holding"] = dict(mode="joint_bands", joint_bands={"index": [.1, .4]})
        self.assertTrue(tool.holding(tool.require(profile), profile))
