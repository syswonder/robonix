"""Exercise typed requests against the TCP fake, never the configured real arm."""
import tempfile
import time
import unittest
from unittest.mock import patch
from pathlib import Path

from fake_robot import FakeRobot
from nova2_arm.controller import Controller
from nova2_arm.standard import StandardArm


class StandardTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.robot = FakeRobot()
        self.controller = Controller({**self.robot.config, "pick_trial": True})
        self.controller.start()
        self.controller.config["request_journal_path"] = str(Path(self.temp.name)/"requests.json")
        self.arm = StandardArm(self.controller)

    def tearDown(self):
        self.controller.close()
        self.robot.close()
        self.temp.cleanup()

    def request(self):
        return dict(request_id="test-request", deadline_unix_s=time.time()+10,
                    joint_names=self.arm.names[::-1], positions_rad=[0.7,0,0.7,0,-0.3,0.1], speed_scale=.05)

    def test_capability_revision_tracks_settings_without_changing_instance(self):
        initial = self.arm.info({})
        self.assertEqual(initial, self.arm.info({}))
        self.controller.config["max_velocity_percent"] -= 1
        changed = self.arm.info({})
        self.assertEqual(initial["instance_id"], changed["instance_id"])
        self.assertNotEqual(initial["configuration_revision"], changed["configuration_revision"])
        request = dict(self.request(), expected_configuration_revision=initial["configuration_revision"])
        with self.assertRaisesRegex(ValueError, "CONFIG_CHANGED"):
            self.arm.submit("move_joints", request)
        self.assertFalse(any(c.startswith("JointMovJ(") for c in self.robot.commands))

    def test_named_reordered_joints_idempotency_and_lookup(self):
        self.arm.enable({"enabled": True})
        request = self.request()
        first = self.arm.submit("move_joints", request)
        second = self.arm.submit("move_joints", request)
        self.assertEqual(first["run_id"], second["run_id"])
        result = self.controller.motion_status(first["run_id"], 3)
        self.assertEqual(result["state"], "SUCCEEDED", result)
        self.assertEqual(sum(x.startswith("JointMovJ(") for x in self.robot.commands), 1)
        self.assertTrue(self.arm.status({"request_id": request["request_id"], "run_id": ""})["known"])
        with self.assertRaisesRegex(ValueError, "REQUEST_CONFLICT"):
            self.arm.submit("move_joints", {**request, "speed_scale": .06})
        restarted = StandardArm(self.controller)
        self.assertEqual(restarted.submit("move_joints", request)["outcome"], "CONFIRMED")
        self.assertEqual(sum(x.startswith("JointMovJ(") for x in self.robot.commands), 1)

    def test_cross_family_cancel_and_unknown_ids_cannot_stop_motion(self):
        self.arm.enable({"enabled": True})
        run = self.arm.submit("move_joints", self.request())
        with patch.object(self.controller, "stop") as stop:
            for request in ({"family": "move_pose", "run_id": run["run_id"]},
                            {"family": "move_joints", "request_id": "other"}):
                self.assertFalse(self.arm.status(request)["known"])
                self.assertFalse(self.arm.cancel(request)["accepted"])
            with self.assertRaisesRegex(ValueError, "exactly one"):
                self.arm.cancel({"request_id": "test-request", "run_id": run["run_id"]})
            stop.assert_not_called()

    def test_restart_before_confirmation_does_not_replay(self):
        self.arm.enable({"enabled": True})
        request = self.request()
        self.arm.submit("move_joints", request)
        restarted = StandardArm(self.controller)
        self.assertEqual(restarted.submit("move_joints", request)["outcome"], "INDETERMINATE")
        self.assertEqual(sum(x.startswith("JointMovJ(") for x in self.robot.commands), 1)

    def test_missing_pose_does_not_destroy_joint_telemetry(self):
        raw = self.controller.state()
        raw.pop("pose_mm_deg", None)
        raw.pop("quaternion_xyzw", None)
        with patch.object(self.controller, "state", return_value=raw):
            result = self.arm.get_state({})
        self.assertFalse(result["pose_valid"])
        self.assertEqual(len(result["positions_rad"]), 6)

    def test_bad_joint_names_and_expired_request_do_not_move(self):
        request = self.request()
        with self.assertRaisesRegex(ValueError, "JOINT_SET_MISMATCH"):
            self.arm.submit("move_joints", {**request, "joint_names": ["a"]*6})
        with self.assertRaisesRegex(ValueError, "deadline"):
            self.arm.submit("move_joints", {**request, "deadline_unix_s": time.time()-1})
        with self.assertRaisesRegex(ValueError, "deadline"):
            self.arm.submit("move_joints", {**request, "deadline_unix_s": time.time()+301})
        self.assertFalse(any(x.startswith("JointMovJ(") for x in self.robot.commands))

    def test_enable_twice_dispatches_once(self):
        self.arm.enable({"enabled": True})
        self.arm.enable({"enabled": True})
        self.assertEqual(self.robot.commands.count("EnableRobot()"), 1)
