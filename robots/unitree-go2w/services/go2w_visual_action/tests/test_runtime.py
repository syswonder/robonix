# SPDX-License-Identifier: MulanPSL-2.0
"""Exercise the decision loop with no camera, chassis or model server."""

import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

from go2w_visual_action.runtime import Runtime


def sample(reason="clear", age=0.0):
    return {
        "reason": reason,
        "forward_allowed": reason == "clear",
        "camera_source_stamp_ns": time.time_ns(),
        "prohibition_probability": float(reason == "prohibition_or_uncertain"),
        "lidar": {"source_stamp": time.time() - age, "reason": reason,
                  "clear": reason != "lidar_blocked"},
    }


class RuntimeTest(unittest.TestCase):
    def setUp(self):
        self.robot = Mock()
        self.runtime = Runtime(SimpleNamespace(
            evaluation_interval_s=0, motion_enabled=True, max_sensor_age_s=0.5,
            decision_age_limit_s=1.5,
        ), self.robot)

    def observe(self, *decisions):
        run_id = str(uuid4())
        record = {"run_id": run_id, "result": None}
        self.runtime.records[run_id] = record
        self.robot.evaluate.side_effect = decisions
        stop = threading.Event()
        remaining = iter(range(len(decisions)))

        def next_cycle(_):
            if next(remaining) == len(decisions) - 1:
                stop.set()

        with patch("go2w_visual_action.runtime.publish_status"), patch.object(stop, "wait", next_cycle):
            self.runtime._run(record, stop)
        self.assertEqual(record["state"], "CANCELLED", record)
        self.assertEqual(self.robot.evaluate.call_count, len(decisions))

    def test_obstacle_during_sign_hold_persists(self):
        self.observe(sample("prohibition_or_uncertain"), sample("lidar_blocked"),
                     sample(), sample(), sample())
        self.robot.execute_forward.assert_not_called()

    def test_stale_scan_requires_fresh_clearance(self):
        self.robot.check_lidar.return_value = sample(age=1.2)["lidar"]
        self.observe(sample(age=1.2))
        self.robot.execute_forward.assert_not_called()

    def test_obstacle_on_refresh_persists(self):
        self.robot.check_lidar.return_value = sample("lidar_blocked")["lidar"]
        self.observe(sample(age=1.2), sample())
        self.robot.execute_forward.assert_not_called()

    def test_fresh_scan_after_slow_decision(self):
        self.robot.check_lidar.return_value = sample()["lidar"]
        self.robot.execute_forward.return_value = {"ack": True}
        self.observe(sample(age=1.2))
        self.robot.check_lidar.assert_called_once()
        self.robot.execute_forward.assert_called_once()

    def test_sign_can_clear_without_extra_wait(self):
        self.robot.execute_forward.return_value = {"ack": True}
        self.observe(sample("prohibition_or_uncertain"), sample(), sample())
        self.robot.execute_forward.assert_called_once()
