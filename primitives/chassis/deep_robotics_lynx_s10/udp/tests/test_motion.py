# SPDX-License-Identifier: Apache-2.0
"""Unit tests for chassis command conversion and dry-run responses."""

import json
import math
import unittest
from types import SimpleNamespace

from lynx_chassis import main as lynx_main


def _command(**overrides):
    command = {
        "forward_m": 0.0,
        "rotate_deg": 0.0,
        "linear_x": 0.0,
        "linear_y": 0.0,
        "angular_z": 0.0,
        "duration_sec": 0.0,
    }
    command.update(overrides)
    return SimpleNamespace(**command)


class MakeActionTest(unittest.TestCase):
    def setUp(self):
        self._saved_cfg = dict(lynx_main.cfg)
        lynx_main.cfg.update(
            {
                "control_mode": "ratio",
                "forward_ratio": 0.3,
                "turn_ratio": 0.4,
                "forward_sec_per_meter": 4.0,
                "turn_sec_per_degree": 1.0 / 15.0,
                "move_v": 0.2,
                "turn_w": 0.5,
                "default_dur": 0.5,
                "yaw_sign": 1.0,
            }
        )

    def tearDown(self):
        lynx_main.cfg.clear()
        lynx_main.cfg.update(self._saved_cfg)

    def test_ratio_forward_uses_configured_ratio_and_duration(self):
        action = lynx_main.make_action(_command(forward_m=0.25))

        self.assertEqual(action["mode"], "forward")
        self.assertEqual(action["mc_type"], "Motion_Ctrl")
        self.assertAlmostEqual(action["x"], 0.3)
        self.assertAlmostEqual(action["y"], 0.0)
        self.assertAlmostEqual(action["yaw"], 0.0)
        self.assertAlmostEqual(action["dur"], 1.0)

    def test_forward_direction_follows_distance_sign(self):
        action = lynx_main.make_action(_command(forward_m=-0.25))

        self.assertAlmostEqual(action["x"], -0.3)
        self.assertAlmostEqual(action["dur"], 1.0)

    def test_ratio_rotate_uses_configured_yaw_and_duration(self):
        action = lynx_main.make_action(_command(rotate_deg=45.0))

        self.assertEqual(action["mode"], "rotate")
        self.assertEqual(action["mc_type"], "Motion_Ctrl")
        self.assertAlmostEqual(action["x"], 0.0)
        self.assertAlmostEqual(action["yaw"], 0.4)
        self.assertAlmostEqual(action["dur"], 3.0)

    def test_yaw_sign_flips_rotation_direction(self):
        lynx_main.cfg["yaw_sign"] = -1.0

        action = lynx_main.make_action(_command(rotate_deg=45.0))

        self.assertAlmostEqual(action["yaw"], -0.4)

    def test_direct_forward_uses_configured_velocity(self):
        lynx_main.cfg["control_mode"] = "direct"

        action = lynx_main.make_action(_command(forward_m=0.25))

        self.assertEqual(action["mc_type"], "Real_Motion_Ctrl")
        self.assertAlmostEqual(action["x"], 0.2)
        self.assertAlmostEqual(action["dur"], 1.25)

    def test_direct_rotate_uses_angular_velocity(self):
        lynx_main.cfg["control_mode"] = "direct"

        action = lynx_main.make_action(_command(rotate_deg=90.0))

        self.assertEqual(action["mode"], "rotate")
        self.assertEqual(action["mc_type"], "Real_Motion_Ctrl")
        self.assertAlmostEqual(action["yaw"], 0.5)
        self.assertAlmostEqual(action["dur"], math.radians(90.0) / 0.5)

    def test_direct_axis_command_uses_default_duration(self):
        lynx_main.cfg["control_mode"] = "direct"

        action = lynx_main.make_action(
            _command(linear_x=0.1, angular_z=0.2)
        )

        self.assertEqual(action["mode"], "velocity_direct")
        self.assertEqual(action["mc_type"], "Real_Motion_Ctrl")
        self.assertAlmostEqual(action["x"], 0.1)
        self.assertAlmostEqual(action["yaw"], 0.2)
        self.assertAlmostEqual(action["dur"], 0.5)

    def test_ratio_axis_command_applies_yaw_sign(self):
        lynx_main.cfg["yaw_sign"] = -1.0

        action = lynx_main.make_action(_command(angular_z=0.25))

        self.assertEqual(action["mode"], "velocity_ratio")
        self.assertEqual(action["mc_type"], "Motion_Ctrl")
        self.assertAlmostEqual(action["yaw"], -0.25)

    def test_all_zero_motion_is_noop(self):
        action = lynx_main.make_action(_command(duration_sec=1.0))

        self.assertEqual(action["mode"], "noop")
        self.assertIsNone(action["mc_type"])
        self.assertEqual(action["dur"], 0.0)

    def test_conflicting_distance_and_angle_are_rejected(self):
        with self.assertRaisesRegex(ValueError, "cannot both be non-zero"):
            lynx_main.make_action(
                _command(forward_m=0.1, rotate_deg=10.0)
            )

    def test_ratio_axis_command_outside_range_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "between -1 and 1"):
            lynx_main.make_action(_command(linear_x=1.5))

    def test_non_finite_input_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "must be finite"):
            lynx_main.make_action(_command(forward_m=float("nan")))

    def test_dry_run_reports_action_without_sending_udp(self):
        lynx_main.cfg["dry_run"] = True

        response = lynx_main.execute_move(
            SimpleNamespace(command=_command(forward_m=0.25))
        )
        payload = json.loads(response.status.data)

        self.assertEqual(payload["status"], "done")
        self.assertTrue(payload["dry_run"])
        self.assertFalse(payload["udp_sent"])
        self.assertEqual(payload["action"]["mc_type"], "Motion_Ctrl")

    def test_invalid_command_returns_error_response(self):
        response = lynx_main.execute_move(
            SimpleNamespace(
                command=_command(forward_m=0.1, rotate_deg=10.0)
            )
        )
        payload = json.loads(response.status.data)

        self.assertEqual(payload["status"], "error")
        self.assertIn("cannot both be non-zero", payload["error"])

    def test_validate_config_rejects_unknown_mode(self):
        lynx_main.cfg["control_mode"] = "unsupported"

        with self.assertRaisesRegex(ValueError, "ratio.*direct"):
            lynx_main.validate_config()


if __name__ == "__main__":
    unittest.main()
