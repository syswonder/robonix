# SPDX-License-Identifier: MulanPSL-2.0
import os
import unittest
from unittest.mock import patch

from lite3_quadruped.config import ConfigError, parse_config


class ConfigValidation(unittest.TestCase):
    def setUp(self):
        env = patch.dict(os.environ, {}, clear=True)
        env.start()
        self.addCleanup(env.stop)

    def test_conflicting_selectors(self):
        for key in ("LITE3_BACKEND", "ROBONIX_LITE3_MODE"):
            for backend, other in (
                ("simulation", "hardware"),
                ("hardware", "simulation"),
            ):
                with (
                    self.subTest(key=key, backend=backend),
                    patch.dict(os.environ, {key: other}),
                    self.assertRaises(ConfigError),
                ):
                    parse_config({"backend": backend})
        with (
            patch.dict(
                os.environ, LITE3_BACKEND="hardware", ROBONIX_LITE3_MODE="simulation"
            ),
            self.assertRaises(ConfigError),
        ):
            parse_config({})

    def test_simulation_mode_survives_missing_config(self):
        os.environ["ROBONIX_LITE3_MODE"] = "simulation"
        self.assertEqual(parse_config(None).backend, "simulation")
        with self.assertRaises(ConfigError):
            parse_config({"target_ip": "192.0.2.10"})

    def test_initial_stand_rejects_conflicting_or_simulated_settings(self):
        with self.assertRaises(ConfigError):
            parse_config(
                {
                    "allow_initial_stand_from_zero_state": True,
                    "initial_stand_basic_state": 98,
                }
            )
        with self.assertRaises(ConfigError):
            parse_config({"backend": "simulation", "initial_stand_basic_state": 98})

    def test_invalid_values(self):
        cases = {
            "sentinel_timeout_s": ("nan", "inf", -1, 0, True, None),
            "initial_stand_basic_state": (0, 98, True, False, "98", 98.0, 9, 17, 99, None),
            "allow_initial_stand_from_zero_state": (True, 1, "false", None),
            "state_frame_bytes": (210, 216, "220", None),
            "target_ip": ("", "bad", "127.1", None),
            "target_port": (True, 1.5, "bad", 0, 65536),
            "local_port": (-1, 43899),
            "app_port": (None, 43897),
            "publish_odom_tf": ("false", 1),
            "twist_in_topic": (None, "", "bad name", "/odom"),
            "odom_topic": (None, "", "/cmd_vel"),
        }
        for name, values in cases.items():
            for value in values:
                with (
                    self.subTest(name=name, value=value),
                    self.assertRaises(ConfigError),
                ):
                    parse_config({name: value})
