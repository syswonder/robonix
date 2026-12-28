# SPDX-License-Identifier: Apache-2.0
"""Config defaults, overrides and validation."""
from __future__ import annotations

import unittest

from jetson_health.config import DEFAULTS, ConfigError, load_settings


class ConfigTest(unittest.TestCase):
    def test_defaults(self):
        settings, unknown = load_settings(None)
        self.assertEqual(unknown, [])
        self.assertEqual(settings.sysfs_root, "/")
        self.assertEqual(settings.thermal_prefixes, ("cpu", "gpu", "soc", "tj"))
        self.assertEqual((settings.temp_min_c, settings.temp_max_c), (-40.0, 150.0))
        self.assertEqual(settings.stream_period_s, 1.0)
        self.assertEqual(settings.input_rail, "VDD_IN")

    def test_overrides_and_comma_separated_prefixes(self):
        settings, _ = load_settings({"thermal_prefixes": "CPU, tj", "stream_period_s": 2})
        self.assertEqual(settings.thermal_prefixes, ("cpu", "tj"))
        self.assertEqual(settings.stream_period_s, 2.0)

    def test_unknown_keys_are_reported_not_rejected(self):
        settings, unknown = load_settings({"stream_period": 5, "extra": 1})
        self.assertEqual(unknown, ["extra", "stream_period"])
        self.assertEqual(settings.stream_period_s, DEFAULTS["stream_period_s"])

    def test_invalid_values_raise(self):
        bad = [
            {"stream_period_s": 0},
            {"stream_period_s": "1"},
            {"stream_period_s": True},
            {"temp_min_c": 100, "temp_max_c": 100},
            {"thermal_prefixes": []},
            {"thermal_prefixes": ["cpu", ""]},
            {"thermal_prefixes": 5},
            {"sysfs_root": ""},
            {"input_rail": None},
        ]
        for cfg in bad:
            with self.subTest(cfg=cfg), self.assertRaises(ConfigError):
                load_settings(cfg)


if __name__ == "__main__":
    unittest.main()
