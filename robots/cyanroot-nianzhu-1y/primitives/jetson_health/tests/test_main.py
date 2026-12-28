# SPDX-License-Identifier: Apache-2.0
"""Provider wiring with robonix_api and the generated health_pb2 faked out."""
from __future__ import annotations

import importlib
import sys
import tempfile
import unittest
from pathlib import Path

from jetson_health.config import THERMAL_UNAVAILABLE, UNKNOWN
from tests.support import ORIN_NANO_SUPER, FakeContext, install_fakes

STATE = "robonix/primitive/health/state"
STREAM = "robonix/primitive/health/stream"


class ProviderTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        install_fakes()
        sys.modules.pop("jetson_health.main", None)
        cls.main = importlib.import_module("jetson_health.main")
        cls.api = sys.modules["robonix_api"]

    def setUp(self):
        result = self.main.health.lifecycle["on_init"]({"sysfs_root": str(ORIN_NANO_SUPER), "stream_period_s": 0.05})
        self.assertIsInstance(result, self.api.Ok)
        self.main.health.lifecycle["on_activate"]()

    def test_provider_identity_and_contracts(self):
        self.assertEqual(self.main.health.namespace, "robonix/primitive/health")
        self.assertEqual(sorted(self.main.health.handlers), [STATE, STREAM])
        self.assertEqual(
            sorted(self.main.health.lifecycle),
            ["on_activate", "on_deactivate", "on_init", "on_shutdown"],
        )

    def test_every_lifecycle_hook_returns_a_result(self):
        # robonix_api rejects a hook that returns None with
        # "on_shutdown must return Ok / Err / Deferred, got NoneType".
        hooks = self.main.health.lifecycle
        for name in ("on_activate", "on_deactivate", "on_shutdown"):
            with self.subTest(hook=name):
                self.assertIsInstance(hooks[name](), (self.api.Ok, self.api.Err))

    def test_state_maps_snapshot_to_messages(self):
        resp = self.main.health.handlers[STATE](None, None)
        state = resp.state
        self.assertAlmostEqual(state.voltage, 5.08)
        self.assertIs(state.charging, False)
        self.assertEqual(state.remaining_s, -1)
        readings = {r.name: r for r in state.readings}
        self.assertEqual(len(readings), 9)
        self.assertAlmostEqual(readings["cpu-thermal"].temp_c, 45.5)
        self.assertEqual(readings["cpu-thermal"].voltage, UNKNOWN)
        self.assertAlmostEqual(readings["VDD_SOC"].current_a, 0.61)
        self.assertEqual(readings["VDD_SOC"].battery_percent, UNKNOWN)

    def test_stream_stops_when_caller_cancels(self):
        frames = list(self.main.health.handlers[STREAM](None, FakeContext(frames=3)))
        self.assertEqual(len(frames), 3)
        self.assertAlmostEqual(frames[0].voltage, 5.08)

    def test_stream_stops_on_shutdown(self):
        stream = self.main.health.handlers[STREAM](None, FakeContext(frames=100))
        next(stream)
        self.main.health.lifecycle["on_shutdown"]()
        self.assertEqual(list(stream), [])

    def test_deactivate_ends_streams(self):
        self.main.health.lifecycle["on_deactivate"]()
        self.assertEqual(list(self.main.health.handlers[STREAM](None, FakeContext(frames=5))), [])

    def test_invalid_config_returns_err_and_keeps_previous_settings(self):
        result = self.main.health.lifecycle["on_init"]({"stream_period_s": -1})
        self.assertIsInstance(result, self.api.Err)
        self.assertIn("stream_period_s", result.message)
        self.assertAlmostEqual(self.main.health.handlers[STATE](None, None).state.voltage, 5.08)

    def test_empty_sysfs_is_visible(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.main.health.lifecycle["on_init"]({"sysfs_root": str(Path(tmp))})
            state = self.main.health.handlers[STATE](None, None).state
        self.assertEqual([r.name for r in state.readings], [THERMAL_UNAVAILABLE])
        self.assertEqual(state.voltage, UNKNOWN)


if __name__ == "__main__":
    unittest.main()
