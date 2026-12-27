# SPDX-License-Identifier: MulanPSL-2.0
"""Run with python -m unittest discover -s tests from the Webots deployment."""

import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

sys.path.insert(
    0, str(Path(__file__).resolve().parents[1] / "primitives/tiago_chassis")
)
from chassis_driver import bounded


class BoundedMoveTest(unittest.TestCase):
    def test_slow_clock(self):
        for target, turn in [
            (-0.1, False),
            (0.1, False),
            (math.radians(15), True),
            (-math.radians(15), True),
        ]:
            with self.subTest(target=target):
                self.run_move(target, turn)

    def run_move(self, target, turn):
        pos, speed, wall, stamp = 0.0, 0.0, 0.0, 0.0
        commands = []

        def sample():
            q = NS(w=math.cos(pos / 2), x=0.0, y=0.0, z=math.sin(pos / 2))
            return wall, stamp, NS(orientation=q, position=NS(x=pos, y=0.0))

        def advance(dt):
            nonlocal wall, stamp, pos, speed
            wall += dt
            if int(wall * 100 + 0.5) % 20:
                return
            stamp += 0.02
            delta = (0.5 if not turn else 2.25) * 0.02
            speed += min(delta, max(-delta, commands[-1] - speed))
            pos += speed * 0.02

        with (
            patch.object(bounded.time, "monotonic", lambda: wall),
            patch.object(bounded.time, "sleep", advance),
        ):
            self.assertIsNone(
                bounded.drive_to_target(
                    sample, commands.append, target, 0.6 if turn else 0.3, turn=turn
                )
            )
        commands.append(0.0)
        for _ in range(500):
            advance(0.02)
        self.assertAlmostEqual(pos, target, delta=0.025 if turn else 0.01)

    def test_no_odometry(self):
        self.assertIsNotNone(bounded.drive_to_target(lambda: None, self.fail, 0.1, 0.3))

    def test_wall_timeout_on_frozen_position(self):
        now = 0.0

        def advance(dt):
            nonlocal now
            now += dt

        pose = NS(position=NS(x=0.0, y=0.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))
        with (
            patch.object(bounded.time, "monotonic", lambda: now),
            patch.object(bounded.time, "sleep", advance),
        ):
            error = bounded.drive_to_target(
                lambda: (now, now, pose), lambda _: None, 0.1, 0.3
            )
        self.assertIn("timed out", error)
        self.assertLess(now, 26)
