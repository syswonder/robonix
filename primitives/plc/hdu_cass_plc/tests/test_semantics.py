"""Pure-logic unit tests for the semantic layer: no robonix runtime, no PLC needed.

Covers the three things easiest to get wrong:
  1. Parsing coord_system (unknown values rejected, no default fallback)
  2. Variable-length position length and finiteness validation — ACS has dof values,
     MCS has 3 or 6; a wrong length does not raise, it just does something else,
     so it must be rejected at the entry point.
  3. Zero-padding / truncation between logical dimension and protocol wire width.

The handler itself depends on robonix_api and codegen artifacts; full verification is
in the README "Testing" section.
"""

from __future__ import annotations

import math
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from hdu_cass_plc import conventions as conv  # noqa: E402


def _req(position=None):
    """Fake gRPC request object: only the position attribute is needed."""
    return types.SimpleNamespace(position=[] if position is None else position)


class TestCoordSystem(unittest.TestCase):
    def test_acs_mcs(self):
        self.assertEqual(conv.parse_coord_system(0), conv.ACS)
        self.assertEqual(conv.parse_coord_system(1), conv.MCS)
        self.assertEqual(conv.parse_coord_system("1"), conv.MCS)

    def test_unknown_rejected(self):
        # Key: unknown values must raise, never default to ACS.
        for bad in (2, -1, 9, "acs", "MCS", None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                conv.parse_coord_system(bad)


class TestPositionAcs(unittest.TestCase):
    def test_exact_dof_ok(self):
        vals = conv.position(_req([90.0, -90.0, 0.0]), conv.ACS, dof=3)
        self.assertEqual(vals, (90.0, -90.0, 0.0))

    def test_dof_six_ok(self):
        vals = conv.position(_req([90.0, -90.0, 0.0, 0.0, 90.0, 0.0]), conv.ACS, dof=6)
        self.assertEqual(len(vals), 6)

    def test_short_rejected(self):
        # There is no "give only half" for joint angles: with one missing, you do not know which axis to move.
        with self.assertRaises(ValueError) as ctx:
            conv.position(_req([90.0, -90.0]), conv.ACS, dof=3)
        self.assertIn("3", str(ctx.exception))

    def test_long_rejected(self):
        with self.assertRaises(ValueError):
            conv.position(_req([0.0] * 4), conv.ACS, dof=3)

    def test_dof_is_required_by_caller(self):
        # dof must be passed by the caller: there is no "default 6" fallback.
        with self.assertRaises(TypeError):
            conv.position(_req([0.0] * 6), conv.ACS)


class TestPositionMcs(unittest.TestCase):
    def test_three_ok(self):
        self.assertEqual(conv.position(_req([0.0, 635.0, 409.0]), conv.MCS, dof=3),
                         (0.0, 635.0, 409.0))

    def test_six_ok(self):
        vals = conv.position(_req([0.0, 635.0, 409.0, 180.0, 0.0, 90.0]), conv.MCS, dof=3)
        self.assertEqual(len(vals), 6)

    def test_four_or_five_rejected(self):
        for n in (0, 1, 2, 4, 5, 7):
            with self.assertRaises(ValueError, msg="len=%d" % n):
                conv.position(_req([0.0] * n), conv.MCS, dof=3)

    def test_mcs_length_independent_of_dof(self):
        # MCS is always 3 or 6, independent of how many joints the robot has.
        for dof in (1, 3, 6):
            self.assertEqual(
                len(conv.position(_req([0.0] * 6), conv.MCS, dof=dof)), 6
            )

    def test_nan_rejected(self):
        with self.assertRaises(ValueError):
            conv.position(_req([0.0, 635.0, float("nan")]), conv.MCS, dof=3)

    def test_inf_rejected(self):
        with self.assertRaises(ValueError):
            conv.position(_req([float("inf"), 0.0, 0.0]), conv.MCS, dof=3)

    def test_missing_field_rejected(self):
        with self.assertRaises(ValueError):
            conv.position(types.SimpleNamespace(), conv.MCS, dof=3)

    def test_non_numeric_rejected(self):
        with self.assertRaises(ValueError):
            conv.position(_req(["a", 0.0, 0.0]), conv.MCS, dof=3)


class TestWire(unittest.TestCase):
    """Logical dimension <-> protocol wire width. On the wire it is always 6D, short padded with 0, long truncated."""

    def test_short_acs_padded(self):
        self.assertEqual(conv.to_wire((1.0, 2.0, 3.0)), (1.0, 2.0, 3.0, 0.0, 0.0, 0.0))

    def test_three_mcs_padded_with_zero_pose(self):
        # MCS gives only 3 translation values: orientation zero-padded with 0 (not keeping the current pose).
        self.assertEqual(
            conv.to_wire((10.0, 20.0, 30.0)),
            (10.0, 20.0, 30.0, 0.0, 0.0, 0.0),
        )

    def test_six_unchanged(self):
        vals = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
        self.assertEqual(conv.to_wire(vals), vals)

    def test_over_wire_rejected(self):
        with self.assertRaises(ValueError):
            conv.to_wire((0.0,) * (conv.WIRE_DIM + 1))

    def test_from_wire_truncates_acs(self):
        wire = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
        self.assertEqual(conv.from_wire(wire, 3), (1.0, 2.0, 3.0))

    def test_from_wire_keeps_mcs(self):
        wire = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
        self.assertEqual(conv.from_wire(wire, conv.MCS_DIM), wire)


class TestDescribe(unittest.TestCase):
    def test_acs(self):
        text = conv.describe(conv.ACS, (1.0, 2.0, 3.0), dof=3)
        self.assertIn("ACS", text)
        self.assertIn("deg", text)
        self.assertNotIn("4.000", text)

    def test_mcs_full(self):
        text = conv.describe(conv.MCS, (1.0, 2.0, 3.0, 4.0, 5.0, 6.0))
        self.assertIn("MCS", text)
        self.assertIn("mm", text)
        self.assertIn("rx=", text)

    def test_mcs_partial_says_pose_zeroed(self):
        text = conv.describe(conv.MCS, (1.0, 2.0, 3.0))
        self.assertIn("zero-padded", text)
        self.assertNotIn("rx=", text)


class TestConstants(unittest.TestCase):
    def test_constants(self):
        # These three are explicitly agreed by the user; changing them means changing the protocol.
        self.assertEqual(conv.EULER_ORDER, "xyz")
        self.assertEqual(conv.POSE_FRAME, "base")
        # MCS dimension is fixed at 6; protocol wire width is also 6 (a defect of the existing firmware).
        self.assertEqual(conv.MCS_DIM, 6)
        self.assertEqual(conv.WIRE_DIM, 6)


if __name__ == "__main__":
    unittest.main()
