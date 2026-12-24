"""Workspace criteria: inside/outside the box, closed interval, partial components, ACS not judged.

File format (section, indentation, types, required fields) is in `tests/test_settings.py`;
here we only test "given a box, should a target pass". The two halves are separate because:
a format error means fix the file, a criteria error means fix the code; when mixed
together the field cannot tell which it is.

Criteria can be wrong in two opposite ways, both locked down:
- failing to block what should be blocked (out-of-bounds target gets sent);
- legal motion blocked (e.g. orientation limits blocking a "translation-only" request).
"""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from hdu_cass_plc import conventions as conv  # noqa: E402
from hdu_cass_plc import safety  # noqa: E402

HOME_MCS = (0.0, 635.0, 409.0, 180.0, 0.0, 90.0)


def _box(**kwargs) -> safety.McsLimits:
    data = {"enabled": True}
    data.update(kwargs)
    return safety.McsLimits.from_section(data, source="<test>")


class TestBox(unittest.TestCase):
    def test_home_passes(self):
        _box(x=(-700.0, 700.0), z=(-200.0, 1150.0)).check(conv.MCS, HOME_MCS)

    def test_below_floor_rejected(self):
        with self.assertRaises(safety.LimitViolation) as ctx:
            _box(z=(-200.0, 1150.0)).check(conv.MCS, (0.0, 635.0, -260.0, 180.0, 0.0, 90.0))
        self.assertIn("z=", str(ctx.exception))
        self.assertIn("-260.000", ctx.exception.detail())

    def test_closed_interval_boundary_passes(self):
        # Closed interval: writing -200 means "-200 is allowed too". For margin, write -190.
        _box(z=(-200.0, 1150.0)).check(conv.MCS, (0.0, 635.0, -200.0, 180.0, 0.0, 90.0))

    def test_just_below_boundary_rejected(self):
        with self.assertRaises(safety.LimitViolation):
            _box(z=(-200.0, 1150.0)).check(
                conv.MCS, (0.0, 635.0, -200.001, 180.0, 0.0, 90.0)
            )

    def test_above_ceiling_rejected(self):
        with self.assertRaises(safety.LimitViolation) as ctx:
            _box(x=(-700.0, 700.0)).check(conv.MCS, (800.0, 0.0, 300.0, 180.0, 0.0, 90.0))
        self.assertIn("x=", ctx.exception.detail())

    def test_multiple_violations_listed(self):
        box = _box(x=(-100.0, 100.0), z=(-200.0, 1150.0))
        with self.assertRaises(safety.LimitViolation) as ctx:
            box.check(conv.MCS, (800.0, 0.0, -300.0, 180.0, 0.0, 90.0))
        self.assertEqual(len(ctx.exception.violations), 2)

    def test_disabled_checks_nothing(self):
        box = safety.McsLimits.from_section(
            {"enabled": False, "z": (-200.0, 1150.0)}, source="<test>"
        )
        self.assertFalse(box.active)
        box.check(conv.MCS, (0.0, 0.0, -9999.0, 0.0, 0.0, 0.0))

    def test_all_null_is_not_active(self):
        # An all-null box is no box.
        self.assertFalse(_box().active)

    def test_missing_axis_means_unbounded(self):
        self.assertIsNone(_box(x=(-1.0, 1.0)).bounds(2))

    def test_unknown_coord_system_rejected(self):
        with self.assertRaises(ValueError):
            _box(x=(-1.0, 1.0)).check(2, HOME_MCS)

    def test_nan_target_rejected(self):
        # NaN comparisons are always False, which **bypasses** limits; must block separately.
        with self.assertRaises(ValueError):
            _box(x=(-700.0, 700.0)).check(
                conv.MCS, (float("nan"), 0.0, 300.0, 180.0, 0.0, 90.0)
            )

    def test_violation_is_value_error(self):
        # The semantic layer relies on this inheritance to handle it separately from parameter errors (te=12 / te=7).
        self.assertTrue(issubclass(safety.LimitViolation, ValueError))


class TestCommandDims(unittest.TestCase):
    """Judges only the components the caller actually specified: a 3D MCS target must not be blocked by the current orientation."""

    def test_mcs_partial_judges_translation_only(self):
        box = _box(x=(-700.0, 700.0), ry=(-10.0, 10.0))
        # Orientation ry=90 is out of bounds, but these 3 components are "not given, zero-padded with 0" and should not be judged.
        target = (0.0, 635.0, 409.0, 180.0, 90.0, 90.0)
        dims = safety.McsLimits.command_dims(conv.MCS, 3)
        box.check(conv.MCS, target, dims)

    def test_same_target_rejected_when_full_pose(self):
        box = _box(x=(-700.0, 700.0), ry=(-10.0, 10.0))
        target = (0.0, 635.0, 409.0, 180.0, 90.0, 90.0)
        dims = safety.McsLimits.command_dims(conv.MCS, 6)
        with self.assertRaises(safety.LimitViolation):
            box.check(conv.MCS, target, dims)

    def test_acs_not_judged(self):
        # ACS is not judged by this layer: joint limits are in the PLC.
        self.assertIsNone(safety.McsLimits.command_dims(conv.ACS, 6))


class TestAcsPath(unittest.TestCase):
    """ACS targets do not participate in Cartesian limits: no local forward kinematics here, no kinematic conversion.

    This is not "missing" — it is a boundary drawn on the map: to constrain joint angles
    by the Cartesian box, the machine parameters would have to be replicated here; if a
    parameter is wrong, the box shifts as a whole. Joint limits are judged by the PLC.
    """

    def test_acs_is_not_judged(self):
        # This pose would fall below the z lower bound in MCS, but as an ACS target it must pass as-is.
        acs = (90.0, -30.0, 0.0, 0.0, 90.0, 0.0)
        _box(z=(-200.0, 1150.0)).check(conv.ACS, acs)

    def test_acs_target_length_not_checked_here(self):
        # Length validation is in conventions.position; here we only ensure a short array does not blow up.
        _box(z=(-200.0, 1150.0)).check(conv.ACS, (0.0, 0.0))


class TestDescribe(unittest.TestCase):
    def test_enabled(self):
        text = _box(x=(-700.0, 700.0), z=(-200.0, 1150.0)).describe()
        self.assertIn("x[-700.0,700.0]", text)
        self.assertNotIn("rx", text)          # null axes do not appear

    def test_disabled(self):
        box = safety.McsLimits.from_section({"enabled": False}, source="<test>")
        self.assertIn("disabled", box.describe())


if __name__ == "__main__":
    unittest.main(verbosity=2)
