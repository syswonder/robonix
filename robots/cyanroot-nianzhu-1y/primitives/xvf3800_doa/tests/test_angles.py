# SPDX-License-Identifier: Apache-2.0
"""Angle normalisation and circular statistics across the ±180 seam."""
from __future__ import annotations

import math

import pytest

from xvf3800_doa.angles import (circular_median, circular_std, to_bearing, wrap180,
                                wrap360)


@pytest.mark.parametrize("deg, expected", [
    (0.0, 0.0), (180.0, 180.0), (-180.0, 180.0), (540.0, 180.0), (-540.0, 180.0),
    (190.0, -170.0), (-190.0, 170.0), (359.9, -0.1), (-0.0, 0.0), (720.25, 0.25),
])
def test_wrap180_range_is_open_low_closed_high(deg, expected):
    out = wrap180(deg)
    assert out == pytest.approx(expected)
    assert -180.0 < out <= 180.0
    assert not (out == 0.0 and math.copysign(1.0, out) < 0)  # no -0.0


@pytest.mark.parametrize("deg, expected", [
    (0.0, 0.0), (360.0, 0.0), (-90.0, 270.0), (720.5, 0.5), (-1e-15, 0.0), (-0.0, 0.0),
])
def test_wrap360_range(deg, expected):
    out = wrap360(deg)
    assert out == pytest.approx(expected, abs=1e-9)
    assert 0.0 <= out < 360.0


@pytest.mark.parametrize("raw, offset, sign, expected", [
    (90.0, 0.0, 1, 90.0),
    (270.0, 0.0, 1, -90.0),
    (10.0, 350.0, 1, 20.0),
    (10.0, 350.0, -1, -20.0),
    (0.0, 0.0, -1, 0.0),
    (180.0, 0.0, -1, 180.0),
])
def test_bearing_applies_offset_then_sign(raw, offset, sign, expected):
    assert to_bearing(raw, offset, sign) == pytest.approx(expected)


def test_std_of_identical_angles_is_zero():
    assert circular_std([42.0, 42.0, 42.0]) == pytest.approx(0.0, abs=1e-6)


def test_std_across_seam_stays_small():
    # Linear std of [179, -179] is 179; the circular one is about 1.
    assert circular_std([179.0, -179.0]) == pytest.approx(1.0, abs=0.05)


def test_std_needs_two_angles():
    assert circular_std([]) is None
    assert circular_std([10.0]) is None


def test_std_of_opposite_angles_is_large_but_finite():
    out = circular_std([0.0, 180.0])
    assert out is not None and math.isfinite(out) and out > 100.0


def test_median_across_seam():
    # Linear median of these is 178; the circular one is 179.
    assert circular_median([179.0, -179.0, 178.0]) == pytest.approx(179.0)
    assert circular_median([-179.0, 179.0, -178.0]) == pytest.approx(-179.0)


def test_median_never_lands_on_the_far_side():
    out = circular_median([170.0, 175.0, 180.0, -175.0, -170.0])
    assert out == pytest.approx(180.0)


def test_median_edge_counts():
    assert circular_median([]) is None
    assert circular_median([-180.0]) == pytest.approx(180.0)


def test_std_of_identical_angles_is_positive_zero():
    # R == 1 gives sqrt(-2 * ln 1) = sqrt(-0.0) = -0.0; == 0.0 alone misses it.
    out = circular_std([42.0, 42.0, 42.0])
    assert out == 0.0 and math.copysign(1.0, out) == 1.0
