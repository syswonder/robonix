"""The CPU worker preserves matching and omits live-only verification callbacks."""
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from mapping_rbnx import global_match, localizers


def test_worker_matches_in_process_search(monkeypatch):
    src = str(Path(__file__).resolve().parents[1] / "src")
    monkeypatch.setenv("PYTHONPATH", src + os.pathsep + os.environ.get("PYTHONPATH", ""))
    occupied = np.zeros((40, 50), dtype=np.uint8)
    occupied[2, 2:48] = 1
    occupied[37, 2:48] = 1
    occupied[2:38, 2] = 1
    occupied[2:38, 47] = 1
    grid = localizers._Grid(50, 40, bytearray(occupied.ravel()),
                           bytearray([1] * 2000), .1, (0., 0., 0.))
    # This closure cannot be pickled and must stay in the live verifier.
    grid.excluded_ray = lambda *args: True
    scan = SimpleNamespace(ranges=[1.] * 90, angle_min=-np.pi,
                           angle_increment=2 * np.pi / 90,
                           range_min=.03, range_max=12.)
    offset = (.1, 0.)
    expected = global_match.global_scan_match(grid, scan, sensor_xy=offset,
                                              fine_candidate_budget=2)
    actual = localizers._isolated_static_match(grid, scan, offset, 2)
    assert expected is not None and actual is not None
    np.testing.assert_allclose([c.pose for c in actual.candidates],
                               [c.pose for c in expected.candidates])
    np.testing.assert_allclose([c.score for c in actual.candidates],
                               [c.score for c in expected.candidates])
