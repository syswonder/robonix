# SPDX-License-Identifier: MIT
"""plotter_config: parse and locate config/plotter.yaml."""

from __future__ import annotations

import pytest

from plot.geometry import plotter_config


VALID = {
    "drawable": {"x": [0.0, 180.0], "y": [0.0, 150.0]},
    "pen": {"z_up": -46.0, "z_down": -50.0},
}


def test_parse_reads_drawable_area_and_pen_heights():
    geo = plotter_config.parse(VALID)
    assert (geo.x_min, geo.x_max) == (0.0, 180.0)
    assert (geo.y_min, geo.y_max) == (0.0, 150.0)
    assert (geo.z_up, geo.z_down) == (-46.0, -50.0)


def test_parse_rejects_inverted_pen_heights():
    bad = {"drawable": VALID["drawable"], "pen": {"z_up": -50.0, "z_down": -46.0}}
    with pytest.raises(plotter_config.PlotterConfigError, match="z_up"):
        plotter_config.parse(bad)


def test_parse_rejects_missing_drawable_section():
    with pytest.raises(plotter_config.PlotterConfigError, match="drawable"):
        plotter_config.parse({"pen": VALID["pen"]})


def test_load_reads_explicit_path(tmp_path):
    path = tmp_path / "plotter.yaml"
    path.write_text(
        "drawable:\n  x: [0, 100]\n  y: [0, 80]\npen:\n  z_up: -10\n  z_down: -12\n",
        encoding="utf-8",
    )
    geo, source = plotter_config.load(str(path))
    assert source == str(path)
    assert geo.x_max == 100.0 and geo.z_down == -12.0


def test_load_reports_missing_file(monkeypatch, tmp_path):
    monkeypatch.setenv("ROBONIX_WORKSPACE", str(tmp_path))
    monkeypatch.setenv("RBNX_INVOCATION_CWD", str(tmp_path))
    monkeypatch.chdir(tmp_path)
    # Absolute paths bypass the search list and fail deterministically.
    with pytest.raises(plotter_config.PlotterConfigError):
        plotter_config.load(str(tmp_path / "nope.yaml"))
