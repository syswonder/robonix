# SPDX-License-Identifier: Apache-2.0
"""Beat loop: half-beat failures, windows, ring, tool loss and recovery."""
from __future__ import annotations

import json
import math
import time

import pytest

from conftest import AZ, EN, TOOL_TIMEOUT_S, FakeClock, ScriptedSource, logged_argvs, make_reader, run_beats
from xvf3800_doa.config import RECHECK_S, RING_S, Config
from xvf3800_doa.reader import FIELDS, DoaReader
from xvf3800_doa.source import FakeSource, SourceError, XvfHostSource


def test_no_reading_yet_is_all_null():
    snap = make_reader(ScriptedSource()).snapshot()
    assert list(snap) == list(FIELDS)
    assert snap["bearing_deg"] is None and snap["voice"] is None and snap["t_ms"] is None
    assert (snap["beats_ok"], snap["read_failures"], snap["unavailable"]) == (0, 0, None)


def test_voiced_beat_fills_every_field():
    clock, src = FakeClock(), ScriptedSource()
    reader = make_reader(src, clock)
    src.push(90.0, energy=(0.0, 0.003, 0.001, 0.0))
    reader.run_once()
    clock.advance(0.04)
    snap = reader.snapshot()
    assert snap["bearing_deg"] == 90.0 and snap["azimuth_raw_deg"] == 90.0
    assert snap["voice"] is True and snap["energy"] == 0.003
    assert snap["calibrated"] is False
    assert snap["spread_deg"] is None  # one voiced beat only
    assert snap["median_deg"] == 90.0
    assert snap["age_ms"] == 40 and snap["t_ms"] == int((1000.0 + 1.7e9) * 1000)
    assert snap["beats_ok"] == 1 and snap["unavailable"] is None
    assert src.calls == [AZ, EN]  # direction first, then energy


def test_direction_failure_voids_the_whole_beat():
    src = ScriptedSource()
    reader = make_reader(src)
    src.fail(AZ, SourceError("usb timeout"))
    reader.run_once()
    snap = reader.snapshot()
    assert src.calls == [AZ]  # energy is not even read
    assert snap["read_failures"] == 1 and snap["beats_ok"] == 0
    assert snap["bearing_deg"] is None
    assert "direction read failed" in snap["unavailable"]


def test_empty_direction_reading_counts_as_failure():
    src = ScriptedSource()
    reader = make_reader(src)
    src.queue[AZ].append([])
    reader.run_once()
    assert reader.snapshot()["read_failures"] == 1


def test_energy_failure_keeps_the_beat_without_voice():
    src = ScriptedSource()
    reader = make_reader(src)
    src.push(45.0, energy=SourceError("energy timeout"))
    reader.run_once()
    snap = reader.snapshot()
    assert snap["beats_ok"] == 1 and snap["read_failures"] == 0
    assert snap["bearing_deg"] == 45.0 and snap["energy"] is None and snap["voice"] is False
    assert snap["unavailable"] is None


def test_good_beat_after_failure_clears_unavailable():
    src = ScriptedSource()
    reader = make_reader(src)
    src.fail(AZ, SourceError("glitch"))
    reader.run_once()
    src.push(10.0)
    reader.run_once()
    snap = reader.snapshot()
    assert snap["unavailable"] is None and snap["read_failures"] == 1 and snap["beats_ok"] == 1


@pytest.mark.parametrize("energy", [(0.0, 0.0, 0.0, 0.0), (float("nan"),) * 4])
def test_voice_needs_positive_energy(energy):
    src = ScriptedSource()
    reader = make_reader(src)
    src.push(30.0, energy=energy)
    reader.run_once()
    snap = reader.snapshot()
    assert snap["voice"] is False and snap["median_deg"] is None
    assert snap["energy"] == (0.0 if energy[0] == 0.0 else None)


def test_nan_azimuth_means_no_direction_and_no_voice():
    src = ScriptedSource()
    reader = make_reader(src)
    src.push(None, energy=(0.0, 0.5, 0.0, 0.0))
    reader.run_once()
    snap = reader.snapshot()
    assert snap["bearing_deg"] is None and snap["azimuth_raw_deg"] is None
    assert snap["voice"] is False and snap["beats_ok"] == 1


def test_calibration_offset_and_sign():
    src = ScriptedSource()
    reader = make_reader(src, zero_offset_deg=350.0, azimuth_sign=-1)
    src.push(10.0)
    reader.run_once()
    snap = reader.snapshot()
    assert snap["azimuth_raw_deg"] == 10.0 and snap["bearing_deg"] == -20.0
    assert snap["calibrated"] is True


def test_zero_offset_of_zero_counts_as_calibrated():
    assert Config(zero_offset_deg=0.0).calibrated is True


def test_spread_and_median_across_seam():
    clock, src = FakeClock(), ScriptedSource()
    reader = make_reader(src, clock)
    run_beats(reader, clock, src, [179.0, -179.0, 178.0], dt=0.1)
    snap = reader.snapshot()
    assert snap["spread_deg"] == pytest.approx(1.25, abs=0.05)  # offsets 0, +2, -1 from 179
    assert snap["median_deg"] == 179.0
    assert snap["bearing_deg"] == 178.0


def test_spread_window_drops_old_beats():
    clock, src = FakeClock(), ScriptedSource()
    reader = make_reader(src, clock, spread_window_s=0.5, median_window_s=2.0)
    run_beats(reader, clock, src, [0.0, 90.0], dt=0.4)
    clock.advance(0.3)  # the two beats are now 1.1 s and 0.7 s old
    snap = reader.snapshot()
    assert snap["spread_deg"] is None  # nothing voiced in the last 0.5 s
    assert snap["median_deg"] in (0.0, 90.0)


def test_unvoiced_beats_are_left_out_of_statistics():
    clock, src = FakeClock(), ScriptedSource()
    reader = make_reader(src, clock)
    run_beats(reader, clock, src, [20.0, 22.0], dt=0.1)
    src.push(-120.0, energy=(0.0, 0.0, 0.0, 0.0))
    reader.run_once()
    snap = reader.snapshot()
    assert snap["bearing_deg"] == -120.0 and snap["voice"] is False
    assert snap["median_deg"] in (20.0, 22.0)
    assert snap["spread_deg"] == pytest.approx(1.0, abs=0.1)


def test_ring_keeps_about_five_seconds():
    clock, src = FakeClock(), ScriptedSource()
    reader = make_reader(src, clock)
    run_beats(reader, clock, src, [5.0] * 100, dt=0.15)
    kept = len(reader._ring)
    assert kept <= int(RING_S / 0.15) + 1
    assert reader.snapshot()["beats_ok"] == 100


def test_missing_tool_then_recovery(fake_tool, tmp_path):
    tool, log = fake_tool()
    hidden = tool.with_name("xvf_host.off")
    tool.rename(hidden)
    reader = DoaReader(XvfHostSource(str(tool), timeout_s=TOOL_TIMEOUT_S), Config())
    assert reader.run_once() == RECHECK_S
    snap = reader.snapshot()
    assert "not found" in snap["unavailable"] and snap["beats_ok"] == 0
    assert snap["read_failures"] == 0 and logged_argvs(log) == []
    assert reader.run_once() == RECHECK_S  # still missing: keep checking each second
    hidden.rename(tool)
    reader.run_once()
    snap = reader.snapshot()
    assert snap["unavailable"] is None and snap["beats_ok"] == 1
    assert snap["bearing_deg"] == pytest.approx(90.0) and snap["voice"] is True
    assert logged_argvs(log) == [f"1:{AZ}", f"1:{EN}"]


def test_tool_failing_mid_run_counts_and_recovers(fake_tool):
    tool, log = fake_tool()
    reader = DoaReader(XvfHostSource(str(tool), timeout_s=TOOL_TIMEOUT_S), Config())
    reader.run_once()
    good = tool.read_text()
    tool.write_text("#!/bin/sh\nexit 7\n")
    reader.run_once()
    snap = reader.snapshot()
    assert snap["read_failures"] == 1 and "exited 7" in snap["unavailable"]
    tool.write_text(good)
    reader.run_once()
    assert reader.snapshot()["unavailable"] is None


@pytest.mark.parametrize("mode, voice, bearing", [
    ("fixed", True, 90.0), ("silent", False, None)])
def test_fake_modes(mode, voice, bearing):
    reader = DoaReader(FakeSource(mode, 90.0), Config())
    reader.run_once()
    snap = reader.snapshot()
    assert snap["voice"] is voice
    assert snap["bearing_deg"] == (None if bearing is None else pytest.approx(bearing))


def test_fake_sweep_moves_and_wraps():
    clock = FakeClock()
    src = FakeSource("sweep", 170.0, clock=clock)
    reader = make_reader(src, clock)
    reader.run_once()
    clock.advance(1.0)  # 45 deg further -> 215 raw -> -145 bearing
    reader.run_once()
    assert reader.snapshot()["bearing_deg"] == pytest.approx(-145.0)


def test_thread_runs_and_stops():
    reader = DoaReader(FakeSource("fixed", 30.0), Config(beat_s=0.05))
    reader.start()
    deadline = time.monotonic() + 3.0
    while reader.snapshot()["beats_ok"] < 3 and time.monotonic() < deadline:
        time.sleep(0.02)
    reader.stop()
    assert reader.snapshot()["beats_ok"] >= 3
    assert reader._thread is None


def test_steady_talker_reports_spread_as_positive_zero():
    # VM bench symptom: fake_fixed answered "spread_deg":-0.0.
    clock = FakeClock()
    reader = make_reader(FakeSource("fixed", 30.0, clock=clock), clock)
    for _ in range(3):
        reader.run_once()
        clock.advance(0.1)
    spread = reader.snapshot()["spread_deg"]
    assert spread == 0.0 and math.copysign(1.0, spread) == 1.0
    assert '"spread_deg":0.0' in json.dumps(reader.snapshot(), separators=(",", ":"))
