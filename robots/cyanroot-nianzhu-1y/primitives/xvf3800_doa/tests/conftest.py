# SPDX-License-Identifier: Apache-2.0
"""Shared test helpers: a hand-cranked clock, a scripted source, and a fake
host-tool executable that logs every argv it is started with."""
from __future__ import annotations

import math
import stat
from pathlib import Path

import pytest

from xvf3800_doa.config import Config
from xvf3800_doa.read_gate import READ_PARAMS
from xvf3800_doa.reader import DoaReader

AZ = READ_PARAMS["azimuth"]
EN = READ_PARAMS["energy"]

# Real-process tests: macOS may scan a freshly written script on first exec,
# which can exceed the 1 s product timeout. Hardware reads keep 1 s.
TOOL_TIMEOUT_S = 10.0


class FakeClock:
    def __init__(self, t: float = 1000.0):
        self.t = t

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> None:
        self.t += dt


class ScriptedSource:
    """Plays back queued answers per parameter; an Exception entry is raised."""

    def __init__(self):
        self.queue = {AZ: [], EN: []}
        self.calls: list[str] = []
        self.missing: str | None = None

    def push(self, azimuth_deg=None, energy=(0.0, 1.0, 0.0, 0.0)):
        """Queue one beat. azimuth_deg None means the chip reported NaN."""
        rad = math.nan if azimuth_deg is None else math.radians(azimuth_deg)
        self.queue[AZ].append([rad, math.nan])
        self.queue[EN].append(list(energy) if not isinstance(energy, Exception) else energy)

    def fail(self, param: str, exc: Exception):
        self.queue[param].append(exc)

    def missing_reason(self):
        return self.missing

    def read(self, param):
        self.calls.append(param)
        item = self.queue[param].pop(0)
        if isinstance(item, Exception):
            raise item
        return item


def make_reader(source, clock=None, **cfg):
    clock = clock or FakeClock()
    return DoaReader(source, Config(**cfg), clock=clock, wall=lambda: clock() + 1.7e9)


def run_beats(reader, clock, source, angles, dt=0.15):
    """Queue and run one voiced beat per angle, dt apart."""
    for a in angles:
        source.push(a)
        reader.run_once()
        clock.advance(dt)


FAKE_TOOL = """#!/bin/sh
printf '%s\\n' "$#:$*" >> "{log}"
case "$1" in
  AUDIO_MGR_SELECTED_AZIMUTHS) echo "AUDIO_MGR_SELECTED_AZIMUTHS 1.5707963 nan" ;;
  AEC_SPENERGY_VALUES) echo "AEC_SPENERGY_VALUES 0 0.004 0.001 0" ;;
  *) exit 3 ;;
esac
"""


@pytest.fixture
def fake_tool(tmp_path: Path):
    """Factory: write an executable fake host tool in a directory whose name
    has a space; returns (tool_path, argv_log_path)."""
    def make() -> tuple[Path, Path]:
        d = tmp_path / "dir with space"
        d.mkdir(exist_ok=True)
        tool, log = d / "xvf_host", d / "argv.log"
        tool.write_text(FAKE_TOOL.format(log=log))
        tool.chmod(tool.stat().st_mode | stat.S_IXUSR)
        return tool, log
    return make


def logged_argvs(log: Path) -> list[str]:
    return log.read_text().splitlines() if log.exists() else []
