# SPDX-License-Identifier: Apache-2.0
"""Where readings come from: the XMOS host tool, or a fake chip.

Every source exposes ``missing_reason() -> str | None`` (cheap; None when the
source can be read now) and ``read(param) -> list[float]`` (raises SourceError).
"""
from __future__ import annotations

import math
import shutil
import subprocess
import time

from . import read_gate
from .angles import wrap360
from .config import READ_TIMEOUT_S, Config


class SourceError(RuntimeError):
    """One read failed; the reader decides what that costs."""


def parse_values(output: str, param: str) -> list[float]:
    """Parse ``NAME v1 v2 ...`` from host-tool output. ``nan`` is a value."""
    for line in output.splitlines():
        tokens = line.split()
        if tokens and tokens[0] == param:
            try:
                return [float(t) for t in tokens[1:]]
            except ValueError:
                raise SourceError(f"{param}: unparsable value in {line[:80]!r}") from None
    raise SourceError(f"{param}: no '{param} ...' line in tool output")


class XvfHostSource:
    """Reads the chip through the user-supplied XMOS host tool."""

    def __init__(self, path: str, timeout_s: float = READ_TIMEOUT_S,
                 runner=read_gate.run_read):
        self.path = path
        self._timeout_s = timeout_s
        self._runner = runner

    def missing_reason(self) -> str | None:
        if shutil.which(self.path) is None:
            return f"xvf_host not found or not executable: {self.path}"
        return None

    def read(self, param: str) -> list[float]:
        tool = shutil.which(self.path) or self.path
        try:
            output = self._runner(tool, param, self._timeout_s)
        except (OSError, subprocess.TimeoutExpired, RuntimeError) as exc:
            raise SourceError(str(exc)) from None
        return parse_values(output, param)


class FakeSource:
    """Fake chip for tests and software rigs.

    mode ``fixed``: a talker held at ``azimuth_deg``.
    mode ``sweep``: a talker walking round at SWEEP_DPS from ``azimuth_deg``.
    mode ``silent``: nobody talking (azimuth NaN, zero energy).
    """

    SWEEP_DPS = 45.0
    VOICE_ENERGY = [0.0, 2.5e-3, 0.0, 0.0]

    def __init__(self, mode: str, azimuth_deg: float = 90.0, clock=time.monotonic):
        if mode not in ("fixed", "sweep", "silent"):
            raise ValueError(f"unknown fake mode {mode!r}")
        self.mode = mode
        self._azimuth_deg = azimuth_deg
        self._clock = clock
        self._t0 = clock()

    def missing_reason(self) -> str | None:
        return None

    def read(self, param: str) -> list[float]:
        read_gate.check_argv(["fake", param])  # same gate as the real tool
        if param == read_gate.READ_PARAMS["azimuth"]:
            if self.mode == "silent":
                return [math.nan, math.nan]
            deg = self._azimuth_deg
            if self.mode == "sweep":
                deg += self.SWEEP_DPS * (self._clock() - self._t0)
            return [math.radians(wrap360(deg)), math.nan]
        if self.mode == "silent":
            return [0.0, 0.0, 0.0, 0.0]
        return list(self.VOICE_ENERGY)


def make_source(cfg: Config):
    if cfg.source == "xvf_host":
        return XvfHostSource(cfg.xvf_host_path)
    return FakeSource(cfg.source.removeprefix("fake_"), cfg.fake_azimuth_deg)
