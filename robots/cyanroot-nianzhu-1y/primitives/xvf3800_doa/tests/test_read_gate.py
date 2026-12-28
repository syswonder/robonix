# SPDX-License-Identifier: Apache-2.0
"""Read-only gate: only [tool, whitelisted name] ever reaches a process.

A value after the parameter name would make the host tool write the chip's
flash; these cases pin that it can never be sent.
"""
from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest

from conftest import AZ, EN, TOOL_TIMEOUT_S, logged_argvs
from xvf3800_doa import read_gate
from xvf3800_doa.read_gate import GateError, check_argv, run_read
from xvf3800_doa.source import XvfHostSource

PKG = Path(__file__).resolve().parents[1] / "xvf3800_doa"


def test_whitelist_is_exactly_the_two_read_parameters():
    assert set(read_gate.READ_PARAMS.values()) == {
        "AUDIO_MGR_SELECTED_AZIMUTHS", "AEC_SPENERGY_VALUES"}


@pytest.mark.parametrize("param", [AZ, EN])
def test_whitelisted_read_passes(param):
    assert check_argv(["xvf_host", param]) == ["xvf_host", param]


@pytest.mark.parametrize("param", [
    "AUDIO_MGR_MIC_GAIN", "SAVE_CONFIGURATION", "", "audio_mgr_selected_azimuths",
    AZ + " ", " " + EN, AZ + " 0",
])
def test_non_whitelisted_parameter_is_refused(param):
    with pytest.raises(GateError):
        check_argv(["xvf_host", param])


@pytest.mark.parametrize("argv", [
    ["xvf_host", AZ, "0"],
    ["xvf_host", EN, "1", "2", "3", "4"],
    ["xvf_host", AZ, ""],
    ["xvf_host"],
    [],
    ["", AZ],
])
def test_any_value_or_wrong_shape_is_refused(argv):
    with pytest.raises(GateError):
        check_argv(argv)


def test_refused_read_never_starts_a_process(monkeypatch):
    started = []
    monkeypatch.setattr(subprocess, "run", lambda *a, **k: started.append(a))
    for param in ("AUDIO_MGR_MIC_GAIN", AZ + " 1"):
        with pytest.raises(GateError):
            run_read("xvf_host", param, 1.0)
    assert started == []


def test_run_read_passes_exactly_two_items(monkeypatch):
    seen = []

    def fake_run(argv, **kwargs):
        seen.append(list(argv))
        return subprocess.CompletedProcess(argv, 0, stdout=f"{argv[1]} 0.5 nan\n", stderr="")

    monkeypatch.setattr(subprocess, "run", fake_run)
    run_read("/opt/x/xvf_host", AZ, 1.0)
    run_read("/opt/x/xvf_host", EN, 1.0)
    assert seen == [["/opt/x/xvf_host", AZ], ["/opt/x/xvf_host", EN]]


def test_real_process_sees_one_argument_per_read(fake_tool):
    tool, log = fake_tool()
    src = XvfHostSource(str(tool), timeout_s=TOOL_TIMEOUT_S)
    assert src.read(AZ) == pytest.approx([1.5707963, float("nan")], nan_ok=True)
    assert src.read(EN) == [0.0, 0.004, 0.001, 0.0]
    assert logged_argvs(log) == [f"1:{AZ}", f"1:{EN}"]


def test_only_read_gate_launches_processes():
    launchers = re.compile(
        r"subprocess\.(run|Popen|call|check_call|check_output|getoutput)\b"
        r"|os\.(system|popen|exec\w*|spawn\w*|posix_spawn\w*)\b")
    users = {p.name for p in PKG.glob("*.py") if launchers.search(p.read_text())}
    assert users == {"read_gate.py"}
    gate_src = (PKG / "read_gate.py").read_text()
    assert gate_src.count("subprocess.run(") == 1
    assert "argv = check_argv([tool, param])" in gate_src
