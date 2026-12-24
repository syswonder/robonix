# SPDX-License-Identifier: Apache-2.0
"""Read-only gate for the XMOS host tool.

The host tool writes a chip parameter (persisted in the chip's flash) whenever
a value follows the parameter name on its command line. This module is the only
place in the package that launches a process, and it only ever launches
``[tool, NAME]`` with NAME taken from ``READ_PARAMS``. Anything else raises
``GateError`` before a process is spawned.
"""
from __future__ import annotations

import subprocess

# The only parameters this package may read. Keys are the roles the reader
# uses; values are the exact host-tool parameter names.
READ_PARAMS = {
    "azimuth": "AUDIO_MGR_SELECTED_AZIMUTHS",
    "energy": "AEC_SPENERGY_VALUES",
}


class GateError(ValueError):
    """A command was refused because it is not a whitelisted read."""


def check_argv(argv) -> list[str]:
    """Return argv unchanged if it is exactly ``[tool, <whitelisted name>]``."""
    argv = list(argv)
    if len(argv) != 2:
        raise GateError(f"refused: expected [tool, PARAM], got {len(argv)} items")
    tool, param = argv
    if not isinstance(tool, str) or not tool or not isinstance(param, str):
        raise GateError("refused: tool path and parameter must be non-empty strings")
    if param not in READ_PARAMS.values():
        raise GateError(f"refused: {param!r} is not a whitelisted read parameter")
    return argv


def run_read(tool: str, param: str, timeout_s: float) -> str:
    """Run one whitelisted read and return its stdout.

    Raises GateError (refused), OSError (cannot launch),
    subprocess.TimeoutExpired, or RuntimeError (non-zero exit).
    """
    argv = check_argv([tool, param])
    proc = subprocess.run(
        argv,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        timeout=timeout_s,
        check=False,
    )
    if proc.returncode != 0:
        lines = (proc.stderr or proc.stdout or "").strip().splitlines()
        first = lines[0][:120] if lines else ""
        raise RuntimeError(f"{param} exited {proc.returncode}: {first}")
    return proc.stdout
