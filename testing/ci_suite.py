#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Share a 120-minute execution budget across suite steps, excluding GPU waits."""

import os
from pathlib import Path
import subprocess
import sys
import time


def run(script, limit=7200):
    state = Path(os.environ["RUNNER_TEMP"]) / "robonix-ci-suite-seconds"
    elapsed = float(state.read_text())
    remaining = 7200 - elapsed
    if remaining <= 0:
        print("::error::The suite exhausted its 120-minute execution budget", flush=True)
        return 124
    started = time.monotonic()
    try:
        result = subprocess.run([
            "timeout", "--signal=TERM", "--kill-after=30s", f"{min(remaining, limit)}s",
            "bash", "--noprofile", "--norc", "-e", "-o", "pipefail", script,
        ])
        return result.returncode
    finally:
        state.write_text(str(elapsed + time.monotonic() - started))


if __name__ == "__main__":
    sys.exit(run(sys.argv[1], int(sys.argv[2])))
