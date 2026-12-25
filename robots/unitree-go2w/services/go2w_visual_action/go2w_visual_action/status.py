# SPDX-License-Identifier: MulanPSL-2.0
"""Publish GUI snapshots without sharing a predictable temporary filename."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time


def publish_status(path, status):
    target = Path(path)
    try:
        with TemporaryDirectory(dir=target.parent) as folder:
            snapshot = Path(folder) / target.name
            snapshot.write_text(json.dumps({**status, "time": time.time()}, ensure_ascii=False),
                                encoding="utf-8")
            snapshot.replace(target)
    except (OSError, TypeError, ValueError):
        # Display-only snapshots must not interrupt a stop request.
        pass
