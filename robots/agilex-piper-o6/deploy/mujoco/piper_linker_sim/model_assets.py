"""Locate the MuJoCo model tree prepared from the pinned Hub scene asset."""

from __future__ import annotations

import os
from pathlib import Path

SOURCE_ROOT = Path(__file__).resolve().parent
DEFAULT_MODEL_ROOT = SOURCE_ROOT.parent / "rbnx-build" / "assets" / "mujoco"


def model_root() -> Path:
    """Return the directory containing scene.xml and the downloaded mesh tree."""
    configured = os.environ.get("PIPER_MUJOCO_MODEL_DIR")
    return Path(configured).expanduser().resolve() if configured else DEFAULT_MODEL_ROOT
