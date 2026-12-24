"""Load pinned official SDK modules installed by scripts/fetch_sdk.py."""
from pathlib import Path

__path__ = [str(Path(__file__).resolve().parents[2] / "rbnx-build/sdk")]
