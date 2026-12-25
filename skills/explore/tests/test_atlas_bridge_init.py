# SPDX-License-Identifier: MulanPSL-2.0
"""Verify atlas_bridge.on_activate passes only kwargs accepted by ExploreController.__init__."""
import ast
import inspect
from pathlib import Path

from explore_skill.controller import ExploreController


def test_atlas_bridge_controller_kwargs_match_init_signature():
    bridge_path = Path(__file__).resolve().parents[1] / "explore_skill" / "atlas_bridge.py"
    tree = ast.parse(bridge_path.read_text(encoding="utf-8"))
    sig = inspect.signature(ExploreController.__init__)
    accepted = set(sig.parameters) - {"self"}
    calls = [
        node for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "ExploreController"
    ]
    assert calls, "expected ExploreController(...) call in atlas_bridge.py"
    for call in calls:
        passed = {kw.arg for kw in call.keywords if kw.arg is not None}
        unexpected = passed - accepted
        assert not unexpected, f"unexpected ExploreController kwargs: {sorted(unexpected)}"
