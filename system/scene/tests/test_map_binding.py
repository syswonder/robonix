# SPDX-License-Identifier: MulanPSL-2.0
"""Unit tests for Scene map binding and the lifecycle probe."""
import ast
import os
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from scene_service.map_binding import (  # noqa: E402
    MapBinding,
    choose_map_binding,
    read_latched_lifecycle,
)


def test_broadcast_wins_over_config_and_env():
    b = choose_map_binding(
        {"map_id": "lab_a", "mode": "localization", "generation": 4},
        "cfg_map", "env_map",
    )
    assert b == MapBinding(
        map_id="lab_a", source="lifecycle", mode="localization", generation=4
    )
    print("  [PASS] test_broadcast_wins_over_config_and_env")


def test_empty_broadcast_map_id_falls_through():
    # mapping running ephemeral broadcasts map_id="" — that is "no named
    # identity", static levers must win.
    b = choose_map_binding({"map_id": "", "mode": "mapping", "generation": 1},
                           "cfg_map", "env_map")
    assert (b.map_id, b.source) == ("cfg_map", "config")
    print("  [PASS] test_empty_broadcast_map_id_falls_through")


def test_config_beats_env_then_env_then_default():
    assert choose_map_binding(None, "cfg_map", "env_map").source == "config"
    b = choose_map_binding(None, None, "env_map")
    assert (b.map_id, b.source) == ("env_map", "env")
    b = choose_map_binding(None, None, None)
    assert (b.map_id, b.source) == ("default", "default")
    # static sources carry no generation — the runtime watcher treats
    # None as "match any generation" until P3 tightens this.
    assert b.generation is None
    print("  [PASS] test_config_beats_env_then_env_then_default")


def test_probe_uses_the_first_subscription_sample():
    channel = Mock()
    first = SimpleNamespace(map_id="lab", mode="localization", generation=4)
    second = SimpleNamespace(map_id="other", mode="mapping", generation=5)
    channel.subscribe.side_effect = lambda receive, *, qos: (receive(first), receive(second))
    assert read_latched_lifecycle(channel, timeout_s=0) == {
        "map_id": "lab", "mode": "localization", "generation": 4,
    }


def test_probe_degrades_to_none_without_publisher():
    channel = Mock()
    assert read_latched_lifecycle(channel, timeout_s=0) is None
    channel.subscribe.assert_called_once()


def test_ephemeral_mapping_warnings_guide_save_then_localization():
    """Both empty-map lifecycle warnings must describe the supported UI flow."""
    service_path = (
        Path(__file__).resolve().parents[1] / "scene_service" / "service.py"
    )
    module = ast.parse(service_path.read_text(encoding="utf-8"))
    messages = [
        ast.literal_eval(node.args[0])
        for node in ast.walk(module)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "warning"
        and node.args
        and isinstance(node.args[0], ast.Constant)
        and isinstance(node.args[0].value, str)
        and "mapping broadcasts an EPHEMERAL session" in node.args[0].value
    ]
    assert len(messages) == 2
    for message in messages:
        assert "Save the current mapping session as %r first" in message
        assert "Load that saved map or restart in localization mode" in message
        assert "config.map_id" not in message
    print("  [PASS] test_ephemeral_mapping_warnings_guide_save_then_localization")


if __name__ == "__main__":
    test_broadcast_wins_over_config_and_env()
    test_empty_broadcast_map_id_falls_through()
    test_config_beats_env_then_env_then_default()
    test_probe_uses_the_first_subscription_sample()
    test_probe_degrades_to_none_without_publisher()
    test_ephemeral_mapping_warnings_guide_save_then_localization()
    print("test_map_binding: all tests passed")
