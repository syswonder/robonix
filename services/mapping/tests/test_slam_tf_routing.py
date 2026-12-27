# SPDX-License-Identifier: MulanPSL-2.0
"""Keep the scan gate and mapper on the same TF route."""
import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

path = Path(__file__).resolve().parents[1] / "launch/slam_toolbox_2d.launch.py"
spec = importlib.util.spec_from_file_location("mapping_tf_launch", path)
mapping = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mapping)


@pytest.mark.parametrize("mode,graph,regional,direct", [
    ("mapping", "", "false", True),
    ("mapping", "/saved/posegraph", "false", False),
    ("mapping", "/checkpoint/posegraph", "true", False),
    ("mapping", "", "true", False),
    ("localization", "", "false", False),
])
def test_tf_route(monkeypatch, mode, graph, regional, direct):
    context = LaunchContext()
    for action in mapping.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(
        map_mode=mode, map_file_name=graph, regional_rebuild=regional)
    monkeypatch.setattr(mapping, "mapping_executable", lambda: "mapper")
    monkeypatch.setattr(mapping, "mapping_process_environment", lambda *_: {})
    monkeypatch.setattr(mapping, "ExecuteProcess", lambda **kw: kw)
    monkeypatch.setattr(mapping, "Node", lambda **kw: kw)
    gate, mapper, *_ = mapping._launch_setup(context)
    assert ("direct_tf:=true" in gate["cmd"]) == direct
    if graph:
        assert f"map_file_name:={graph}" in gate["cmd"]
    remaps = dict(mapper["remappings"])
    assert remaps.get("/tf", "/tf") == ("/tf" if direct else "/slam_toolbox/internal_tf")
    assert remaps["/map"] == "/slam_toolbox/map"
    assert mapper["parameters"][0]["scan_topic"] == "/slam_toolbox/input_scan"
