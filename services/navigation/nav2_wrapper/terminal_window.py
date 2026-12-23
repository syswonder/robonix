"""Derive the guard's terminal rotation window from the effective Nav2 params.

The terminal window must track the deployed controller rather than a copied
constant: DWB's RotateToGoal critic latches in-place final-yaw rotation once
the robot is inside the plugin-level xy_goal_tolerance, and controllers
without that critic rotate to the goal heading inside the goal checker's
live xy tolerance instead (RPP pulls it from GoalChecker::getTolerances
every cycle). Copying the number into the guard let the two drift apart, so
path-alignment turns before Nav2's own rotating stage were mislabelled as
terminal rotation and cancelled.
"""

from __future__ import annotations

import math
from pathlib import Path

# Nav2's upstream declared default in every branch this deployment could run
# (galactic, humble, main): the DWB RotateToGoal critic's
# <plugin>.xy_goal_tolerance, the goal checker's xy_goal_tolerance, and RPP's
# initial goal_dist_tol_ are all 0.25. Used only when the value cannot be
# derived from the effective params.
FALLBACK_TERMINAL_XY_M = 0.25

DWB_PLUGIN_TYPE = "dwb_core::DWBLocalPlanner"


def _positive_number(value) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    if not math.isfinite(value) or value <= 0.0:
        return None
    return value


def _leaf(ros_params: dict, name: str, leaf: str) -> float | None:
    """Read ``<name>.<leaf>`` in either params-YAML layout.

    ROS 2 params files may spell plugin parameters as dotted flat keys
    (``FollowPath.xy_goal_tolerance``) or nest the mapping under the plugin
    name; rcl flattens the latter into the same dotted parameter at runtime.
    """
    value = _positive_number(ros_params.get(f"{name}.{leaf}"))
    if value is not None:
        return value
    nested = ros_params.get(name)
    if isinstance(nested, dict):
        return _positive_number(nested.get(leaf))
    return None


def _plugin_type(ros_params: dict, name: str) -> str:
    block = ros_params.get(name)
    if isinstance(block, dict):
        plugin = block.get("plugin")
        if isinstance(plugin, str):
            return plugin
    plugin = ros_params.get(f"{name}.plugin")
    if isinstance(plugin, str):
        return plugin
    return ""


def _string_list(value) -> list[str]:
    if isinstance(value, list) and all(isinstance(item, str) for item in value):
        return value
    return []


def resolve_terminal_window(params) -> float | None:
    """Terminal window in metres from a loaded nav2 params dict, or None."""
    if not isinstance(params, dict):
        return None
    node = params.get("controller_server")
    ros_params = node.get("ros__parameters") if isinstance(node, dict) else None
    if not isinstance(ros_params, dict):
        return None
    # DWB: upstream's RotateToGoalCritic reads the plugin-level parameter —
    # searchAndGetParam(node, <plugin>.xy_goal_tolerance, 0.25), a plain
    # declare+get with that default — and latches its rotating phase inside
    # the radius. The critic-specific
    # <plugin>.RotateToGoal.xy_goal_tolerance key exists in no nav2 branch
    # (galactic, humble and main all read the parent), so it must be ignored
    # rather than preferred: reading it re-opens the mislabelling whenever a
    # stale YAML key exceeds the real latch radius.
    for name in _string_list(ros_params.get("controller_plugins")):
        if _plugin_type(ros_params, name) != DWB_PLUGIN_TYPE:
            continue
        value = _leaf(ros_params, name, "xy_goal_tolerance")
        return value if value is not None else FALLBACK_TERMINAL_XY_M
    # Controllers without the RotateToGoal critic (e.g. regulated pure
    # pursuit) rotate to the goal heading inside the goal checker's live xy
    # tolerance: RPP's computeVelocityCommands copies it from
    # GoalChecker::getTolerances every cycle.
    for name in _string_list(ros_params.get("goal_checker_plugins")):
        value = _leaf(ros_params, name, "xy_goal_tolerance")
        if value is not None:
            return value
    return None


def resolve_terminal_window_file(params_file) -> float | None:
    """Same resolution from a params YAML path; unreadable input yields None.

    Malformed YAML (yaml.YAMLError) counts as unreadable: the file may be the
    deployment's own params, and a bad file must degrade to the fallback
    window rather than crash the spawn.
    """
    try:
        import yaml
    except ImportError:
        return None
    try:
        params = yaml.safe_load(Path(params_file).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError, yaml.YAMLError):
        return None
    return resolve_terminal_window(params)


def terminal_window_for_guard(configured, params_file) -> tuple[float, str]:
    """Resolve the guard terminal window and where it came from.

    Precedence: an explicit positive config value wins (a present but invalid
    value fails rather than being silently ignored), then the effective nav2
    params, then the Nav2 upstream default.
    """
    configured_value = _positive_number(configured)
    if configured is not None and configured_value is None:
        raise ValueError("guard_terminal_xy_m must be a positive number")
    if configured_value is not None:
        return configured_value, "config"
    derived = resolve_terminal_window_file(params_file)
    if derived is not None:
        return derived, "nav2"
    return FALLBACK_TERMINAL_XY_M, "fallback"
