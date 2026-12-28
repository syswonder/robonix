# SPDX-License-Identifier: MulanPSL-2.0
"""explore_rbnx atlas bridge — Capability + contract-typed MCP tools.

Tools are typed against the codegen Request/Response dataclasses for the
explore/srv/* contracts (Explore, GetExploreStatus, CancelExplore). The
JSON Schema each MCP tool advertises to the LLM is derived from those
classes via explore.mcp's introspection — no hand-written schemas.
"""
from __future__ import annotations

import asyncio
import logging
import time

from robonix_api import ATLAS, Skill, Ok, Err, Deferred

from .controller import ExploreController

logging.basicConfig(level=logging.INFO,
                    format="[explore] %(levelname)s %(message)s")
log = logging.getLogger("explore_rbnx")

explore_skill = Skill(id="explore", namespace="robonix/skill/explore")
ctrl: ExploreController | None = None

# Atlas-resolved inputs the skill consumes. Hard-fail if any required
# input isn't atlas-resolvable: the packaging-spec rule is "no hardcoded
# fallback for cross-package topics", and a skill that can't find its
# dependencies should not pretend to work.
REQUIRED_INPUTS = {
    # (contract_id, transport) — transport must be a concrete enum, not
    # "unspecified", so atlas can return a usable endpoint string. The
    # nav contracts are mode=rpc and simple_nav exposes them as MCP tools
    # (see robots/pal-tiago/deploy/webots/services/simple_nav/package_manifest.yaml header).
    "map_topic":     ("robonix/service/map/occupancy_grid", "ros2"),
    "nav_navigate":  ("robonix/service/navigation/navigate", "mcp"),
    "nav_status":    ("robonix/service/navigation/navigate/status", "mcp"),
    "nav_cancel":    ("robonix/service/navigation/navigate/cancel", "mcp"),
}

# Optional: Scene's objects from the camera mark tables the lidar sees
# through. Without Scene, exploration runs on the map alone.
OPTIONAL_INPUTS = {
    "scene_objects": ("robonix/system/scene/list_objects", "mcp"),
    # The robot's size. Without Soma, frontier.ROBOT_RADIUS_M is used.
    "soma_footprint": ("robonix/system/soma/footprint", "grpc"),
    # Navigation's global costmap: table tops the head camera saw, which
    # the lidar's map lacks. Without it goals are placed on the map alone.
    "costmap": ("robonix/service/navigation/costmap", "ros2"),
    # Nav2's session speed limit is set before every goal and restored when
    # each navigation run ends.
    "nav_get_speed_limit": ("robonix/service/navigation/get_speed_limit", "mcp"),
    "nav_set_speed_limit": ("robonix/service/navigation/set_speed_limit", "mcp"),
}


def robot_radius_from_soma(endpoint: str | None) -> float | None:
    """Clearance radius from Soma's footprint, or None to use the default."""
    if not endpoint:
        log.warning("no Soma footprint on atlas; using the default robot "
                    "radius")
        return None
    from explore_skill.soma import fetch_robot_radius
    try:
        radius = fetch_robot_radius(endpoint)
    except Exception as e:  # noqa: BLE001
        log.warning("Soma footprint unusable (%s); using the default robot "
                    "radius", e)
        return None
    log.info("robot radius from Soma footprint: %.3f m", radius)
    return radius


def resolve_optional_inputs() -> dict[str, str]:
    """One attempt each, no waiting and no raising."""
    resolved: dict[str, str] = {}
    for key, (cid, transport) in OPTIONAL_INPUTS.items():
        try:
            cap_view = ATLAS.find_unique_capability(
                contract_id=cid, transport=transport,
            )
            ch = explore_skill.connect_capability(cap_view, cid, transport)
        except Exception:  # noqa: BLE001
            log.info("optional input %s not on atlas; continuing without it",
                     cid)
            continue
        ep = ch.endpoint
        if ep:
            # Held open with the required inputs, see _input_channels.
            _input_channels.append(ch)
            resolved[key] = ep
            log.info("resolved optional %s [%s] → %s", cid, transport, ep)
        else:
            ch.close()
    return resolved


# Channels to the inputs the controller uses while the skill is ACTIVE. They
# stay open until CMD_DEACTIVATE: they are how Atlas knows explore depends on
# map and navigation, so a fault there can be traced to explore.
_input_channels: list = []


def _close_inputs() -> None:
    for ch in _input_channels:
        ch.close()
    _input_channels.clear()


def resolve_inputs(deadline_s: float = 60.0) -> dict[str, str]:
    resolved: dict[str, str] = {}
    deadline = time.time() + deadline_s
    while time.time() < deadline:
        for key, (cid, transport) in REQUIRED_INPUTS.items():
            if key in resolved:
                continue
            try:
                cap_view = ATLAS.find_unique_capability(
                    contract_id=cid, transport=transport,
                )
                ch = explore_skill.connect_capability(cap_view, cid, transport)
            except Exception:  # noqa: BLE001
                continue
            ep = ch.endpoint
            if ep:
                _input_channels.append(ch)
                resolved[key] = ep
                log.info("resolved %s [%s] → %s", cid, transport, ep)
            else:
                ch.close()
        if len(resolved) == len(REQUIRED_INPUTS):
            return resolved
        time.sleep(2.0)
    _close_inputs()
    missing = [k for k in REQUIRED_INPUTS if k not in resolved]
    raise RuntimeError(
        f"explore skill cannot find dependencies on atlas: missing "
        f"{[REQUIRED_INPUTS[k][0] for k in missing]}. The skill needs a "
        f"running mapping service (occupancy_grid) and navigation service "
        f"(navigate with status/cancel) before it can start. There is "
        f"intentionally no hardcoded fallback — packaging-spec invariant #1."
    )


# ── MCP tools (typed against codegen Request/Response) ──────────────────────
from explore_mcp import (  # noqa: E402
    Explore_Request, Explore_Response,
    GetExploreStatus_Request, GetExploreStatus_Response,
    CancelExplore_Request, CancelExplore_Response,
)


# Map the controller's internal lifecycle words to the canonical async-status
# state names the executor's poller understands (parse_state_name). The
# executor treats unknown values as RUNNING, so the terminal words MUST map:
# without this, `done`/`error` never reached SUCCEEDED/FAILED and the executor
# polled forever.
_CANON_STATE = {
    "idle": "PENDING",
    "exploring": "RUNNING",
    "running": "RUNNING",
    "done": "SUCCEEDED",
    "succeeded": "SUCCEEDED",
    "timeout": "TIMEOUT",
    "canceled": "CANCELED",
    "cancelled": "CANCELED",
    "error": "FAILED",
    "failed": "FAILED",
}


def _canonical_state(state: str) -> str:
    return _CANON_STATE.get(str(state).lower(), str(state).upper())


@explore_skill.mcp("robonix/skill/explore/explore")
def explore(req: Explore_Request) -> Explore_Response:
    """Start an autonomous exploration task. Returns a run_id; poll
    status() with that run_id to track."""
    if ctrl is None:
        raise RuntimeError("controller not initialized")
    try:
        handle = ctrl.start(area_hint=req.area_hint,
                            timeout_s=float(req.timeout_s),
                            max_speed_m_s=float(req.max_speed_m_s))
        return Explore_Response(accepted=True, run_id=handle.task_id,
                                message=handle.detail)
    except RuntimeError as e:
        return Explore_Response(accepted=False, run_id="", message=str(e))


@explore_skill.mcp("robonix/skill/explore/explore/status")
def status(req: GetExploreStatus_Request) -> GetExploreStatus_Response:
    """Poll progress of a running exploration task. Empty run_id = most recent."""
    if ctrl is None:
        raise RuntimeError("controller not initialized")
    s = ctrl.status(req.run_id or None)
    if s is None:
        return GetExploreStatus_Response(
            known=False, state="PENDING", area_m2=0.0, frontiers_left=0,
            elapsed_s=0.0, eta_s=-1.0, detail="no task with that id",
        )
    return GetExploreStatus_Response(
        known=True,
        state=_canonical_state(s.get("state", "unknown")),
        area_m2=float(s.get("area_m2", 0.0)),
        frontiers_left=int(s.get("frontiers_left", 0)),
        elapsed_s=float(s.get("elapsed_s", 0.0)),
        eta_s=float(s.get("eta_s", -1.0)),
        detail=str(s.get("detail", "")),
    )


@explore_skill.mcp("robonix/skill/explore/explore/cancel")
async def cancel(req: CancelExplore_Request) -> CancelExplore_Response:
    """Abort the active exploration. Idempotent."""
    if ctrl is None:
        raise RuntimeError("controller not initialized")
    ok, msg = await asyncio.to_thread(ctrl.cancel, req.run_id or None)
    return CancelExplore_Response(ok=ok, message=msg)


# ── lifecycle ────────────────────────────────────────────────────────────────
# Skills split init from activate: rbnx boot calls Driver(CMD_INIT) on
# every package and stops there for skills (state = INITIALIZED). The
# executor sends Driver(CMD_ACTIVATE) just-in-time on the first MCP
# call, which is when the skill actually allocates hot resources (ROS
# subs, frontier loop, …). See docs/cap-lifecycle.md for the full FSM.
# Package config, read at CMD_INIT and used when the controller is built.
_config: dict = {}


@explore_skill.on_init
def init(cfg):
    """CMD_INIT: light. The state machine wants every cap to reach
    INITIALIZED at boot time even if its upstream peers are still warming
    up — so we deliberately don't query atlas for nav / map here. The
    config is checked here, so a bad value fails at boot rather than on
    the first request."""
    from explore_skill.strategies import DEFAULT_STRATEGY, config_problem
    _config.clear()
    _config.update(cfg or {})
    problem = config_problem(_config)
    if problem:
        return Err(problem)
    log.info("CMD_INIT ok (strategy=%s)", _config.get("strategy") or DEFAULT_STRATEGY)
    return Ok()


@explore_skill.on_activate
def activate():
    """CMD_ACTIVATE: heavy. Resolve the upstream contracts NOW (executor
    only sends CMD_ACTIVATE when there's actually a request to satisfy,
    by which point map / nav should be ACTIVE), then build the
    ExploreController and start the rclpy thread. Idempotent on re-entry."""
    global ctrl
    if ctrl is not None:
        log.info("CMD_ACTIVATE — already runnable, no-op")
        return Ok()
    inputs = resolve_inputs()
    optional = resolve_optional_inputs()
    log.info("dependencies resolved: %s (optional: %s)",
             list(inputs.keys()), list(optional.keys()) or "none")
    try:
        ctrl = ExploreController(
            map_topic=inputs["map_topic"],
            nav_navigate_endpoint=inputs["nav_navigate"],
            nav_status_endpoint=inputs["nav_status"],
            nav_cancel_endpoint=inputs["nav_cancel"],
            nav_get_speed_limit_endpoint=optional.get("nav_get_speed_limit"),
            nav_set_speed_limit_endpoint=optional.get("nav_set_speed_limit"),
            scene_objects_endpoint=optional.get("scene_objects"),
            strategy=_config.get("strategy"),
            mrtsp=_config.get("mrtsp"),
            costmap_topic=optional.get("costmap"),
            robot_radius_m=robot_radius_from_soma(
                optional.get("soma_footprint")),
        )
        ctrl.start_runtime()
    except Exception:
        ctrl = None
        _close_inputs()
        raise
    log.info("CMD_ACTIVATE ok — controller running")
    return Ok()


@explore_skill.on_deactivate
def deactivate():
    """CMD_DEACTIVATE: stop the rclpy thread + drop the controller. Safe
    to call repeatedly; the second call is a no-op. Executor's eviction
    policy fires this when the skill has been idle long enough."""
    global ctrl
    if ctrl is None:
        return Ok()
    try:
        ctrl.stop_runtime()
    finally:
        ctrl = None
        _close_inputs()
    log.info("CMD_DEACTIVATE ok — controller stopped")
    return Ok()


def main() -> int:
    explore_skill.run()
    if ctrl is not None:
        ctrl.stop_runtime()
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(main())
