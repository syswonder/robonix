# SPDX-License-Identifier: MulanPSL-2.0
"""FastMCP tool definitions for read-only Scene queries."""
from __future__ import annotations

import asyncio
import json
import logging
import math
import os
import time
from difflib import SequenceMatcher
from typing import TYPE_CHECKING

from .state import ObjectRegistry, SceneObject

if TYPE_CHECKING:  # pragma: no cover
    from .object_mutations import ObjectMutationCoordinator
from .scene_graph.store import SceneGraphStore
from .scene_graph.types import SceneGraphSnapshot
from .geometry import point_in_polygon, polygon_centroid
from .goal_planner import object_goal, room_goal, room_yaw_candidates
from .robot_geometry import RobotGeometryState

if TYPE_CHECKING:
    from .annotations import Annotation, AnnotationStore

# Resolved at import time. PYTHONPATH is set by package_manifest.yaml's
# `start:` block to include rbnx-build/codegen/{proto_gen,robonix_mcp_types}.
import semantic_map_mcp  # type: ignore
from outdoor_semantics_mcp import (
    ListOutdoorTargets_Request, ListOutdoorTargets_Response, OutdoorTarget,
    ResolveOutdoorTarget_Request, ResolveOutdoorTarget_Response,
)
from semantic_map_mcp import (  # type: ignore
    GoalNear_Request,
    GoalNear_Response,
    GoalRegion_Request,
    GoalRegion_Response,
    GoalRoom_Request,
    GoalRoom_Response,
    GetObjectContext_Request,
    GetObjectContext_Response,
    GetRobotContext_Request,
    GetRobotContext_Response,
    GetSceneGraph_Request,
    GetSceneGraph_Response,
    DeleteObject_Request,
    DeleteObject_Response,
    FlushObjects_Request,
    FlushObjects_Response,
    ListObjects_Request,
    ListObjects_Response,
    UpdateObjectGeometry_Request,
    UpdateObjectGeometry_Response,
    UpdateObjectLabel_Request,
    UpdateObjectLabel_Response,
    Find_Request,
    Find_Response,
    ListRegions_Request,
    ListRegions_Response,
    ListRelations_Request,
    ListRelations_Response,
    Object,
    Region,
    SceneAnnotation as SceneAnnotationIDL,
    SceneGraphEdge as SceneGraphEdgeIDL,
    SceneGraphNode as SceneGraphNodeIDL,
)

from . import find as find_impl

from mcp.server.fastmcp import FastMCP
from mcp.server.transport_security import TransportSecuritySettings
from robonix_api import mcp_contract
from robonix_api.capability import (
    mcp_loopback_allowed_hosts,
    provider_bind_host,
)

log = logging.getLogger(__name__)


_REGISTRY: ObjectRegistry | None = None
_MAP_BINDING: dict = {}
_HUB = None  # SubscribersHub, exposes .latest("occupancy_grid") for goal_near BFS
_SG_STORE: SceneGraphStore | None = None
_ANNO_STORE: "AnnotationStore | None" = None
_OBJECT_MUTATIONS: "ObjectMutationCoordinator | None" = None
_ROBOT_GEOMETRY: RobotGeometryState | None = None

# Scene Hook: when list_objects detects visible objects, automatically capture
# the latest RGB frame and POST to memgraph's Scene Hook HTTP endpoint so the
# robot's memory is updated without Pilot involvement. Set MEMGRAPH_HOOK_URL to
# override the memgraph Scene Hook address. Default 127.0.0.1 works when Scene
# runs with --network host or on the same machine as memgraph. For Docker
# without host networking use "http://172.17.0.1:37798" (default bridge
# gateway).
_MEMGRAPH_HOOK_URL = os.environ.get(
    "MEMGRAPH_HOOK_URL",
    "http://127.0.0.1:37798",
)
_SAVE_COOLDOWN_S = 2.0
_last_save_ts: float = 0.0
_last_save_ids: frozenset = frozenset()


async def _try_save_observation(visible_objects: list) -> None:
    """Fire-and-forget: capture RGB frame + save observation to memgraph."""
    global _last_save_ts, _last_save_ids
    t0 = time.time()

    now = t0
    obj_ids = frozenset(o.object_id for o in visible_objects)
    if obj_ids == _last_save_ids and (now - _last_save_ts) < _SAVE_COOLDOWN_S:
        log.debug("scene_hook: throttled (same %d objects, %.1fs ago)",
                  len(obj_ids), now - _last_save_ts)
        return

    labels = [o.label for o in visible_objects if o.label]
    n_objs = len(visible_objects)
    log.info("scene_hook: triggered — %d objects: %s",
             n_objs, ", ".join(labels) if labels else "<none>")

    try:
        if _HUB is None or not _HUB.has("rgb"):
            log.info("scene_hook: skip — no rgb subscriber on hub")
            return
        rgb_msg, stamp_unix, seq = _HUB.latest("rgb")
        if rgb_msg is None:
            log.info("scene_hook: skip — no rgb frame yet (hub has slot, seq=0)")
            return

        h, w, enc = rgb_msg.height, rgb_msg.width, rgb_msg.encoding
        frame_age_s = (time.time() - stamp_unix) if stamp_unix > 0 else -1
        log.info("scene_hook: rgb %dx%d %s (seq=%d, age=%.1fs)",
                 w, h, enc, seq, frame_age_s)

        t_encode = time.time()
        import numpy as np

        try:
            import cv2
        except ImportError:
            log.info("scene_hook: skip — cv2 unavailable")
            return

        raw = bytes(rgb_msg.data)
        arr = np.frombuffer(raw, dtype=np.uint8).reshape(h, w, -1)
        if enc == "rgb8":
            arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        ok, jpg = cv2.imencode(".jpg", arr, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            log.warning("scene_hook: cv2.imencode returned False")
            return
        import base64
        jpg_bytes = jpg.tobytes()
        img_b64 = base64.b64encode(jpg_bytes).decode("ascii")
        raw_kb, jpg_kb = len(raw) / 1024, len(jpg_bytes) / 1024
        encode_ms = (time.time() - t_encode) * 1000
        log.info("scene_hook: encoded %dx%d → JPEG %.1f KB (raw %.1f KB, ratio %.0f%%, %dms)",
                 w, h, jpg_kb, raw_kb, 100 * jpg_kb / max(raw_kb, 1), round(encode_ms))

        msg = (
            f"observed {', '.join(labels)} in the scene"
            if labels
            else "observed scene"
        )
        frames = {
            str(o.pose.frame_id or "").strip()
            for o in visible_objects
        }
        if len(frames) != 1 or not next(iter(frames), ""):
            log.warning(
                "scene_hook: skip — spatial snapshot has unknown or mixed frames: %s",
                sorted(frames),
            )
            return
        spatial_frame = next(iter(frames))
        spatial_objects = [
            {
                "obj_id": o.object_id,
                "label": o.label,
                "x": float(o.pose.x),
                "y": float(o.pose.y),
                "z": float(o.pose.z),
            }
            for o in visible_objects
        ]
        payload = {
            "session_id": "scene-auto",
            "plan_id": "scene-auto",
            "log_record": {
                "ts": time.time_ns(),
                "level": "Info",
                "tag": "scene",
                "msg": msg,
            },
            "spatial": {"origin": spatial_frame, "objects": spatial_objects},
            "image_base64": img_b64,
        }
        body_bytes = len(img_b64)  # approximate — base64 dominates

        t_post = time.time()
        import httpx

        log.info("scene_hook: POST → memgraph (%d objects, b64len=%d, body≈%.1f KB)",
                 n_objs, len(img_b64), body_bytes / 1024)
        async with httpx.AsyncClient(timeout=5.0) as client:
            r = await client.post(_MEMGRAPH_HOOK_URL, json=payload)
        post_ms = (time.time() - t_post) * 1000

        if r.status_code >= 400:
            log.warning("scene_hook: ← memgraph %d (%dms): %s",
                        r.status_code, round(post_ms), r.text[:200])
            return

        result = r.json()
        node_id = result.get("node_id", "?")
        _last_save_ts = now
        _last_save_ids = obj_ids
        total_ms = (time.time() - t0) * 1000
        log.info("scene_hook: ← memgraph 200 node=%s (%dms post, %dms total)",
                 node_id, round(post_ms), round(total_ms))
    except Exception:
        total_ms = (time.time() - t0) * 1000
        log.warning("scene_hook: ! exception after %dms", round(total_ms), exc_info=True)


def attach_state(
    *,
    registry: ObjectRegistry,
    hub=None,
    robot_geometry: RobotGeometryState | None = None,
) -> None:
    """Attach live Scene dependencies used by read-only MCP handlers."""
    global _REGISTRY, _HUB, _ROBOT_GEOMETRY
    _REGISTRY = registry
    _HUB = hub
    _ROBOT_GEOMETRY = robot_geometry


def attach_scene_graph_store(store: SceneGraphStore) -> None:
    global _SG_STORE
    _SG_STORE = store


def attach_annotation_store(store: "AnnotationStore | None") -> None:
    global _ANNO_STORE
    _ANNO_STORE = store


def attach_object_mutations(
    coordinator: "ObjectMutationCoordinator | None",
) -> None:
    """Wire the epoch-checked mutation coordinator; the correction tools are
    unavailable (and say so) until service startup provides one.
    """
    global _OBJECT_MUTATIONS
    _OBJECT_MUTATIONS = coordinator



def _registry() -> ObjectRegistry:
    if _REGISTRY is None:
        raise RuntimeError("scene mcp_tools.attach_state was never called")
    return _REGISTRY


def _mutations() -> "ObjectMutationCoordinator":
    if _OBJECT_MUTATIONS is None:
        raise RuntimeError("Scene object mutation coordinator is unavailable")
    return _OBJECT_MUTATIONS


async def _epoch_snapshot() -> tuple[dict, str, int, bool]:
    """Objects with the map epoch they belong to, as the mutation tools see it."""
    registry = _registry()
    if _OBJECT_MUTATIONS is not None:
        return await _OBJECT_MUTATIONS.snapshot_objects()
    return await registry.snapshot(), "", -1, False


def _to_idl(o: SceneObject) -> Object:
    """Project a registry record onto the wire type."""
    frame = str(o.pose.frame_id or o.bbox.frame_id or "")
    return Object(
        id=o.object_id,
        label=o.label,
        x=float(o.pose.x),
        y=float(o.pose.y),
        z=float(o.pose.z),
        yaw=float(o.pose.yaw),
        size_x=float(o.bbox.size_x),
        size_y=float(o.bbox.size_y),
        size_z=float(o.bbox.size_z),
        frame_id=frame,
        observation_count=max(0, int(o.observation_count)),
        last_seen_unix=float(o.last_seen),
    )


def _robot(objects: dict) -> "SceneObject | None":
    """The robot's own record, which the pose feed flags."""
    return next((o for o in objects.values()
                 if not o.missing and o.attributes.get("is_robot")), None)


def _annotation_object_id(a: "Annotation") -> str:
    return f"scene.{a.kind}.{a.annotation_id}"


def _annotation_centroid(a: "Annotation") -> tuple[float, float]:
    return polygon_centroid(getattr(a, "points", []) or [])


def _annotation_to_object(a: "Annotation") -> Object:
    x, y = _annotation_centroid(a)
    # Annotations are polygons, not boxes: extents stay zero and the frame
    # stays empty rather than inventing a metric box the store does not hold.
    return Object(
        id=_annotation_object_id(a),
        label=str(a.name or a.kind),
        x=float(x),
        y=float(y),
        z=0.0,
        yaw=float(a.theta or 0.0),
        size_x=0.0,
        size_y=0.0,
        size_z=0.0,
        frame_id="",
        observation_count=0,
        last_seen_unix=float(a.updated_at or 0.0),
    )


def _find_annotation_target(object_id: str) -> "Annotation | None":
    if _ANNO_STORE is None:
        return None
    # Deprecated: ids handed out before regions were renamed from rooms.
    if object_id.startswith("scene.room."):
        object_id = "scene.region." + object_id[len("scene.room."):]
    for annotation in _ANNO_STORE.list():
        if object_id == _annotation_object_id(annotation):
            return annotation
    return None


def _normalize_region_reference(value: str) -> str:
    return " ".join(str(value or "").strip().casefold().split())


def _reference_forms(value: str) -> set[str]:
    """A reference, plus the same reference with a leading kind word removed.

    "room" stays accepted: people and models say "room 315".
    """
    name = _normalize_region_reference(value)
    forms = {name}
    for prefix in ("region ", "region-", "room ", "room-",
                   "房间 ", "房间"):  # i18n-ok: user region aliases
        if name.startswith(prefix) and name[len(prefix):].strip():
            forms.add(name[len(prefix):].strip())
    return forms


def _resolve_region_target(reference: str) -> tuple["Annotation | None", list["Annotation"]]:
    """Resolve stable ID first, then an exact unique region name/short alias.
    """
    exact = _find_annotation_target(reference)
    if exact is not None and exact.kind == "region":
        return exact, []
    if _ANNO_STORE is None:
        return None, []
    # Both sides are reduced the same way.
    needles = _reference_forms(reference)
    matches = [
        region for region in _ANNO_STORE.list()
        if region.kind == "region" and (needles & _reference_forms(region.name))
    ]
    if len(matches) == 1:
        return matches[0], []
    return None, matches


def _region_id_hint() -> str:
    if _ANNO_STORE is None:
        return "no regions are currently registered"
    regions = [a for a in _ANNO_STORE.list() if a.kind == "region"]
    if not regions:
        return "no regions are currently registered"
    candidates = ", ".join(
        f"{region.name!r} (id={_annotation_object_id(region)})"
        for region in regions[:20]
    )
    suffix = "" if len(regions) <= 20 else f", ... {len(regions) - 20} more"
    return f"available regions: {candidates}{suffix}"


def _object_id_hint(reference: str, objects: list[SceneObject]) -> str:
    if not objects:
        return "no physical objects are currently registered"
    wanted = str(reference).strip().casefold()

    def score(obj: SceneObject) -> float:
        object_id = str(obj.object_id).casefold()
        label = str(obj.label).casefold()
        return max(
            SequenceMatcher(None, wanted, object_id).ratio(),
            SequenceMatcher(None, wanted, label).ratio(),
        )

    nearest = sorted(objects, key=score, reverse=True)[:3]
    candidates = ", ".join(
        f"{obj.label!r} (id={obj.object_id})" for obj in nearest
    )
    return f"did you mean one of: {candidates}"



# Scene installs this FastMCP instance on the provider, so use the same
# validated bind host and allow-list as MCP apps created by the provider.
_mcp_bind_host = provider_bind_host()
_mcp_allowed_hosts = mcp_loopback_allowed_hosts(_mcp_bind_host)
mcp = FastMCP(
    "scene_provider",
    transport_security=TransportSecuritySettings(
        enable_dns_rebinding_protection=bool(_mcp_allowed_hosts),
        allowed_hosts=_mcp_allowed_hosts,
    ),
)


@mcp_contract(mcp, contract_id="robonix/system/scene/list_objects")
async def list_objects(_req: ListObjects_Request) -> ListObjects_Response:
    """Return perceived objects plus compatibility region entries.

    New callers should call list_regions for full region geometry and staleness.
    Use get_scene_graph only when object relationships are needed.
    Contract: robonix/system/scene/list_objects."""
    objs, map_id, generation, generation_supported = await _epoch_snapshot()
    visible = [o for o in objs.values() if not o.missing]
    objects = [_to_idl(o) for o in visible]
    if _ANNO_STORE is not None:
        objects.extend(
            _annotation_to_object(annotation)
            for annotation in _ANNO_STORE.list()
            if annotation.kind == "region"
        )

    # Scene Hook: auto-save observation when objects are visible. This is fire-
    # and-forget — list_objects returns immediately regardless of whether the
    # save succeeds.
    if visible:
        asyncio.create_task(_try_save_observation(visible))

    return ListObjects_Response(
        objects=objects,
        stamp_unix=time.time(),
        map_id=map_id,
        generation=generation,
        generation_supported=generation_supported,
    )


@mcp_contract(mcp, contract_id="robonix/system/scene/update_object_label")
async def update_object_label(
    req: UpdateObjectLabel_Request,
) -> UpdateObjectLabel_Response:
    """Apply a sticky operator label correction to one derived object."""
    mutations = _mutations()
    # The web API calls the same entry point, so the two cannot drift.
    obj, persisted, map_id, generation = (
        await mutations.apply_label_correction(
            object_id=req.object_id,
            label=req.label,
            clear_override=req.clear_override,
            expected_map_id=req.expected_map_id,
            expected_generation=req.expected_generation,
            persist_to_snapshot=req.persist_to_snapshot,
            note=req.note,
        ))
    return UpdateObjectLabel_Response(
        object=_to_idl(obj),
        map_id=map_id,
        generation=generation,
        persisted=persisted,
    )


@mcp_contract(mcp, contract_id="robonix/system/scene/update_object_geometry")
async def update_object_geometry(
    req: UpdateObjectGeometry_Request,
) -> UpdateObjectGeometry_Response:
    """Replace one derived object's pose/bbox with a non-nav operator value."""
    mutations = _mutations()
    obj, persisted, map_id, generation = await mutations.update_geometry(
        object_id=req.object_id,
        x=req.x,
        y=req.y,
        z=req.z,
        yaw=req.yaw,
        size_x=req.size_x,
        size_y=req.size_y,
        size_z=req.size_z,
        frame_id=req.frame_id,
        expected_map_id=req.expected_map_id,
        expected_generation=req.expected_generation,
        persist_to_snapshot=req.persist_to_snapshot,
        note=req.note,
    )
    return UpdateObjectGeometry_Response(
        object=_to_idl(obj),
        map_id=map_id,
        generation=generation,
        persisted=persisted,
    )


@mcp_contract(mcp, contract_id="robonix/system/scene/delete_object")
async def delete_object(req: DeleteObject_Request) -> DeleteObject_Response:
    """Delete one incorrect derived object from the asserted map epoch."""
    mutations = _mutations()
    deleted_id, persisted, map_id, generation = (
        await mutations.remove_object(
            object_id=req.object_id,
            expected_map_id=req.expected_map_id,
            expected_generation=req.expected_generation,
            persist_to_snapshot=req.persist_to_snapshot,
            note=req.note,
        )
    )
    return DeleteObject_Response(
        deleted_id=deleted_id,
        map_id=map_id,
        generation=generation,
        persisted=persisted,
    )


@mcp_contract(mcp, contract_id="robonix/system/scene/flush_objects")
async def flush_objects(req: FlushObjects_Request) -> FlushObjects_Response:
    """Clear all derived objects while preserving robot and annotations."""
    mutations = _mutations()
    deleted_count, persisted, map_id, generation = (
        await mutations.flush_objects(
            expected_map_id=req.expected_map_id,
            expected_generation=req.expected_generation,
            persist_to_snapshot=req.persist_to_snapshot,
            note=req.note,
        )
    )
    return FlushObjects_Response(
        deleted_count=deleted_count,
        map_id=map_id,
        generation=generation,
        persisted=persisted,
    )


def _annotation_to_region(a: "Annotation") -> Region:
    points_xy: list[float] = []
    for point in a.points or []:
        if len(point) >= 2:
            points_xy.extend([float(point[0]), float(point[1])])
    return Region(
        id=_annotation_object_id(a),
        kind=a.kind,
        name=a.name,
        points_xy=points_xy,
        theta=float(a.theta) if a.theta is not None else 0.0,
        stale=bool(a.stale),
        stale_reason=a.stale_reason or "",
        updated_at_unix=float(a.updated_at or 0.0),
    )


@mcp_contract(mcp, contract_id="robonix/system/scene/find")
async def find(req: Find_Request) -> Find_Response:
    """The objects matching a class (`label`), a `region` and one scene-graph
    `relation` to an `anchor`, nearest the robot first. Use instead of
    list_objects when looking for something. Contract: robonix/system/scene/find."""
    objects, _map_id, _generation, _supported = await _epoch_snapshot()
    regions = [{"name": a.name, "points": a.points}
               for a in (_ANNO_STORE.list() if _ANNO_STORE is not None else [])
               if a.kind == "region"]
    snapshot = _SG_STORE.get_snapshot() if _SG_STORE is not None else None
    robot = _robot(objects)
    matches, detail = find_impl.find(
        objects, label=req.label or "", region=req.region or "",
        relation=req.relation or "", anchor=req.anchor or "", regions=regions,
        edges=list(snapshot.edges) if snapshot else [],
        robot_xy=(float(robot.pose.x), float(robot.pose.y)) if robot else None)
    return Find_Response(objects=[_to_idl(o) for o in matches], detail=detail)


@mcp_contract(mcp, contract_id="robonix/system/scene/list_regions")
async def list_regions(_req: ListRegions_Request) -> ListRegions_Response:
    """Return every registered region with its stable goal_region ID.

    Perceived physical objects are intentionally excluded. Stale annotations
    remain visible and are marked explicitly so callers never infer absence
    from a hidden or incomplete region list.
    Contract: robonix/system/scene/list_regions.
    """
    if _ANNO_STORE is None:
        raise RuntimeError("scene annotation store is unavailable")
    return ListRegions_Response(
        regions=[
            _annotation_to_region(annotation)
            for annotation in _ANNO_STORE.list()
            if annotation.kind == "region"
        ],
        map_id=_ANNO_STORE.map_id,
        stamp_unix=time.time(),
    )


def _polygon_area(points) -> float:
    polygon = [(float(x), float(y)) for x, y in (points or [])]
    if len(polygon) < 3:
        return 0.0
    return abs(sum(
        x0 * y1 - x1 * y0
        for (x0, y0), (x1, y1) in zip(polygon, polygon[1:] + polygon[:1])
    )) * 0.5


@mcp_contract(mcp, contract_id="robonix/system/scene/get_robot_context")
async def get_robot_context(_req: GetRobotContext_Request) -> GetRobotContext_Response:
    """Return one coherent map-frame spatial snapshot for Pilot."""
    snapshot_at = time.time()
    objects = await _registry().snapshot()
    robot = _robot(objects)
    map_id = _ANNO_STORE.map_id if _ANNO_STORE is not None else ""
    if robot is None:
        return GetRobotContext_Response(
            pose_known=False, map_id=map_id, x=0.0, y=0.0, z=0.0, yaw=0.0,
            region_id="", region_name="", containing_area_ids=[],
            containing_area_names=[], nearby_objects=[], observed_at_unix=0.0,
            snapshot_at_unix=snapshot_at, stale=True,
            reason="robot pose is not available from Scene",
        )

    x, y = float(robot.pose.x), float(robot.pose.y)
    containing = []
    if _ANNO_STORE is not None:
        containing = [
            annotation for annotation in _ANNO_STORE.list()
            if len(annotation.points or []) >= 3
            and point_in_polygon(x, y, annotation.points)
        ]
    regions = sorted(
        (annotation for annotation in containing if annotation.kind == "region"),
        key=lambda annotation: (_polygon_area(annotation.points), annotation.name),
    )
    region = regions[0] if regions else None
    containing.sort(key=lambda annotation: (annotation.kind, annotation.name))
    nearby = []
    for item in objects.values():
        if item is robot or item.missing:
            continue
        distance = math.hypot(float(item.pose.x) - x, float(item.pose.y) - y)
        if distance <= 3.0:
            nearby.append((distance, item))
    nearby.sort(key=lambda entry: (entry[0], entry[1].object_id))

    observed_at = float(robot.last_seen or 0.0)
    stale = observed_at <= 0.0 or snapshot_at - observed_at > 2.0
    reason = "current Scene spatial snapshot"
    if stale:
        reason = "Scene robot pose is older than 2 seconds"
    elif region is None:
        reason = "robot pose is current but outside every registered region"
    return GetRobotContext_Response(
        pose_known=True, map_id=map_id, x=x, y=y, z=float(robot.pose.z),
        yaw=float(robot.pose.yaw),
        region_id=_annotation_object_id(region) if region is not None else "",
        region_name=str(region.name) if region is not None else "",
        containing_area_ids=[_annotation_object_id(item) for item in containing],
        containing_area_names=[str(item.name) for item in containing],
        nearby_objects=[_to_idl(item) for _, item in nearby[:12]],
        observed_at_unix=observed_at, snapshot_at_unix=snapshot_at,
        stale=stale, reason=reason,
    )


# Constants for goal_near — service-side defaults, no longer schema knobs.
@mcp_contract(mcp, contract_id="robonix/system/scene/goal_near")
async def goal_near(req: GoalNear_Request) -> GoalNear_Response:
    """Find a navigation-safe approach pose near a physical scene object.
    Returns map-frame (x, y, yaw); pass to navigation/navigate.

    Region annotations are deliberately not accepted. Resolve those through
    goal_region so the returned pose is constrained to the region polygon.

    ``reachable=false`` when:

    * the object ID is not in the registry;
    * mapping is not publishing an occupancy grid; or
    * no free cell exists within the target search radius.

    Contract: robonix/system/scene/goal_near."""
    if _MAP_BINDING.get("map_type") == "outdoor":
        return GoalNear_Response(reachable=False, x=0., y=0., yaw=0.,
            reason="Outdoor route maps require route planning; occupancy-based semantic goals are unavailable")

    registry = _registry()
    footprint = _ROBOT_GEOMETRY.current() if _ROBOT_GEOMETRY is not None else None
    if footprint is None:
        return GoalNear_Response(
            reachable=False,
            x=0.0,
            y=0.0,
            yaw=0.0,
            reason="Soma footprint unavailable — robot geometry is not ready",
        )
    objs = await registry.snapshot()
    target = objs.get(req.object_id)
    if target is None:
        visible = [obj for obj in objs.values() if not obj.missing]
        return GoalNear_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason=(
                f"unknown physical object_id '{req.object_id}'; "
                f"{_object_id_hint(req.object_id, visible)}; "
                "use goal_region for region annotations"
            ),
        )

    robot = _robot(objs)
    if robot is not None:
        approach_ang = math.atan2(
            float(target.pose.y) - float(robot.pose.y),
            float(target.pose.x) - float(robot.pose.x),
        )
    else:
        # Without a live robot pose there is no evidence for a preferred
        # approach side.
        approach_ang = None

    # A caller that names a side of the object gets it preferred over the side
    # facing the robot. The flag is what says a side was named: 0.0 is a real
    # direction, so the value alone cannot.
    if req.has_approach_yaw:
        approach_ang = float(req.approach_yaw)

    if _HUB is None or not _HUB.has("occupancy_grid"):
        return GoalNear_Response(
            reachable=False,
            x=float(target.pose.x), y=float(target.pose.y), yaw=0.0,
            reason="no occupancy_grid available — mapping not running",
        )

    try:
        msg, _stamp, count = _HUB.latest("occupancy_grid")
    except Exception as e:  # noqa: BLE001
        return GoalNear_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason=f"occupancy_grid hub error: {e}",
        )
    if msg is None or count == 0 or not msg.info.width or not msg.info.height:
        return GoalNear_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason="occupancy_grid empty — wait for mapping to publish",
        )
    grid_frame = str(
        getattr(getattr(msg, "header", None), "frame_id", "") or ""
    ).strip()
    target_frame = str(target.pose.frame_id or "").strip()
    bbox_frame = str(target.bbox.frame_id or "").strip()
    if (
        not grid_frame
        or not target_frame
        or bbox_frame != target_frame
        or grid_frame != target_frame
    ):
        return GoalNear_Response(
            reachable=False,
            x=0.0,
            y=0.0,
            yaw=0.0,
            reason=(
                "object pose, bbox, and occupancy grid do not share one "
                "explicit frame "
                f"(pose={target_frame or 'unknown'}, "
                f"bbox={bbox_frame or 'unknown'}, "
                f"grid={grid_frame or 'unknown'})"
            ),
        )

    target_radius_m = math.hypot(
        max(0.0, float(target.bbox.size_x)) * 0.5,
        max(0.0, float(target.bbox.size_y)) * 0.5,
    )
    found = object_goal(
        msg,
        target_x=float(target.pose.x),
        target_y=float(target.pose.y),
        preferred_approach_yaw=approach_ang,
        minimum_standoff_m=footprint.circumscribed_radius_m + target_radius_m,
        footprint=footprint,
        nav_costmap=_nav_costmap(grid_frame),
        robot_xy=(float(robot.pose.x), float(robot.pose.y)) if robot is not None else None,
    )
    if found is None:
        return GoalNear_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason=f"no footprint-safe approach cell for '{req.object_id}'",
        )
    gx, gy, yaw = found
    return GoalNear_Response(
        reachable=True, x=float(gx), y=float(gy), yaw=float(yaw),
        reason=f"approach pose for '{target.label}' ({req.object_id})",
    )


def _nav_costmap(frame: str):
    """Navigation's latest costmap when it is in `frame`, else None."""
    if _HUB is None or not _HUB.has("nav_costmap"):
        return None
    try:
        costmap, _stamp, count = _HUB.latest("nav_costmap")
    except Exception:  # noqa: BLE001
        return None
    if costmap is None or count == 0 or not costmap.info.width or not costmap.info.height:
        return None
    if str(getattr(costmap.header, "frame_id", "") or "").strip() != frame:
        return None
    return costmap


@mcp_contract(mcp, contract_id="robonix/system/scene/goal_region")
async def goal_region(req: GoalRegion_Request) -> GoalRegion_Response:
    """Resolve a region annotation to a safe map-frame pose inside its polygon.

    Use this for named regions before navigation/navigate.
    The result never falls outside the region polygon.
    Contract: robonix/system/scene/goal_region.
    """
    if _MAP_BINDING.get("map_type") == "outdoor":
        return GoalRegion_Response(reachable=False, x=0., y=0., yaw=0.,
            reason="Outdoor route maps require route planning; occupancy-based semantic goals are unavailable")

    # The footprint is read further down, right before it is used.
    region, ambiguous = _resolve_region_target(req.region_id)
    if ambiguous:
        candidates = ", ".join(
            f"{item.name!r} (id={_annotation_object_id(item)})"
            for item in ambiguous
        )
        return GoalRegion_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason=(
                f"ambiguous region reference '{req.region_id}'; candidates: "
                f"{candidates}; pass one exact stable ID"
            ),
        )
    if region is None:
        return GoalRegion_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason=(
                f"unknown region reference '{req.region_id}'; pass a stable ID or "
                f"unique region name returned by list_regions; {_region_id_hint()}"
            ),
        )
    stable_region_id = _annotation_object_id(region)
    if region.stale:
        return GoalRegion_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason=(
                f"region '{region.name}' ({stable_region_id}) is stale: "
                f"{region.stale_reason or 'geometry may not match the active map'}"
            ),
        )
    footprint = _ROBOT_GEOMETRY.current() if _ROBOT_GEOMETRY is not None else None
    if footprint is None:
        return GoalRegion_Response(
            reachable=False,
            x=0.0,
            y=0.0,
            yaw=0.0,
            reason="Soma footprint unavailable — robot geometry is not ready",
        )
    if _HUB is None or not _HUB.has("occupancy_grid"):
        return GoalRegion_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason="no occupancy_grid available - mapping not running",
        )
    try:
        msg, _stamp, count = _HUB.latest("occupancy_grid")
    except Exception as exc:  # noqa: BLE001
        return GoalRegion_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason=f"occupancy_grid hub error: {exc}",
        )
    if msg is None or count == 0 or not msg.info.width or not msg.info.height:
        return GoalRegion_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason="occupancy_grid empty - wait for mapping to publish",
        )
    grid_frame = str(
        getattr(getattr(msg, "header", None), "frame_id", "") or ""
    ).strip()
    if not grid_frame:
        return GoalRegion_Response(
            reachable=False,
            x=0.0,
            y=0.0,
            yaw=0.0,
            reason="occupancy_grid frame is unknown",
        )
    found = room_goal(
        msg,
        region.points,
        footprint,
        yaw_candidates=room_yaw_candidates(region.points),
    )
    if found is None:
        return GoalRegion_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason=f"no known free pose inside region '{region.name}' ({stable_region_id})",
        )
    x, y, room_yaw = found
    if not point_in_polygon(x, y, region.points):
        return GoalRegion_Response(
            reachable=False, x=0.0, y=0.0, yaw=0.0,
            reason="internal validation rejected a pose outside the region polygon",
        )
    return GoalRegion_Response(
        reachable=True,
        x=float(x),
        y=float(y),
        yaw=room_yaw,
        reason=f"safe pose inside region '{region.name}' ({stable_region_id})",
    )



def _sg_snapshot() -> SceneGraphSnapshot | None:
    if _SG_STORE is None:
        return None
    return _SG_STORE.get_snapshot()


def _node_to_idl(n) -> SceneGraphNodeIDL:
    return SceneGraphNodeIDL(
        object_id=n.object_id,
        label=n.label,
        caption=n.caption or n.label,
        x=float(n.bbox_center[0]),
        y=float(n.bbox_center[1]),
        z=float(n.bbox_center[2]),
        confidence=float(n.confidence),
        observation_count=int(n.observation_count),
        last_seen_unix=float(n.last_seen or 0.0),
    )


def _edge_to_idl(e) -> SceneGraphEdgeIDL:
    return SceneGraphEdgeIDL(
        source_id=e.source_id,
        target_id=e.target_id,
        relation=e.relation,
        confidence=float(e.confidence),
        reason=e.reason,
    )


def _annotation_to_idl(a: "Annotation") -> SceneAnnotationIDL:
    points_xy: list[float] = []
    for point in a.points or []:
        if len(point) >= 2:
            points_xy.extend([float(point[0]), float(point[1])])
    return SceneAnnotationIDL(
        annotation_id=a.annotation_id,
        kind=a.kind,
        name=a.name,
        points_xy=points_xy,
        theta=float(a.theta) if a.theta is not None else 0.0,
        stale=bool(a.stale),
        stale_reason=a.stale_reason or "",
        updated_at_unix=float(a.updated_at or 0.0),
    )


def _annotation_list() -> list[SceneAnnotationIDL]:
    if _ANNO_STORE is None:
        return []
    return [_annotation_to_idl(a) for a in _ANNO_STORE.list()]


@mcp_contract(mcp, contract_id="robonix/system/scene/goal_room")
async def goal_room(req: GoalRoom_Request) -> GoalRoom_Response:
    """DEPRECATED: use goal_region. Same resolution, under the old name.

    Contract: robonix/system/scene/goal_room.
    """
    out = await goal_region(GoalRegion_Request(region_id=req.room_id))
    return GoalRoom_Response(reachable=out.reachable, x=out.x, y=out.y,
                             yaw=out.yaw, reason=out.reason)


@mcp_contract(mcp, contract_id="robonix/system/scene/get_scene_graph")
async def get_scene_graph(_req: GetSceneGraph_Request) -> GetSceneGraph_Response:
    """Return the current scene graph snapshot — all stable nodes
    with captions and their LLM-inferred spatial relations.
    Contract: robonix/system/scene/get_scene_graph."""
    snap = _sg_snapshot()
    if snap is None:
        return GetSceneGraph_Response(
            nodes=[], edges=[], annotations=_annotation_list(), updated_at=0.0,
        )
    return GetSceneGraph_Response(
        nodes=[_node_to_idl(n) for n in snap.nodes.values()],
        edges=[_edge_to_idl(e) for e in snap.edges],
        annotations=_annotation_list(),
        updated_at=snap.updated_at,
    )


@mcp_contract(mcp, contract_id="robonix/system/scene/get_object_context")
async def get_object_context(req: GetObjectContext_Request) -> GetObjectContext_Response:
    """Return a single object's scene graph node, its direct relations,
    and nearby objects sorted by distance. Useful for Pilot to reason
    about one object's context without fetching the full graph.
    Contract: robonix/system/scene/get_object_context."""
    snap = _sg_snapshot()
    if snap is None or req.object_id not in snap.nodes:
        # Fall back to registry if scene graph has no data yet.
        empty_node = SceneGraphNodeIDL(
            object_id=req.object_id, label="", caption="",
            x=0.0, y=0.0, z=0.0, confidence=0.0,
            observation_count=0, last_seen_unix=0.0,
        )
        return GetObjectContext_Response(
            object=empty_node, relations=[], nearby_objects=[],
        )

    node = snap.nodes[req.object_id]

    # Direct relations involving this object.
    related_edges = [
        _edge_to_idl(e) for e in snap.edges
        if e.source_id == req.object_id or e.target_id == req.object_id
    ]

    # Nearby objects by distance (exclude self).
    cx, cy, cz = node.bbox_center
    nearby: list[tuple[float, object]] = []
    for other in snap.nodes.values():
        if other.object_id == req.object_id:
            continue
        ox, oy, oz = other.bbox_center
        d = math.sqrt((cx - ox) ** 2 + (cy - oy) ** 2 + (cz - oz) ** 2)
        nearby.append((d, other))
    nearby.sort(key=lambda t: t[0])
    nearby_objs = [
        Object(
            id=n.object_id, label=n.label,
            x=float(n.bbox_center[0]), y=float(n.bbox_center[1]),
            z=float(n.bbox_center[2]),
            size_x=float(n.bbox_extent[0]),
            size_y=float(n.bbox_extent[1]),
            size_z=float(n.bbox_extent[2]),
            frame_id="",
            observation_count=max(0, int(n.observation_count)),
            last_seen_unix=float(n.last_seen or 0.0),
        )
        for _, n in nearby[:5]
    ]

    return GetObjectContext_Response(
        object=_node_to_idl(node),
        relations=related_edges,
        nearby_objects=nearby_objs,
    )


@mcp_contract(mcp, contract_id="robonix/system/scene/list_relations")
async def list_relations(req: ListRelations_Request) -> ListRelations_Response:
    """List scene graph edges, optionally filtered by relation type.
    Pass empty relation string to get all edges.
    Contract: robonix/system/scene/list_relations."""
    snap = _sg_snapshot()
    if snap is None:
        return ListRelations_Response(edges=[])

    edges = snap.edges
    if req.relation:
        edges = [e for e in edges if e.relation == req.relation]

    return ListRelations_Response(
        edges=[_edge_to_idl(e) for e in edges],
    )


_OUTDOOR_SCENE = None
_OUTDOOR_LOOP = None


def attach_outdoor_scene(outdoor_scene) -> None:
    global _OUTDOOR_SCENE, _OUTDOOR_LOOP
    _OUTDOOR_SCENE = outdoor_scene
    _OUTDOOR_LOOP = asyncio.get_running_loop() if outdoor_scene is not None else None


async def _outdoor_call(method, *args):
    scene, loop = _OUTDOOR_SCENE, _OUTDOOR_LOOP
    if scene is None or loop is None or not loop.is_running():
        raise ValueError("Outdoor mapping is not configured")
    call = getattr(scene, method)(*args)
    if loop is asyncio.get_running_loop():
        return await call
    # The MCP server has its own thread; leave the Scene's map lock on its owner loop.
    return await asyncio.wrap_future(asyncio.run_coroutine_threadsafe(call, loop))


@mcp_contract(mcp, contract_id="robonix/system/scene/list_outdoor_targets")
async def list_outdoor_targets(_req: ListOutdoorTargets_Request) -> ListOutdoorTargets_Response:
    """Read the active outdoor map's points, regions, named roads and robot position. Select an enabled target that matches the user's request, then call resolve_outdoor_target. If the request matches several targets, ask the user to choose."""
    try:
        result = await _outdoor_call("list_outdoor_targets")
        result["targets"] = [OutdoorTarget(**entry) for entry in result["targets"]]
        return ListOutdoorTargets_Response(ok=True, **result)
    except (ValueError, OSError) as error:
        return ListOutdoorTargets_Response(ok=False, detail=str(error))


@mcp_contract(mcp, contract_id="robonix/system/scene/resolve_outdoor_target")
async def resolve_outdoor_target(req: ResolveOutdoorTarget_Request) -> ResolveOutdoorTarget_Response:
    """Plan an outdoor route to a target from list_outdoor_targets. Pass execution_json unchanged as request_json to navigation_outdoor/follow_reference. This tool only plans, so report arrival after the navigation run succeeds."""
    try:
        execution = await _outdoor_call("resolve_outdoor_target", req.map_id, req.map_version, req.target_id)
        return ResolveOutdoorTarget_Response(ok=True, execution_json=json.dumps(execution, allow_nan=False))
    except (ValueError, OSError) as error:
        return ResolveOutdoorTarget_Response(ok=False, detail=str(error))


__all__ = [
    "mcp",
    "attach_state",
    "attach_scene_graph_store",
    "attach_annotation_store",
    "get_robot_context",
    "list_objects",
    "list_regions",
    "list_outdoor_targets",
    "resolve_outdoor_target",
    "goal_near",
    "goal_region",
    "get_scene_graph",
    "get_object_context",
    "list_relations",
]
