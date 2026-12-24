"""Browser WebGL viewer for the live Piper + Linker Hand MuJoCo model.

The existing Python MuJoCo instance remains the single source of truth for
physics, grasp skills and Rosbridge topics.  This module exports the compiled
MJCF geometry once and the live geom poses at each browser poll.  Three.js
renders those poses in a WebGL canvas; no offscreen RGB frame is used by the
new viewer.  The legacy MJPEG page remains available at /legacy.
"""

from __future__ import annotations

import base64
import gzip
import json
import struct
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
from fastapi import FastAPI
from fastapi.responses import HTMLResponse, JSONResponse, Response


WEB_DIR = Path(__file__).resolve().parent / "web"
_CACHE: dict[str, Any] = {"model_id": None, "scene": None, "gids": None, "gids_arr": None}

# Compact per-frame transport for the browser viewer.  JSON is convenient for
# scripts, but serialising and parsing ~1200 rounded floats at 60 Hz wastes
# most of the frame budget.  The binary endpoint is a tiny little-endian header
# followed by ``ngeom * 12`` float32 values (x,y,z, then a row-major 3x3
# rotation).  See README for the layout; the JSON endpoint stays supported.
_STATE_HEADER = struct.Struct("<4sIIId6f")
_STATE_MAGIC = b"RBS1"

# Only the visual groups are exported (0 = primitive scene/objects, 2 = robot
# visuals); group 3 collision helper meshes and invisible sites are omitted.
_VISUAL_GROUPS = (0, 2)
_TYPE_NAMES = {
    int(mujoco.mjtGeom.mjGEOM_PLANE): "plane",
    int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
    int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule",
    int(mujoco.mjtGeom.mjGEOM_ELLIPSOID): "ellipsoid",
    int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
    int(mujoco.mjtGeom.mjGEOM_BOX): "box",
    int(mujoco.mjtGeom.mjGEOM_MESH): "mesh",
}


def _geom_name(model: mujoco.MjModel, kind: mujoco.mjtObj, idx: int) -> str | None:
    return mujoco.mj_id2name(model, kind, int(idx))


def _build_scene(model: mujoco.MjModel) -> tuple[dict[str, Any], list[int]]:
    gids: list[int] = []
    geoms: list[dict[str, Any]] = []
    meshes: dict[str, dict[str, Any]] = {}
    for gid in range(model.ngeom):
        gtype = int(model.geom_type[gid])
        group = int(model.geom_group[gid])
        tname = _TYPE_NAMES.get(gtype)
        if group not in _VISUAL_GROUPS or tname is None:
            continue
        gids.append(gid)
        body_id = int(model.geom_bodyid[gid])
        item: dict[str, Any] = {
            "id": gid,
            "type": tname,
            "name": _geom_name(model, mujoco.mjtObj.mjOBJ_GEOM, gid),
            "body": _geom_name(model, mujoco.mjtObj.mjOBJ_BODY, body_id),
            "size": [round(float(x), 7) for x in model.geom_size[gid][:3]],
            "rgba": [round(float(x), 4) for x in model.geom_rgba[gid][:4]],
        }
        if tname == "mesh":
            mid = int(model.geom_dataid[gid])
            item["mesh"] = mid
            key = str(mid)
            if key not in meshes:
                vadr = int(model.mesh_vertadr[mid])
                vnum = int(model.mesh_vertnum[mid])
                fadr = int(model.mesh_faceadr[mid])
                fnum = int(model.mesh_facenum[mid])
                verts = np.ascontiguousarray(
                    model.mesh_vert[vadr:vadr + vnum], dtype="<f4"
                )
                faces = np.ascontiguousarray(
                    model.mesh_face[fadr:fadr + fnum], dtype="<u4"
                )
                meshes[key] = {
                    "name": _geom_name(model, mujoco.mjtObj.mjOBJ_MESH, mid),
                    "vertices": base64.b64encode(verts.tobytes()).decode("ascii"),
                    "faces": base64.b64encode(faces.tobytes()).decode("ascii"),
                    "vertexCount": vnum,
                    "faceCount": fnum,
                }
        geoms.append(item)
    scene = {
        "robot": "agilex.piper_linkerhand_mujoco",
        "title": "Piper 6-DoF + Linker Hand O6 · WebGL",
        "renderer": "Three.js r180 WebGL2 (live geometry poses from Python MuJoCo)",
        "upAxis": "z",
        "geoms": geoms,
        "meshes": meshes,
        "triangleCount": sum(
            int(mesh["faceCount"]) for mesh in meshes.values()
        ),
    }
    return scene, gids


def install(app: FastAPI, sim: dict[str, Any], root: Path) -> None:
    """Attach /web endpoints. ``sim`` is server.py's live globals dictionary."""

    @app.get("/web/", response_class=HTMLResponse)
    def web_index() -> HTMLResponse:
        return HTMLResponse((WEB_DIR / "index.html").read_text(encoding="utf-8"))

    @app.get("/legacy", response_class=HTMLResponse)
    def legacy_index() -> HTMLResponse:
        return HTMLResponse(sim["HTML"])

    @app.get("/web/vendor/{name}")
    def web_vendor(name: str) -> Response:
        allowed = {
            "three.module.min.js": "text/javascript; charset=utf-8",
            "three.core.min.js": "text/javascript; charset=utf-8",
            "OrbitControls.js": "text/javascript; charset=utf-8",
            "THREE-LICENSE.txt": "text/plain; charset=utf-8",
        }
        if name not in allowed:
            return JSONResponse({"error": "not found"}, status_code=404)
        return Response(
            (WEB_DIR / "vendor" / name).read_bytes(),
            media_type=allowed[name],
            headers={"Cache-Control": "public, max-age=86400"},
        )

    @app.get("/web/scene.json")
    def web_scene() -> Response:
        model = sim["model"]
        if _CACHE["model_id"] != id(model):
            scene, gids = _build_scene(model)
            _CACHE.update(model_id=id(model), scene=scene, gids=gids,
                          gids_arr=np.asarray(gids, dtype=np.intp))
        # Standard gzip is understood directly by browsers because the 96
        # source meshes contain about 0.5M triangles.
        body = gzip.compress(
            json.dumps(_CACHE["scene"], separators=(",", ":")).encode("utf-8"),
            compresslevel=5,
        )
        return Response(
            body,
            media_type="application/json",
            headers={"Content-Encoding": "gzip", "Cache-Control": "no-cache"},
        )

    @app.get("/web/state")
    def web_state() -> JSONResponse:
        model = sim["model"]
        data = sim["data"]
        lock = sim["lock"]
        if _CACHE["model_id"] != id(model):
            scene, gids = _build_scene(model)
            _CACHE.update(model_id=id(model), scene=scene, gids=gids,
                          gids_arr=np.asarray(gids, dtype=np.intp))
        gids = _CACHE["gids"]
        with lock:
            poses = np.empty((len(gids), 12), dtype=np.float32)
            for row, gid in enumerate(gids):
                poses[row, 0:3] = data.geom_xpos[gid]
                poses[row, 3:12] = data.geom_xmat[gid].reshape(9)
            manipulator = sim["manipulator"]
            payload = {
                "time": round(float(data.time), 5),
                "paused": bool(sim["paused"]),
                "speed": float(sim["speed"]),
                "ncon": int(data.ncon),
                "poses": np.round(poses, 5).reshape(-1).tolist(),
                "arm_rad": [round(float(x), 4) for x in data.qpos[:6]],
                "task": manipulator.task_status() if manipulator is not None else {},
            }
        return JSONResponse(payload, headers={"Cache-Control": "no-store"})

    @app.get("/web/state.bin")
    def web_state_bin() -> Response:
        """Latest live geom poses in a compact float32 frame (~4.8 KiB)."""
        model = sim["model"]
        data = sim["data"]
        lock = sim["lock"]
        if _CACHE["model_id"] != id(model):
            scene, gids = _build_scene(model)
            _CACHE.update(model_id=id(model), scene=scene, gids=gids,
                          gids_arr=np.asarray(gids, dtype=np.intp))
        gids = _CACHE["gids_arr"]
        with lock:
            poses = np.empty((len(gids), 12), dtype="<f4")
            poses[:, 0:3] = data.geom_xpos[gids]
            poses[:, 3:12] = data.geom_xmat[gids].reshape(-1, 9)
            header = _STATE_HEADER.pack(
                _STATE_MAGIC, len(gids), int(data.ncon),
                1 if sim["paused"] else 0, float(data.time),
                *(float(x) for x in data.qpos[:6]),
            )
            payload = header + poses.tobytes()
        return Response(payload, media_type="application/octet-stream",
                        headers={"Cache-Control": "no-store"})

    # / remains the primary URL, now pointing at the WebGL viewer; keep the
    # previous MJPEG dashboard reachable at /legacy for diagnostics.
    old_index = sim.get("index")
    if old_index is not None:
        app.add_api_route("/legacy/", old_index, response_class=HTMLResponse,
                          include_in_schema=False)


def index_html() -> str:
    return (WEB_DIR / "index.html").read_text(encoding="utf-8")
