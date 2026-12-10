# SPDX-License-Identifier: MulanPSL-2.0
"""Scene's outdoor map facade; geometry stays in its map service."""
import asyncio
from collections import OrderedDict
import hashlib
import json
import logging
from tempfile import NamedTemporaryFile
import threading
import time
import uuid

from starlette.responses import HTMLResponse, JSONResponse
from starlette.routing import Route

from . import satellite as satellite_tiles
from .geometry import point_in_polygon
from .outdoor_semantics import representative, route_candidates, targets


_SATELLITE_CACHE_LIMIT = 16


class OutdoorScene:
    def __init__(self, clients, binding, annotations, meta, registry, lock, hold, navigation=None):
        self.clients, self.binding, self.annotations, self.meta = clients, binding, annotations, meta
        self.registry, self.lock, self.hold = registry, lock, hold
        self.navigation = navigation
        self.previews = OrderedDict()
        self._satellite_lock = threading.Lock()
        self._satellite_request = asyncio.Lock()
        self.startup_map_loaded = False

    async def load_latest_on_startup(self):
        """Load the newest recorded map once at startup."""
        if self.startup_map_loaded:
            return
        # Respect the selected indoor map in a mixed deployment.
        if self.binding.get("map_type") == "indoor":
            self.startup_map_loaded = True
            return
        async with self.lock:
            listing = await asyncio.to_thread(self.clients.list)
            if not listing.get("ok"):
                raise ValueError(listing.get("detail") or "Map provider unavailable")
            maps = [m for m in listing.get("maps", [])
                    if m.get("map_type") == "outdoor" and m.get("spatial_ok", True)]
            if not maps:
                self.hold["reason"] = "No saved outdoor map. Record and save a map first."
                return
            sampled = [m for m in maps if m.get("recordings")]
            candidates = sampled or [m for m in maps if m.get("map_id") != "example-campus"] or maps
            latest = max(candidates, key=lambda m: (float(m.get("updated") or 0), m["map_id"]))
            result = await self.load(latest["map_id"], {})
            if result.status_code != 200:
                raise ValueError(json.loads(result.body).get("detail", "Map loading failed"))
            self.startup_map_loaded = True
            logging.getLogger(__name__).info("Loaded outdoor map at startup: %s", latest["map_id"])

    async def idle(self):
        state = await asyncio.to_thread(self.clients.outdoor, "status")
        if not state.get("ok"):
            raise ValueError("Cannot confirm outdoor recording state: " + state.get("detail", "unavailable"))
        await self.navigation_idle()
        session = state.get("session") or {}
        if session.get("state") in ("recording", "paused"):
            raise ValueError("Finish outdoor recording before changing maps")

    async def navigation_idle(self):
        if self.navigation and self.navigation.execution_enabled:
            nav = await asyncio.to_thread(self.navigation.status)
            if nav.get('heading_calibration', {}).get('active'):
                raise ValueError('Stop heading calibration first')
            task = nav.get("task") or {}
            if task.get("state") in ("accepted","planning","navigating","replanning","canceling"):
                raise ValueError("Cancel navigation and confirm stop before changing maps")

    async def synchronize(self):
        if self.binding.get("map_type") != "outdoor":
            return
        async with self.lock:
            status = await asyncio.to_thread(self.clients.outdoor, "status")
            if not status.get("ok"):
                self.hold["reason"] = "Outdoor provider unavailable; map state is unconfirmed"
                return
            if status.get("map_id"):
                try:
                    await asyncio.to_thread(self.clients.check_identity, "outdoor", status["map_id"])
                except ValueError as error:
                    self.hold["reason"] = str(error)
                    return
            if (self.binding.get("map_id") == status.get("map_id")
                    and self.binding.get("version") == status.get("version")
                    and not self.hold.get("reason")):
                return
            self.hold["reason"] = "Waiting for matching outdoor route map"
            if not status.get("map_id"):
                return
            try:
                await asyncio.to_thread(self.clients.check_identity, "outdoor", status["map_id"])
                snapshot = await asyncio.to_thread(self.clients.outdoor, "get_map")
                if not snapshot.get("ok") or snapshot.get("map_id") != status["map_id"] or snapshot.get("version") != status.get("version"):
                    return
                await self.bind(snapshot, status)
            except (ValueError, OSError) as error:
                self.hold["reason"] = str(error)

    async def bind(self, snapshot, status):
        if self.navigation:
            await asyncio.to_thread(self.navigation.bind_map, snapshot)
        previous = self.meta.read_routes(snapshot["map_id"]) if self.meta else None
        if self.meta and self.meta.read(snapshot["map_id"]):
            raise ValueError("This map ID already owns indoor Scene data")
        async with self.registry.lock():
            self.registry.clear_objects()
        if self.annotations:
            # An immutable outdoor ID fixes its origin across service restarts.
            self.annotations.rebind(snapshot["map_id"], generation=None)
            if previous and (previous.get("version") != snapshot["version"]
                             or previous.get("origin_wgs84") != snapshot["origin_wgs84"]):
                self.annotations.mark_all_stale("Outdoor coordinate identity changed; confirm annotations")
        if self.meta:
            await asyncio.to_thread(self.meta.write_routes, snapshot["map_id"], snapshot)
        self.binding.update(map_id=snapshot["map_id"], map_type="outdoor", mode="localization",
                            generation=status.get("generation"), source="outdoor_lifecycle",
                            version=snapshot["version"], origin_wgs84=snapshot["origin_wgs84"])
        self.hold["reason"] = None

    async def watch(self):
        while True:
            try:
                await self.load_latest_on_startup()
                await self.synchronize()
            except Exception as error:
                self.hold["reason"] = str(error)
            if self.navigation:
                try:
                    await asyncio.to_thread(self.navigation.status)
                except Exception as error:
                    logging.getLogger(__name__).warning("Outdoor navigation status unavailable: %s", error)
            await asyncio.sleep(.5)

    async def state(self, request):
        await self.synchronize()
        status = await asyncio.to_thread(self.clients.outdoor, "status")
        snapshot = await asyncio.to_thread(self.clients.outdoor, "get_map")
        draft = None
        if status.get("draft_ready"):
            draft = await asyncio.to_thread(self.clients.outdoor, "get_map", {"draft": True})
        matches = (self.binding.get("map_type") == "outdoor"
                   and self.binding.get("map_id") == snapshot.get("map_id")
                   and self.binding.get("version") == snapshot.get("version")
                   and not self.hold.get("reason"))
        # A new recording has coordinates before it has a saved map identity.
        # Keep its position separate from the position on the active Scene map.
        collecting = (status.get("session") or {}).get("state") in ("recording", "paused")
        capture_pose = status.get("pose") if collecting else None
        if not matches:
            status["pose"] = None
        navigation = {"available":False,"ready":False}
        if self.navigation:
            try:
                navigation = await asyncio.to_thread(self.navigation.status)
                navigation["available"] = True
                pose = navigation.get("pose")
                if (matches and pose and pose.get("age_s",99.) < 1.
                        and navigation.get("coordinate_reference_matches_map")
                        and snapshot.get("origin_wgs84") == navigation.get("coordinate_reference",{}).get("origin_wgs84")):
                    status["pose"] = pose
            except Exception as error:
                navigation["detail"] = str(error)
        return JSONResponse(dict(ok=status.get("ok", False), status=status, map=snapshot,
            draft=draft, capture_pose=capture_pose, is_active=matches, binding=dict(self.binding),
            map_hold_reason=self.hold.get("reason"),
            navigation=navigation,
            places=[dict(name=a["name"],x=a["points"][0][0],y=a["points"][0][1],enabled=not a.get("stale"))
                    for a in (self.annotations.list_json() if matches and self.annotations else []) if a["kind"]=="poi"],
            annotations=self.annotations.list_json() if matches and self.annotations else []))

    def _satellite_cache_dir(self):
        base = self.meta.base_dir.resolve()
        cache_dir = (base / "satellite").resolve()
        if cache_dir.parent != base or cache_dir.name != "satellite":
            raise OSError("Satellite cache directory is outside the map metadata directory")
        return cache_dir

    @staticmethod
    def _satellite_key(value):
        return hashlib.sha256(json.dumps(value).encode("utf-8")).hexdigest()

    def _satellite_payload(self, snapshot):
        with self._satellite_lock:
            roads = (snapshot.get("network") or {}).get("roads") or []
            points = [p for road in roads for p in road.get("points", [])]
            if not points:
                raise ValueError("The outdoor map has no route points yet")
            cache_path = None
            if self.meta is not None:
                map_key = self._satellite_key(snapshot.get("map_id"))
                version_key = self._satellite_key(snapshot.get("version"))
                cache_dir = self._satellite_cache_dir()
                cache_path = cache_dir / f"{map_key}__{version_key}.json"
                if cache_path.is_symlink() or cache_path.resolve().parent != cache_dir:
                    raise OSError("Satellite cache path is outside the cache directory")
                try:
                    cached = json.loads(cache_path.read_text(encoding="utf-8"))
                    if isinstance(cached, dict) and {"image", "x", "y_top", "width", "height"} <= cached.keys():
                        cache_path.touch()
                        return {**cached, "cached": True}
                except (OSError, ValueError):
                    pass
            payload = satellite_tiles.stitch(snapshot.get("origin_wgs84"), points)
            if cache_path is not None:
                cache_dir.mkdir(parents=True, exist_ok=True)
                with NamedTemporaryFile(dir=cache_dir, delete=False) as file:
                    temporary = cache_dir / file.name
                try:
                    temporary.write_text(json.dumps(payload), encoding="utf-8")
                    temporary.replace(cache_path)
                finally:
                    temporary.unlink(missing_ok=True)
                entries = sorted(
                    (entry for entry in cache_dir.glob("*.json") if entry != cache_path and not entry.is_symlink()
                     and entry.is_file()),
                    key=lambda entry: entry.stat().st_mtime_ns,
                    reverse=True,
                )
                for entry in entries[_SATELLITE_CACHE_LIMIT - 1:]:
                    entry.unlink(missing_ok=True)
            return {**payload, "cached": False}

    def _delete_satellite_cache(self, map_id):
        with self._satellite_lock:
            cache_dir = self._satellite_cache_dir()
            key = self._satellite_key(map_id)
            for entry in cache_dir.glob(f"{key}__*.json"):
                entry.unlink(missing_ok=True)
            # Older cache filenames included the ID directly.
            for entry in cache_dir.glob("*.json"):
                if not entry.name.startswith(f"{map_id}__") or entry.is_symlink() or not entry.is_file():
                    continue
                try:
                    payload = json.loads(entry.read_text(encoding="utf-8"))
                    if isinstance(payload, dict) and payload.get("map_id") == map_id:
                        entry.unlink(missing_ok=True)
                except (OSError, ValueError):
                    continue

    async def satellite(self, request):
        if self._satellite_request.locked():
            return JSONResponse({"ok": False, "detail": "Satellite imagery is already being prepared"}, status_code=503)
        async with self._satellite_request:
            snapshot = await asyncio.to_thread(self.clients.outdoor, "get_map")
            if not snapshot.get("ok"):
                return JSONResponse({"ok": False, "detail": snapshot.get("detail", "Outdoor map unavailable")}, status_code=503)
            try:
                result = await asyncio.to_thread(self._satellite_payload, snapshot)
                return JSONResponse({"ok": True, "cached": result["cached"], "image": result["image"],
                                     "x": result["x"], "y_top": result["y_top"],
                                     "width": result["width"], "height": result["height"]})
            except (ValueError, OSError) as error:
                return JSONResponse({"ok": False, "detail": str(error)}, status_code=502)

    async def operation(self, request):
        op = request.path_params["op"]
        if op not in ("capture", "preview_merge", "apply_merge", "plan_route", "execute", "cancel", "chassis", "heading-calibration"):
            return JSONResponse(dict(ok=False, detail="Unknown outdoor operation"), status_code=404)
        try:
            body = await request.json()
            if not isinstance(body, dict):
                raise ValueError("Expected an object")
            async with self.lock:
                if op == 'heading-calibration':
                    if not self.navigation:
                        raise ValueError('Heading calibration is disabled in this deployment')
                    if body.get('action') in ('prepare', 'start'):
                        mapping = await asyncio.to_thread(self.clients.outdoor, 'status')
                        if not mapping.get('ok') or (mapping.get('session') or {}).get('state') in ('recording', 'paused'):
                            raise ValueError('Finish map capture first')
                    result = await asyncio.to_thread(self.navigation.calibrate_heading, body)
                elif op == "chassis":
                    if not self.navigation:
                        raise ValueError("Outdoor execution is not configured")
                    result = await asyncio.to_thread(self.navigation.control_chassis, body)
                elif op == "execute":
                    result = await self.execute(body)
                elif op == "cancel":
                    if not self.navigation:
                        raise ValueError("Outdoor execution is not configured")
                    result = {"ok":True,"task":await asyncio.to_thread(self.navigation.cancel,body.get("run_id"))}
                else:
                    if op == "capture" and body.get("action") in ("start", "resume"):
                        await self.navigation_idle()
                    if op == "plan_route" and self.navigation and not body.get("start"):
                        try:
                            nav = await asyncio.to_thread(self.navigation.status)
                            if nav.get("coordinate_reference_matches_map") and nav.get("pose",{}) and 0 <= nav["pose"].get("age_s",99.) < 1.:
                                body = {**body,"start":{k:nav["pose"][k] for k in ("x","y")}}
                        except Exception:
                            pass  # Mapping can still preview from its own fresh GNSS input.
                    result = await asyncio.to_thread(self.clients.outdoor, op, body)
                    if result.get("ok") and op == "plan_route":
                        token = uuid.uuid4().hex
                        self.previews[token] = (time.monotonic(),dict(body),dict(result))
                        while len(self.previews)>16:self.previews.popitem(last=False)
                        result["preview_id"] = token
                    if result.get("ok") and op == "capture" and body.get("action") == "start" and body.get("new_map"):
                        self.startup_map_loaded = True
                        self.binding.clear()
                        self.binding.update(map_type="outdoor", map_id=None, mode="mapping")
                        if self.annotations:
                            self.annotations.rebind(".live-outdoor-" + uuid.uuid4().hex)
                        self.hold["reason"] = "An outdoor draft is being collected; load a saved map before editing semantics"
            return JSONResponse(result, status_code=200 if result.get("ok") else 409)
        except (ValueError, KeyError) as error:
            return JSONResponse(dict(ok=False, detail=str(error)), status_code=400)

    async def execute(self, body):
        if not self.navigation:
            raise ValueError("Outdoor execution is not configured")
        token = body.get("preview_id")
        if token not in self.previews:
            raise ValueError("Preview this goal again before execution")
        created, payload, planned = self.previews[token]
        if time.monotonic()-created>120.:
            raise ValueError("Preview expired; preview this goal again")
        current = await asyncio.to_thread(self.clients.outdoor,"get_map")
        if (not current.get("ok") or current["map_id"]!=planned["map_id"]
                or current["version"]!=planned["version"]):
            raise ValueError("Loaded map changed; preview again")
        state = await asyncio.to_thread(self.clients.outdoor,"status")
        if (state.get("session") or {}).get("state") in ("recording","paused"):
            raise ValueError("Finish recording before navigation")
        nav = await asyncio.to_thread(self.navigation.status)
        if not nav.get("ready") or not nav.get("pose"):
            raise ValueError("Navigation is not ready: "+str(nav.get("not_ready_reasons",[])))
        payload = {**payload,"start":{k:nav["pose"][k] for k in ("x","y")}}
        route = await asyncio.to_thread(self.clients.outdoor,"plan_route",payload)
        if not route.get("ok"):
            raise ValueError(route.get("detail","Planning failed"))
        source = {"preview_id":token,"map_id":planned["map_id"],"version":planned["version"],
                  "goal":planned["goal"]}
        accepted = await asyncio.to_thread(self.navigation.submit_reference,route,body.get("request_id"),source)
        return {"ok":True,**accepted,"route":{**route,**accepted,"preview_id":token}}

    async def _semantic_map(self):
        if self.binding.get("map_type") != "outdoor" or self.hold.get("reason"):
            raise ValueError("Load a saved outdoor route map in Scene")
        snapshot = await asyncio.to_thread(self.clients.outdoor, "get_map")
        if not snapshot.get("ok") or any(
            snapshot.get(key) != self.binding.get(key) for key in ("map_id", "version")
        ):
            raise ValueError("The loaded outdoor map has changed")
        annotations = (self.annotations.list_json()
                       if self.annotations and self.annotations.map_id == snapshot["map_id"] else [])
        return snapshot, targets(snapshot, annotations)

    async def list_outdoor_targets(self):
        await self.synchronize()
        async with self.lock:
            snapshot, available = await self._semantic_map()
            result = []
            for target_id, value in available.items():
                point = representative(value)
                x, y = point if point is not None else (0., 0.)
                result.append(dict(target_id=target_id, name=value["name"], kind=value["kind"],
                                   enabled=value["enabled"] and point is not None,
                                   position_known=point is not None, x=x, y=y))
            pose = None
            if self.navigation:
                try:
                    nav = await asyncio.to_thread(self.navigation.status)
                    if nav.get("coordinate_reference_matches_map"):
                        sample = nav.get("pose") or {}
                        if 0 <= sample.get("age_s", 99.) < 1.:
                            pose = sample
                except Exception as error:
                    logging.getLogger(__name__).debug("Outdoor pose unavailable: %s", error)
            return dict(map_id=snapshot["map_id"], map_version=snapshot["version"], targets=result,
                        robot_pose_known=pose is not None, robot_x=pose["x"] if pose else 0.,
                        robot_y=pose["y"] if pose else 0.)

    async def resolve_outdoor_target(self, map_id, map_version, target_id):
        if not self.navigation:
            raise ValueError("Outdoor execution is not configured")
        await self.synchronize()
        async with self.lock:
            snapshot, available = await self._semantic_map()
            if (map_id, map_version) != (snapshot["map_id"], snapshot["version"]):
                raise ValueError("The outdoor map has changed. Read its targets again.")
            target = available.get(target_id)
            if not target or not target["enabled"]:
                raise ValueError("Select a current, enabled outdoor map target")
            await self.idle()
            nav = await asyncio.to_thread(self.navigation.status)
            if not nav.get("ready") or not nav.get("pose"):
                raise ValueError("Navigation is not ready: " + str(nav.get("not_ready_reasons", [])))
            start = {key: nav["pose"][key] for key in ("x", "y")}
            failure = "The target has no measured road inside it"
            for x, y in route_candidates(target, snapshot)[:8]:
                route = await asyncio.to_thread(self.clients.outdoor, "plan_route", {
                    "map_id": map_id, "version": map_version, "start": start, "goal": {"x": x, "y": y},
                })
                if not route.get("ok"):
                    failure = route.get("detail") or "Route planning failed"
                    continue
                goal = route["goal"]
                if target["kind"] == "region" and not point_in_polygon(goal["x"], goal["y"], target["points"]):
                    failure = "The planned goal falls outside the selected outdoor region"
                    continue
                return await asyncio.to_thread(self.navigation.reference_request, route, uuid.uuid4().hex)
            raise ValueError(failure)

    async def save(self, map_id, body):
        await self.idle()
        snapshot = await asyncio.to_thread(self.clients.outdoor, "get_map", {"draft": True})
        if not snapshot.get("ok"):
            return JSONResponse(snapshot, status_code=409)
        result = await asyncio.to_thread(self.clients.standard, "outdoor", "save_map",
                                         {"map_id": map_id, "note": body.get("note", "")})
        if result.get("ok"):
            snapshot["map_id"] = map_id
            if self.meta:
                await asyncio.to_thread(self.meta.write_routes, map_id, snapshot)
            parent = snapshot.get("parent_map_id")
            if parent and self.annotations:
                await asyncio.to_thread(self.annotations.copy_map, parent, map_id, generation=None)
        return JSONResponse(result, status_code=200 if result.get("ok") else 409)

    async def load(self, map_id, body):
        await self.idle()
        expected = await asyncio.to_thread(self.clients.outdoor, "get_map", {"map_id": map_id})
        if not expected.get("ok"):
            return JSONResponse(expected, status_code=409)
        self.hold["reason"] = "Outdoor map loading has not completed"
        result = await asyncio.to_thread(self.clients.standard, "outdoor", "load_map",
            {"map_id": map_id, "mode": "localization", "has_initial_pose": bool(body.get("has_initial_pose", False))})
        if not result.get("ok"):
            return JSONResponse(result, status_code=409)
        snapshot = await asyncio.to_thread(self.clients.outdoor, "get_map")
        if snapshot.get("map_id") != map_id or snapshot.get("version") != expected.get("version"):
            return JSONResponse(dict(ok=False, detail="Loaded route identity/version did not match"), status_code=502)
        status = await asyncio.to_thread(self.clients.outdoor, "status")
        await self.bind(snapshot, status)
        self.startup_map_loaded = True
        return JSONResponse(dict(ok=True, detail="Outdoor route map ready", map_id=map_id,
                                 version=snapshot["version"]))

    async def delete(self, map_id, body):
        await self.idle()
        if self.binding.get("map_type") == "outdoor" and self.binding.get("map_id") == map_id:
            raise ValueError("Load another map before deleting this one")
        result = await asyncio.to_thread(self.clients.standard, "outdoor", "delete_map", {"map_id": map_id})
        if result.get("ok"):
            if self.annotations:
                self.annotations.delete_map(map_id)
            if self.meta:
                self.meta.delete(map_id)
                await asyncio.to_thread(self._delete_satellite_cache, map_id)
        return JSONResponse(result, status_code=200 if result.get("ok") else 409)

    def routes(self, page):
        async def outdoor_page(request):
            return HTMLResponse(page())
        async def costmap(request):
            layer = request.path_params['layer']
            if layer not in ('global', 'local'):
                return JSONResponse({'ok': False, 'detail': 'Unknown costmap layer'}, status_code=404)
            if self.navigation is None:
                return JSONResponse({'ok': False, 'detail': 'Navigation is not configured'}, status_code=503)
            try:
                result = await asyncio.to_thread(self.navigation.costmap, layer)
                return JSONResponse(result, headers={'Cache-Control': 'no-store'})
            except (ValueError, OSError) as error:
                return JSONResponse({'ok': False, 'detail': str(error)}, status_code=503)
        async def clouds(request):
            if self.navigation is None:
                return JSONResponse({'ok': False, 'detail': 'Navigation is not configured'}, status_code=503)
            try:
                result = await asyncio.to_thread(self.navigation.clouds)
                return JSONResponse(result, headers={'Cache-Control': 'no-store'})
            except (ValueError, OSError) as error:
                return JSONResponse({'ok': False, 'detail': str(error)}, status_code=503)
        return [Route("/outdoor", outdoor_page, methods=["GET"]),
                Route("/api/outdoor/state", self.state, methods=["GET"]),
                Route("/api/outdoor/satellite", self.satellite, methods=["GET"]),
                Route("/api/outdoor/costmaps/{layer}", costmap, methods=["GET"]),
                Route("/api/outdoor/clouds", clouds, methods=["GET"]),
                Route("/api/outdoor/{op}", self.operation, methods=["POST"])]
