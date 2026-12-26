from __future__ import annotations

import asyncio
import hashlib
import json
import re
from urllib.parse import quote, unquote, urljoin, urlsplit
from uuid import UUID

import anyio
import httpx
from fastapi import APIRouter, Header, HTTPException, Request, Response, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, StreamingResponse
from websockets.asyncio.client import connect as websocket_connect
from websockets.exceptions import ConnectionClosed

from .link_registry import SEGMENT, LinkPatch, LinkRegistry, ManualLink, safe_path


ROOT_PANEL_ROUTE = "/api/v1/panel-root/{owner_id}/{name}/{path:path}"

# Map operations wait for multiple backend calls before sending response headers.
MAP_POST_READ_TIMEOUTS = {
    **{
        (owner_id, "map", route): timeout
        for owner_id in ("com.robonix.service.mapping", "robonix.service.mapping")
        for route, timeout in (
            ("api/switch_mode", 150),
            ("api/reset", 150),
            ("api/load", 420),
            ("api/save", 330),
        )
    },
    ("com.robonix.system.scene", "scene", "api/maps/load"): 300,
    ("com.robonix.system.scene", "scene", "api/maps/save"): 330,
}


def root_panel_origin(request):
    if not request.scope["path"].startswith("/api/v1/panel-root/"):
        return None
    try:
        raw = request.headers.get("x-robonix-panel-origin", "")
        url = httpx.URL(raw)
        if (url.scheme == "http" and url.host and url.port and not url.userinfo
                and url.path == "/" and not url.query and not url.fragment
                and raw == str(url).rstrip("/")):
            return raw
    except httpx.InvalidURL:
        pass
    raise HTTPException(400, "Expected a panel origin")


def panel_target(entry, path, scope, root):
    target = httpx.URL(entry.data.upstream_url + quote(path, safe="/"))
    raw_path = scope.get("raw_path", b"").split(b"/", 6)
    if root and len(raw_path) == 7:
        base_path = httpx.URL(entry.data.upstream_url).raw_path.rstrip(b"/")
        target = target.copy_with(raw_path=base_path + b"/" + raw_path[-1])
    return target.copy_with(query=scope["query_string"] or None)


class LinkConnections:
    def __init__(self):
        self.events = {}
        self.media_sessions = {}

    def revoked(self, key):
        return self.events.setdefault(key, asyncio.Event())

    async def revoke(self, key, client):
        if event := self.events.pop(key, None):
            event.set()
        sessions = self.media_sessions.pop(key, set())
        if sessions:
            await asyncio.gather(*(client.delete(url) for url in sessions), return_exceptions=True)

    async def bridge(self, revoked, *flows):
        tasks = {asyncio.create_task(flow) for flow in (*flows, revoked.wait())}
        try:
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
        finally:
            for task in tasks:
                task.cancel()
            with anyio.CancelScope(shield=True):
                await asyncio.gather(*tasks, return_exceptions=True)



class PanelResponse(StreamingResponse):
    def __init__(self, upstream: httpx.Response, revoked: asyncio.Event, **kwargs):
        super().__init__(self.chunks(upstream, revoked), status_code=upstream.status_code, **kwargs)
        self.upstream = upstream

    @staticmethod
    async def chunks(upstream, revoked):
        iterator = upstream.aiter_raw()
        stopped = asyncio.create_task(revoked.wait())
        try:
            while not revoked.is_set():
                item = asyncio.create_task(anext(iterator))
                try:
                    done, _ = await asyncio.wait({item, stopped}, return_when=asyncio.FIRST_COMPLETED)
                    if stopped in done:
                        break
                    yield item.result()
                except StopAsyncIteration:
                    break
                finally:
                    if not item.done():
                        item.cancel()
                    await asyncio.gather(item, return_exceptions=True)
        finally:
            stopped.cancel()
            await asyncio.gather(stopped, return_exceptions=True)

    async def __call__(self, scope, receive, send):
        try:
            await super().__call__(scope, receive, send)
        finally:
            await self.upstream.aclose()


PANEL_HEADERS = {
    "content-type", "content-length", "content-encoding", "content-language",
    "etag", "last-modified", "content-range", "accept-ranges",
    "content-security-policy", "cache-control", "vary",
    "grpc-status", "grpc-message", "grpc-status-details-bin",
}



_PANEL_RUNTIME = r"""<script>
(function () {
  var prefix = __PREFIX__;
  if (!prefix) return;
  window.__ROBONIX_PANEL_PREFIX__ = prefix;
  var fix = function (value) {
    if (typeof value !== "string" || value.charAt(0) !== "/" || value.charAt(1) === "/") return value;
    if (value === prefix || value.indexOf(prefix + "/") === 0) return value;
    return prefix + value;
  };
  var fixWs = function (value) {
    if (typeof value !== "string") return value;
    var match = value.match(/^(wss?:\/\/[^/]+)(\/.*)$/);
    return match ? match[1] + fix(match[2]) : fix(value);
  };
  var nativeFetch = window.fetch;
  window.fetch = function (input, init) {
    if (typeof input === "string") input = fix(input);
    return nativeFetch.call(this, input, init);
  };
  var NativeWebSocket = window.WebSocket;
  var PatchedWebSocket = function (url, protocols) {
    return protocols === undefined
      ? new NativeWebSocket(fixWs(url))
      : new NativeWebSocket(fixWs(url), protocols);
  };
  PatchedWebSocket.prototype = NativeWebSocket.prototype;
  ["CONNECTING", "OPEN", "CLOSING", "CLOSED"].forEach(function (key) {
    PatchedWebSocket[key] = NativeWebSocket[key];
  });
  window.WebSocket = PatchedWebSocket;
  var NativeEventSource = window.EventSource;
  if (NativeEventSource) {
    window.EventSource = function (url, config) { return new NativeEventSource(fix(url), config); };
  }
  var nativeOpen = XMLHttpRequest.prototype.open;
  XMLHttpRequest.prototype.open = function (method, url) {
    var args = Array.prototype.slice.call(arguments);
    args[1] = fix(url);
    return nativeOpen.apply(this, args);
  };
  try {
    var src = Object.getOwnPropertyDescriptor(HTMLImageElement.prototype, "src");
    Object.defineProperty(HTMLImageElement.prototype, "src", {
      configurable: true,
      enumerable: src.enumerable,
      get: src.get,
      set: function (value) { src.set.call(this, fix(value)); },
    });
  } catch (error) { /* older engines keep absolute image URLs */ }
})();
</script>"""

_PANEL_ATTR = re.compile(r'(\b(?:src|href|action|poster)\s*=\s*["\'])(/(?!/)[^"\']*)', re.IGNORECASE)
_PANEL_CSS_URL = re.compile(r'url\(\s*(["\']?)(/(?!/)[^)"\']*)\1\s*\)', re.IGNORECASE)
_PANEL_BASE_TAG = re.compile(r"<base\b[^>]*>", re.IGNORECASE)


def _panel_prefixed(url: str, prefix: str) -> str:
    return url == prefix or url.startswith(prefix + "/")


def _rewrite_panel_html(text: str, prefix: str) -> str:
    """Root-absolute asset URLs break under /panels/...; rewrite them and teach
    runtime requests (fetch/XHR/sockets/images) about the prefix."""
    text = _PANEL_BASE_TAG.sub("", text)

    def attr(match):
        url = match.group(2)
        if _panel_prefixed(url, prefix):
            return match.group(0)
        return match.group(1) + prefix + url

    def css(match):
        url = match.group(2)
        if _panel_prefixed(url, prefix):
            return match.group(0)
        return "url(" + match.group(1) + prefix + url + match.group(1) + ")"

    text = _PANEL_ATTR.sub(attr, text)
    text = _PANEL_CSS_URL.sub(css, text)
    import_map = ('<script type="importmap">{"imports":{'
                  f'"/assets/":"{prefix}/assets/","/static/":"{prefix}/static/"'
                  '}}</script>')
    boot = import_map + _PANEL_RUNTIME.replace("__PREFIX__", json.dumps(prefix))
    head = re.search(r"<head\b[^>]*>", text, re.IGNORECASE)
    if head:
        return text[:head.end()] + boot + text[head.end():]
    return boot + text


def _rewrite_panel_js(text: str, prefix: str) -> str:
    """Static builds normally use root-absolute bundle paths (/assets/, /static/).
    Prefix those literals so dynamic imports resolve through the panel path."""
    for root in ("/assets/", "/static/"):
        text = text.replace('"' + root, '"' + prefix + root)
        text = text.replace("'" + root, "'" + prefix + root)
    return text


def _rewrite_panel_css(text: str, prefix: str) -> str:
    def css(match):
        url = match.group(2)
        if _panel_prefixed(url, prefix):
            return match.group(0)
        return "url(" + match.group(1) + prefix + url + match.group(1) + ")"

    return _PANEL_CSS_URL.sub(css, text)


def _panel_redirect(entry, location: str, target: str, *, prefix=None, origin=None) -> str:
    resolved = urlsplit(urljoin(str(target), location))
    base = urlsplit(entry.data.upstream_url)
    origins = {(base.scheme, base.netloc)}
    if origin:
        public = urlsplit(origin)
        origins.add((public.scheme, public.netloc))
    if (resolved.scheme, resolved.netloc) in origins:
        if not (resolved.path == base.path.rstrip("/") or resolved.path.startswith(base.path)) or not safe_path(resolved.path):
            raise HTTPException(502, "Panel redirect leaves the configured base path")
        location = (entry.proxy_prefix if prefix is None else prefix) + "/" + resolved.path[len(base.path):]
        if resolved.query:
            location += "?" + resolved.query
        if resolved.fragment:
            location += "#" + resolved.fragment
    elif entry.target:
        raise HTTPException(502, "Panel redirect leaves the approved target")
    return location


def websocket_origin_allowed(websocket):
    expected = (
        str(websocket.base_url).replace("wss://", "https://", 1).replace("ws://", "http://", 1).rstrip("/")
    )
    return websocket.headers.get("origin") in {None, expected}


async def read_panel_resource(upstream):
    chunks = []
    size = 0
    try:
        async for chunk in upstream.aiter_bytes():
            size += len(chunk)
            if size > 4 * 1024 * 1024:
                raise HTTPException(502, "Panel resource exceeds the rewrite size limit")
            chunks.append(chunk)
        return b"".join(chunks)
    finally:
        await upstream.aclose()


def link_routes(registry: LinkRegistry, media) -> APIRouter:
    router = APIRouter()
    connections = LinkConnections()

    def panel_entry(owner_id, name, path, *, root_origin=None):
        entry = registry.live(key_for(owner_id, name))
        if not entry or entry.data.kind != "http" or not safe_path(path):
            return None
        if root_origin:
            direct_manual_proxy = entry.source == "manual" and entry.target is not None
            registered_root_panel = (
                entry.source != "manual" and entry.target is None
                and httpx.URL(entry.data.upstream_url).path == "/"
            )
            if not (direct_manual_proxy or registered_root_panel):
                return None
        if entry.target and "%" in unquote(path):
            return None
        return entry

    def key_for(owner_id: str, name: str) -> tuple[str, str]:
        if (not SEGMENT.fullmatch(owner_id) or not SEGMENT.fullmatch(name)
                or ".." in owner_id or ".." in name):
            raise HTTPException(404, "Invalid link key")
        return owner_id, name

    @router.get("/api/v1/links")
    async def list_links(request: Request):
        manage = registry.can_manage
        return {"deployment_id": registry.deployment_id, "can_manage": manage,
                "links": registry.directory(request.url.hostname or "", include_disabled=manage)}

    @router.post("/api/v1/links", status_code=201)
    async def create_link(data: ManualLink, request: Request, idempotency_key: UUID = Header(),
                          x_robonix_deployment_id: str = Header("")):
        registry.require_management(x_robonix_deployment_id)
        entry = registry.create(idempotency_key, data)
        return entry.public(request.url.hostname or "", registry.status(entry))

    @router.patch("/api/v1/links/{owner_id}/{name}")
    async def update_link(owner_id: str, name: str, data: LinkPatch, request: Request,
                          if_match: str = Header(""),
                          x_robonix_deployment_id: str = Header("")):
        registry.require_management(x_robonix_deployment_id)
        key = key_for(owner_id, name)
        entry = registry.patch(key, if_match, data)
        await connections.revoke(key, request.app.state.panel_http)
        return entry.public(request.url.hostname or "", registry.status(entry))

    @router.delete("/api/v1/links/{owner_id}/{name}", status_code=204)
    async def remove_link(owner_id: str, name: str, request: Request, if_match: str = Header(""),
                          x_robonix_deployment_id: str = Header("")):
        registry.require_management(x_robonix_deployment_id)
        key = key_for(owner_id, name)
        registry.delete(key, if_match)
        await connections.revoke(key, request.app.state.panel_http)
        return Response(status_code=204)

    @router.api_route("/api/v1/media/{owner_id}/{name}/whep", methods=["POST", "PATCH", "DELETE"])
    async def whep(owner_id: str, name: str, request: Request, session: str = ""):
        entry = registry.live(key_for(owner_id, name))
        if not entry or entry.data.kind != "video":
            raise HTTPException(404, "Video link not found")
        revoked = connections.revoked(entry.key)
        media_url = entry.data.webrtc_url or media.webrtc_url(entry.data)
        if not media_url:
            raise HTTPException(404, "Video link not found")
        if request.method == "POST" and request.headers.get("content-type", "").split(";")[0].strip() != "application/sdp":
            raise HTTPException(415, "WHEP requires application/sdp")
        offer = await request.body()
        if request.method == "POST" and (not offer or len(offer) > 1_000_000):
            raise HTTPException(413, "Invalid WebRTC offer")
        try:
            target = media_url
            if request.method != "POST":
                if not session or not safe_path(session):
                    raise HTTPException(400, "Invalid WHEP session path")
                upstream_path = urlsplit(media_url).path
                session_root = upstream_path.rsplit("/", 1)[0] + "/"
                if not session.startswith(session_root):
                    raise HTTPException(400, "WHEP session path is outside the configured stream")
                target = str(httpx.URL(target).copy_with(path=session))
            upstream = await request.app.state.panel_http.request(
                request.method, target, content=offer,
                headers={key: request.headers[key] for key in ("content-type", "if-match")
                         if key in request.headers} | {"accept": "application/sdp"},
            )
        except httpx.HTTPError as exc:
            raise HTTPException(502, "WebRTC signaling upstream unavailable") from exc
        # Closing the peer can remove the session before DELETE arrives.
        if request.method == "DELETE" and upstream.status_code in {404, 410}:
            connections.media_sessions.get(entry.key, set()).discard(target)
            return Response(status_code=204, headers={"cache-control": "no-store"})
        if upstream.status_code not in ({200, 201} if request.method == "POST" else {200, 204}):
            raise HTTPException(502, f"WebRTC signaling upstream returned HTTP {upstream.status_code}")
        if request.method == "POST" and upstream.headers.get("content-type", "").split(";")[0].strip() != "application/sdp":
            raise HTTPException(502, "WebRTC signaling upstream returned an invalid answer")
        headers = {"cache-control": "no-store"}
        if upstream.headers.get("location"):
            resolved = urlsplit(urljoin(target, upstream.headers["location"]))
            base = urlsplit(media_url)
            if (resolved.scheme, resolved.netloc) != (base.scheme, base.netloc):
                raise HTTPException(502, "WHEP session escaped the configured upstream")
            if not resolved.path.startswith(urlsplit(media_url).path.rsplit("/", 1)[0] + "/"):
                raise HTTPException(502, "WHEP session escaped the configured upstream path")
            session_url = str(httpx.URL(media_url).copy_with(path=resolved.path))
            if revoked.is_set():
                await request.app.state.panel_http.delete(session_url)
                raise HTTPException(404, "Video Link was revoked")
            connections.media_sessions.setdefault(entry.key, set()).add(session_url)
            headers["location"] = f"/api/v1/media/{owner_id}/{name}/whep?session={quote(resolved.path, safe='')}"
        if request.method == "DELETE":
            connections.media_sessions.get(entry.key, set()).discard(target)
        return Response(upstream.content, status_code=upstream.status_code,
                        media_type="application/sdp" if request.method == "POST" else None,
                        headers=headers)

    @router.api_route(ROOT_PANEL_ROUTE, methods=["GET", "HEAD", "POST", "PUT", "PATCH", "DELETE", "OPTIONS"])
    @router.api_route("/panels/{owner_id}/{name}/{path:path}",
                      methods=["GET", "HEAD", "POST", "PUT", "PATCH", "DELETE", "OPTIONS"])
    async def panel(owner_id: str, name: str, path: str, request: Request):
        root_origin = root_panel_origin(request)
        entry = panel_entry(owner_id, name, path, root_origin=root_origin)
        if not entry:
            raise HTTPException(404, "Panel or resource not found")
        if entry.target and request.method not in entry.target.methods:
            raise HTTPException(403, "Method is not enabled for this target")
        origin = root_origin
        prefix = "" if root_origin else entry.proxy_prefix
        if request.method not in {"GET", "HEAD", "OPTIONS"}:
            expected_origin = root_origin or str(request.base_url).rstrip("/")
            caller = request.headers.get("origin")
            referer = request.headers.get("referer", "")
            if caller != expected_origin and (caller is not None or not referer.startswith(expected_origin + "/")):
                raise HTTPException(403, "Expected a same-origin panel request")
        revoked = connections.revoked(entry.key)
        target = panel_target(entry, path, request.scope, root_origin)
        headers = {key: request.headers[key] for key in (
            "accept", "range",
            "content-type", "authorization", "cookie", "accept-language",
            "x-requested-with",
        ) if key in request.headers}
        headers["x-forwarded-prefix"] = prefix
        if root_origin:
            if entry.source != "manual":
                headers["host"] = httpx.URL(root_origin).netloc.decode("ascii")
            for key in ("x-grpc-web", "x-user-agent", "grpc-timeout", "if-none-match", "if-modified-since"):
                if key in request.headers:
                    headers[key] = request.headers[key]
        if origin:
            # Studio/Gateway credentials must never travel to panel upstreams.
            headers.pop("authorization", None)
            headers.pop("cookie", None)
            headers["x-forwarded-host"] = httpx.URL(origin).netloc.decode()
            headers["x-forwarded-proto"] = httpx.URL(origin).scheme
            referer = request.headers.get("referer", "")
            if referer.startswith(origin + "/"):
                headers["referer"] = referer
        headers["accept-encoding"] = "identity"
        payload = None if request.method in {"GET", "HEAD"} else await request.body()
        client = request.app.state.panel_http
        extensions = {}
        if origin and headers.get("content-type", "").startswith("application/grpc-web"):
            # An idle Rerun feed can stay open until its Link is revoked.
            extensions["timeout"] = client.timeout.as_dict() | {"read": None}
        elif request.method == "POST" and (read := MAP_POST_READ_TIMEOUTS.get((owner_id, name, path))):
            extensions["timeout"] = client.timeout.as_dict() | {"read": read}
        configured = urlsplit(entry.data.upstream_url)
        base_paths = {configured.path, configured.path.rstrip("/")} if not path and configured.path != "/" else set()
        allowed_origins = {(configured.scheme, configured.netloc)}
        if origin:
            public = urlsplit(origin)
            allowed_origins.add((public.scheme, public.netloc))
        visited = {str(target)}
        try:
            while True:
                # Construct directly to avoid forwarding the shared client's cookie jar.
                upstream = await client.send(
                    httpx.Request(request.method, target, headers=headers, content=payload, extensions=extensions),
                    stream=True,
                )
                location = upstream.headers.get("location")
                if revoked.is_set() or not base_paths or not location or not 300 <= upstream.status_code < 400:
                    break
                resolved = urlsplit(urljoin(str(target), location))
                if ((resolved.scheme, resolved.netloc) not in allowed_origins or resolved.path not in base_paths
                        or (request.method not in {"GET", "HEAD"} and upstream.status_code not in {307, 308})):
                    break
                # Both upstream spellings map to the same public panel root.
                await upstream.aclose()
                target = target.copy_with(path=resolved.path, query=resolved.query.encode() or None)
                if str(target) in visited or len(visited) >= 4:
                    raise HTTPException(502, "Panel base path redirects in a loop")
                visited.add(str(target))
        except httpx.HTTPError as exc:
            if "text/html" in request.headers.get("accept", ""):
                return HTMLResponse(
                    '<!doctype html><html lang="en"><meta charset="utf-8">'
                    '<title>Panel temporarily unavailable</title>'
                    '<p>Panel temporarily unavailable</p></html>',
                    status_code=502, headers={"cache-control": "no-store"},
                )
            raise HTTPException(502, "Panel temporarily unavailable") from exc

        if revoked.is_set():
            await upstream.aclose()
            raise HTTPException(404, "Panel was revoked")
        headers = {key: value for key, value in upstream.headers.items() if key in PANEL_HEADERS}
        headers["cache-control"] = "no-store"
        # Panels are embedded by design; an upstream that forbids framing would
        # otherwise render blank (and Chrome then denies storage to the frame).
        csp = headers.get("content-security-policy")
        if csp and (root_origin or not origin):
            kept = [part for part in csp.split(";")
                    if part.strip() and not part.strip().lower().startswith("frame-ancestors")]
            if kept:
                headers["content-security-policy"] = "; ".join(kept)
            else:
                headers.pop("content-security-policy", None)
        location = upstream.headers.get("location")
        if location and 300 <= upstream.status_code < 400:
            try:
                headers["location"] = _panel_redirect(entry, location, target, prefix=prefix, origin=root_origin)
            except HTTPException:
                await upstream.aclose()
                raise

        if request.method == "HEAD" or upstream.status_code in {204, 304}:
            await upstream.aclose()
            return Response(status_code=upstream.status_code, headers=headers)

        content_type = upstream.headers.get("content-type", "").lower()
        rewritable = ("text/html", "text/css", "javascript", "ecmascript")
        if not origin and upstream.status_code < 300 and any(kind in content_type for kind in rewritable):
            try:
                raw = await asyncio.wait_for(read_panel_resource(upstream), timeout=10)
            except (TimeoutError, httpx.HTTPError) as exc:
                raise HTTPException(502, "Panel resource could not be read") from exc
            if revoked.is_set():
                raise HTTPException(404, "Panel was revoked")
            text = raw.decode("utf-8", "replace")
            if "text/html" in content_type:
                text = _rewrite_panel_html(text, prefix)
                media_type = "text/html; charset=utf-8"
            elif "text/css" in content_type:
                text = _rewrite_panel_css(text, prefix)
                media_type = "text/css; charset=utf-8"
            else:
                text = _rewrite_panel_js(text, prefix)
                media_type = "text/javascript; charset=utf-8"
            for key in ("content-length", "content-encoding", "content-range", "etag", "last-modified"):
                headers.pop(key, None)
            if "text/html" not in content_type:
                etag = '"' + hashlib.sha256(text.encode("utf-8")).hexdigest() + '"'
                headers["cache-control"] = upstream.headers.get("cache-control", "private, max-age=0, must-revalidate")
                headers["etag"] = etag
                if request.headers.get("if-none-match") == etag:
                    return Response(status_code=304, headers=headers)
            return Response(text.encode("utf-8"), status_code=upstream.status_code,
                            media_type=media_type, headers=headers)

        return PanelResponse(upstream, revoked, headers=headers)

    @router.websocket(ROOT_PANEL_ROUTE)
    @router.websocket("/panels/{owner_id}/{name}/{path:path}")
    async def panel_websocket(websocket: WebSocket, owner_id: str, name: str, path: str):
        try:
            root_origin = root_panel_origin(websocket)
        except HTTPException:
            await websocket.close(code=4403)
            return
        if (websocket.headers.get("origin") not in {None, root_origin}
                if root_origin else not websocket_origin_allowed(websocket)):
            await websocket.close(code=4403)
            return
        entry = panel_entry(owner_id, name, path, root_origin=root_origin)
        if not entry:
            await websocket.close(code=4404)
            return
        if entry.target and not entry.target.websocket:
            await websocket.close(code=4403)
            return
        revoked = connections.revoked(entry.key)

        upstream = panel_target(entry, path, websocket.scope, root_origin)
        target = upstream.copy_with(scheme="wss" if upstream.scheme == "https" else "ws")
        headers = {
            "Origin": str(websocket.headers.get("origin", "")),
            "X-Forwarded-Prefix": "" if root_origin else entry.proxy_prefix,
        }
        if root_origin:
            headers["X-Forwarded-Host"] = httpx.URL(root_origin).netloc.decode("ascii")
        try:
            async with websocket_connect(str(target), additional_headers=headers,
                                         subprotocols=websocket.scope.get("subprotocols") if root_origin else None,
                                         open_timeout=5, close_timeout=2) as upstream_ws:
                if revoked.is_set():
                    await websocket.close(code=4404)
                    return
                await websocket.accept(subprotocol=upstream_ws.subprotocol if root_origin else None)

                async def client_to_upstream():
                    while True:
                        message = await websocket.receive()
                        if message["type"] == "websocket.disconnect":
                            return
                        if message.get("text") is not None:
                            await upstream_ws.send(message["text"])
                        elif message.get("bytes") is not None:
                            await upstream_ws.send(message["bytes"])

                async def upstream_to_client():
                    async for message in upstream_ws:
                        if isinstance(message, str):
                            await websocket.send_text(message)
                        else:
                            await websocket.send_bytes(message)

                await connections.bridge(revoked, client_to_upstream(), upstream_to_client())
                if revoked.is_set():
                    await websocket.close(code=4404)
        except (WebSocketDisconnect, OSError, TimeoutError, ConnectionClosed):
            if websocket.application_state.value == "connected" and websocket.client_state.value == "connected":
                await websocket.close(code=1011)

    @router.websocket("/api/v1/desktop/{owner_id}/{name}/ws")
    async def desktop(websocket: WebSocket, owner_id: str, name: str):
        if not websocket_origin_allowed(websocket):
            await websocket.close(code=4403)
            return
        entry = registry.live(key_for(owner_id, name))
        if not entry or entry.data.kind != "desktop":
            await websocket.close(code=4404)
            return
        revoked = connections.revoked(entry.key)
        target = httpx.URL(entry.data.upstream_url)
        try:
            reader, writer = await asyncio.open_connection(target.host, target.port)
        except (OSError, TimeoutError):
            await websocket.close(code=1011)
            return

        if revoked.is_set():
            writer.close()
            await writer.wait_closed()
            await websocket.close(code=4404)
            return
        await websocket.accept()

        async def client_to_vnc():
            while True:
                message = await websocket.receive()
                if message["type"] == "websocket.disconnect":
                    return
                payload = message.get("bytes")
                if payload is None:
                    await websocket.close(code=1003)
                    return
                writer.write(payload)
                await writer.drain()

        async def vnc_to_client():
            while True:
                payload = await reader.read(65536)
                if not payload:
                    return
                await websocket.send_bytes(payload)

        try:
            await connections.bridge(revoked, client_to_vnc(), vnc_to_client())
        except (WebSocketDisconnect, OSError, ConnectionClosed):
            pass
        finally:
            writer.close()
            try:
                await writer.wait_closed()
            except OSError:
                pass
            if websocket.application_state.value == "connected":
                await websocket.close()

    return router
