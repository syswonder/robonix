import unittest
import asyncio
import os
import tempfile
from threading import Event, Thread
from urllib.parse import urlsplit
from uuid import uuid4
from pathlib import Path
from unittest.mock import patch

import httpx
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect
from websockets.exceptions import ConnectionClosed
from websockets.sync.server import serve

from client_gateway.app import create_app
from client_gateway.capabilities import Capabilities
from client_gateway.config import GatewayConfig


class TestLinks(unittest.TestCase):
    def test_listener_accepts_remote_clients_without_a_token_by_default(self):
        with patch.dict(os.environ, {}, clear=True):
            config = GatewayConfig()
            self.assertEqual(config.host, "0.0.0.0")
            self.assertIsNone(config.authorization)
            self.assertEqual(GatewayConfig(host="127.0.0.1").host, "127.0.0.1")

    def test_token_guards_http_and_websocket_without_reaching_panel_upstream(self):
        token = "a" * 64
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gateway.token"
            path.write_text(token + "\n")
            with patch.dict(os.environ, {"ROBONIX_GATEWAY_TOKEN_FILE": str(path)}):
                config = GatewayConfig(host="0.0.0.0", fixed_links=[{
                    "owner_id": "map", "name": "view", "title": "Map",
                    "upstream_url": "http://127.0.0.1:8091/",
                }])
        authorization = {"Authorization": "Bearer " + token}

        def upstream(request):
            self.assertNotIn("authorization", request.headers)
            return httpx.Response(200, headers={"Content-Type": "text/html"}, content="upstream panel")

        app = create_app(config, Capabilities(None, "test", config), panel_transport=httpx.MockTransport(upstream))
        with TestClient(app) as client:
            for headers in ({}, {"Authorization": "Bearer wrong"}):
                self.assertEqual(client.get("/api/v1/catalog", headers=headers).status_code, 401)
                self.assertEqual(client.post("/api/v1/controllers/base/command", headers=headers).status_code, 401)
                with self.assertRaises(WebSocketDisconnect), client.websocket_connect("/api/v1/sources/ws", headers=headers):
                    self.fail("Unauthenticated WebSocket was accepted")
            catalog = client.get("/api/v1/catalog", headers=authorization)
            self.assertEqual(catalog.status_code, 200)
            self.assertNotIn(token, catalog.text)
            panel = client.get("/panels/map/view/", headers=authorization)
            self.assertEqual(panel.status_code, 200)
            self.assertIn("upstream panel", panel.text)
            self.assertNotIn(token, panel.text)
            with client.websocket_connect("/api/v1/rpc/missing/stream", headers=authorization) as websocket:
                websocket.send_json({})
                self.assertEqual(websocket.receive()["code"], 4404)

    def test_registered_http_addresses_are_published_without_client_input(self):
        upstreams = ["http://127.0.0.1:8091/map/", "http://localhost:8092/scene/",
                     "http://[::1]:8093/view/", "http://0.0.0.0:8094/",
                     "https://metrics.local:8443/dashboard/"]
        config = GatewayConfig(fixed_links=[{
            "owner_id":"registered", "name":str(index), "title":"Panel", "upstream_url":url,
        } for index,url in enumerate(upstreams)])
        app = create_app(config, Capabilities(None, "test", config))
        with TestClient(app, base_url="http://192.0.2.20:7870") as client:
            links = client.get("/api/v1/links").json()["links"]
            self.assertEqual([link["direct_url"] for link in links], [
                "http://192.0.2.20:8091/map/", "http://192.0.2.20:8092/scene/",
                "http://192.0.2.20:8093/view/", "http://192.0.2.20:8094/",
                "https://metrics.local:8443/dashboard/",
            ])
        with TestClient(app, base_url="http://gateway:7870") as client:
            link = client.get("/api/v1/links", headers={"host":"[2001:db8::20]:7870"}).json()["links"][2]
            self.assertEqual(link["direct_url"], "http://[2001:db8::20]:8093/view/")

    def test_explicit_direct_url_and_transformed_assets_revalidate(self):
        config = GatewayConfig(fixed_links=[{
            "owner_id": "owner", "name": "web", "title": "Web",
            "upstream_url": "http://127.0.0.1:9999/",
            "direct_url": "http://robot.local:8091/",
        }])
        def upstream(request):
            return httpx.Response(200, content=b'fetch("/static/data")', headers={
                "content-type": "text/javascript", "cache-control": "public, max-age=60"})
        app = create_app(config, Capabilities(None, "test", config), panel_transport=httpx.MockTransport(upstream))
        with TestClient(app) as client:
            link = client.get("/api/v1/links").json()["links"][0]
            self.assertEqual(link["direct_url"], "http://robot.local:8091/")
            path = link["panel_path"] + "app.js"
            first = client.get(path)
            self.assertIn("/panels/owner/web/static/data", first.text)
            self.assertEqual(first.headers["cache-control"], "public, max-age=60")
            self.assertEqual(client.get(path, headers={"if-none-match": first.headers["etag"]}).status_code, 304)

    def test_rtsp_video_url_can_be_derived_by_the_managed_media_supervisor(self):
        from client_gateway.media import MediaSupervisor

        config = GatewayConfig(
            media_enabled=True,
            media_signaling_base="http://127.0.0.1:8889",
            fixed_links=[{
                "owner_id": "camera.package", "name": "front", "title": "Front",
                "kind": "video", "upstream_url": "rtsp://camera.local:554/front",
            }],
        )
        media = MediaSupervisor(config, config.fixed_links)
        self.assertEqual(media.webrtc_url(config.fixed_links[0]),
                         f"http://127.0.0.1:8889/{media.stream_path(config.fixed_links[0])}/whep")
        self.assertEqual(media.status()["state"], "unavailable")

    def test_media_supervisor_reaps_converter_and_server_processes(self):
        from client_gateway.media import MediaSupervisor

        class Process:
            def __init__(self):
                self.returncode = None
                self.terminated = False

            def terminate(self):
                self.terminated = True
                self.returncode = 0

            async def wait(self):
                return self.returncode

        config = GatewayConfig(media_enabled=True, fixed_links=[{
            "owner_id": "owner", "name": "front", "title": "Front",
            "kind": "video", "upstream_url": "rtsp://camera.local:554/front",
        }])
        media = MediaSupervisor(config, config.fixed_links)
        server, publisher = Process(), Process()
        media.process = server
        media.publishers["owner/front"] = publisher
        with tempfile.NamedTemporaryFile(delete=False) as handle:
            media.config_path = Path(handle.name)
        path = media.config_path
        asyncio.run(media.close())
        self.assertTrue(server.terminated)
        self.assertTrue(publisher.terminated)
        self.assertFalse(path.exists())

    def test_vnc_websocket_bridge_forwards_binary_frames(self):
        import socket
        import struct

        upstream_ready = Event()
        observed = {}

        def vnc_server(sock):
            connection, _ = sock.accept()
            with connection:
                connection.sendall(b"RFB 003.008\n")
                observed["client"] = connection.recv(12)
                upstream_ready.set()
                connection.sendall(b"\x01\x01")
                observed["security"] = connection.recv(2)

        server = socket.socket()
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        thread = Thread(target=vnc_server, args=(server,), daemon=True)
        thread.start()
        config = GatewayConfig(fixed_links=[{
            "owner_id": "desktop.package", "name": "office", "title": "Office",
            "kind": "desktop", "upstream_url": f"tcp://127.0.0.1:{server.getsockname()[1]}",
        }])
        app = create_app(config, Capabilities(None, "test", config))
        try:
            with TestClient(app) as client:
                link = client.get("/api/v1/links").json()["links"][0]
                self.assertEqual(link["kind"], "desktop")
                self.assertEqual(link["desktop_path"], "/api/v1/desktop/desktop.package/office/ws")
                with client.websocket_connect(link["desktop_path"]) as websocket:
                    self.assertEqual(websocket.receive_bytes(), b"RFB 003.008\n")
                    websocket.send_bytes(b"RFB 003.008\n")
                    self.assertEqual(websocket.receive_bytes(), b"\x01\x01")
                    websocket.send_bytes(b"\x01\x00")
            self.assertTrue(upstream_ready.wait(2))
            self.assertEqual(observed, {"client": b"RFB 003.008\n", "security": b"\x01\x00"})
        finally:
            server.close()
            thread.join(timeout=2)

    def test_whep_sdp_proxy_and_video_directory(self):
        seen = []

        def upstream(request):
            seen.append(request)
            if request.method == "POST":
                return httpx.Response(201, content=b"v=0\r\nanswer", headers={
                    "content-type": "application/sdp", "location": "/front/session/1",
                })
            return httpx.Response(204)

        config = GatewayConfig(fixed_links=[{
            "owner_id": "camera.package", "name": "front", "title": "Front camera",
            "kind": "video", "webrtc_url": "http://media.local:8889/front/whep",
            "upstream_url": "rtsp://camera.local:554/front",
        }])
        app = create_app(config, Capabilities(None, "test", config), panel_transport=httpx.MockTransport(upstream))
        with TestClient(app) as client:
            link = client.get("/api/v1/links").json()["links"][0]
            self.assertEqual(link["kind"], "video")
            self.assertEqual(link["media_path"], "/api/v1/media/camera.package/front/whep")
            response = client.post(link["media_path"], content=b"v=0\r\noffer",
                                   headers={"content-type": "application/sdp"})
            self.assertEqual(response.status_code, 201)
            self.assertEqual(response.headers["content-type"], "application/sdp")
            self.assertEqual(response.content, b"v=0\r\nanswer")
            self.assertEqual(seen[0].content, b"v=0\r\noffer")
            self.assertEqual(response.headers["location"],
                             "/api/v1/media/camera.package/front/whep?session=%2Ffront%2Fsession%2F1")
            session_url = response.headers["location"]
            self.assertEqual(client.patch(session_url, content=b"candidate",
                                          headers={"content-type": "application/trickle-ice-sdpfrag"}).status_code, 204)
            self.assertEqual(seen[-1].method, "PATCH")
            self.assertEqual(seen[-1].url.path, "/front/session/1")
            self.assertEqual(client.patch(link["media_path"] + "?session=%2Fadmin",
                                          content=b"candidate").status_code, 400)
            self.assertEqual(client.post(link["media_path"], content=b"bad",
                                         headers={"content-type": "text/plain"}).status_code, 415)

    def test_fixed_link_lifecycle_filter_and_duplicate_rejection(self):
        config = GatewayConfig(fixed_links=[{
            "owner_id": "demo.package", "name": "viewer", "title": "Viewer",
            "provider_id": "demo_instance", "upstream_url": "http://camera/viewer/",
        }])
        app = create_app(config, Capabilities(None, "test", config))
        with TestClient(app) as client:
            registry = app.state.link_registry
            self.assertEqual(client.get("/api/v1/links").json()["links"], [])
            registry.set_active_providers({"demo_instance"})
            self.assertEqual(len(client.get("/api/v1/links").json()["links"]), 1)
            registry.set_active_providers(set())
            self.assertEqual(client.get("/api/v1/links").json()["links"], [])
            registry.set_active_providers({"demo_instance"})
            self.assertEqual(len(client.get("/api/v1/links").json()["links"]), 1)

        with self.assertRaisesRegex(ValueError, "Duplicate fixed Link"):
            GatewayConfig(fixed_links=[{
                "owner_id": "demo.package", "name": "viewer", "title": "One",
                "upstream_url": "http://camera/one/",
            }, {
                "owner_id": "demo.package", "name": "viewer", "title": "Two",
                "upstream_url": "http://camera/two/",
            }])

    def test_websocket_panel_forwards_text_binary_and_query(self):
        ready = Event()
        observed = {}

        def upstream_handler(websocket):
            observed["path"] = urlsplit(websocket.request.path).path
            observed["query"] = urlsplit(websocket.request.path).query
            observed["prefix"] = websocket.request.headers.get("x-forwarded-prefix")
            observed["text"] = websocket.recv()
            websocket.send("reply:" + observed["text"])
            observed["binary"] = websocket.recv()
            websocket.send(observed["binary"] + b"!")

        server = serve(upstream_handler, "127.0.0.1", 0)
        thread = Thread(target=lambda: (ready.set(), server.serve_forever()), daemon=True)
        thread.start()
        self.assertTrue(ready.wait(2))
        port = server.socket.getsockname()[1]
        config = GatewayConfig(
            fixed_links=[{"owner_id": "owner", "name": "panel", "title": "Panel",
                          "upstream_url": f"http://127.0.0.1:{port}/panel/"}],
        )
        app = create_app(config, Capabilities(None, "test", config))
        try:
            with TestClient(app) as client:
                with client.websocket_connect("/panels/owner/panel/socket?token=a%2Fb") as ws:
                    ws.send_text("hello")
                    self.assertEqual(ws.receive_text(), "reply:hello")
                    ws.send_bytes(b"frame")
                    self.assertEqual(ws.receive_bytes(), b"frame!")
            self.assertEqual(observed, {
                "path": "/panel/socket", "query": "token=a%2Fb",
                "prefix": "/panels/owner/panel", "text": "hello", "binary": b"frame",
            })
        finally:
            server.shutdown()
            thread.join(timeout=2)

    def test_root_panel_websocket_preserves_query_and_subprotocol(self):
        origin = "http://127.0.0.1:47001"
        observed = []

        def echo(socket):
            observed.append((socket.request.path, socket.subprotocol))
            socket.send(socket.recv())
            socket.send(socket.recv())

        with serve(echo, "127.0.0.1", 0, subprotocols=["panel.v1"]) as server:
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            port = server.socket.getsockname()[1]
            config = GatewayConfig(fixed_links=[{"owner_id": "map", "name": "one", "title": "Map",
                                                 "upstream_url": f"http://127.0.0.1:{port}/"}])
            app = create_app(config, Capabilities(None, "test", config))
            try:
                with TestClient(app) as client:
                    with client.websocket_connect(
                        "/api/v1/panel-root/map/one/events?filter=a%2Fb",
                        headers={"origin": origin, "x-robonix-panel-origin": origin},
                        subprotocols=["panel.v1"],
                    ) as ws:
                        self.assertEqual(ws.accepted_subprotocol, "panel.v1")
                        ws.send_text("hello")
                        self.assertEqual(ws.receive_text(), "hello")
                        ws.send_bytes(b"frame")
                        self.assertEqual(ws.receive_bytes(), b"frame")
                    self.assertEqual(observed, [("/events?filter=a%2Fb", "panel.v1")])
            finally:
                server.shutdown()
                thread.join(timeout=2)

    def test_fixed_panel_preserves_query_methods_and_redirects(self):
        upstream_requests = []

        class Body(httpx.AsyncByteStream):
            async def __aiter__(self):
                yield b"resource"

        def upstream(request):
            upstream_requests.append(request)
            if request.url.path.endswith("/redirect"):
                return httpx.Response(302, stream=Body(), headers={"location": "/panel/end?a=1"})
            if request.url.path.endswith("/down"):
                raise httpx.ConnectError("upstream stopped")
            if request.url.path.endswith("/framed"):
                return httpx.Response(200, stream=Body(), headers={
                    "content-type": "text/html",
                    "content-security-policy": "default-src 'self'; frame-ancestors 'none'",
                })
            return httpx.Response(200, stream=Body(), headers={"content-type": "text/plain"})

        config = GatewayConfig(fixed_links=[{"owner_id": "owner", "name": "panel", "title": "Panel",
                                            "upstream_url": "http://first/panel/"}])
        app = create_app(config, Capabilities(None, "test", config), panel_transport=httpx.MockTransport(upstream))
        with TestClient(app, follow_redirects=False) as client:
            panel = "/panels/owner/panel/"
            self.assertEqual(client.get(panel + "a?q=1&q=2").content, b"resource")
            self.assertEqual(upstream_requests[-1].url.query, b"q=1&q=2")
            self.assertEqual(client.head(panel + "a").content, b"")
            self.assertEqual(client.post(panel, headers={"origin": "http://testserver"}).status_code, 200)
            self.assertEqual(upstream_requests[-1].method, "POST")
            framed = client.get(panel + "framed")
            self.assertEqual(framed.headers.get("content-security-policy"), "default-src 'self'")
            self.assertNotIn("frame-ancestors", client.get(panel + "framed").text)
            self.assertIn("importmap", client.get(panel + "framed").text)
            self.assertEqual(client.get(panel + "redirect").headers["location"], panel + "end?a=1")
            self.assertEqual(client.get(panel + "down").status_code, 502)

    def test_proxy_follows_bare_base_once_without_redirecting_the_browser(self):
        requests = []
        loop = False
        canonical_query = False

        class Body(httpx.AsyncByteStream):
            async def __aiter__(self):
                yield b"Camera"

        def upstream(request):
            requests.append((request.method, request.url.path, request.url.query))
            if request.url.path == "/cam/":
                if canonical_query and request.url.query == b"view=front":
                    return httpx.Response(200, stream=Body())
                return httpx.Response(307, headers={"location": "/cam?view=front"})
            if loop:
                return httpx.Response(307, headers={"location": "/cam/"})
            if canonical_query:
                return httpx.Response(307, headers={"location": "/cam/?view=front"})
            return httpx.Response(200, stream=Body())

        config = GatewayConfig(fixed_links=[{
            "owner_id": "owner", "name": "camera", "title": "Camera",
            "upstream_url": "http://upstream/cam",
        }])
        app = create_app(config, Capabilities(None, "test", config),
                         panel_transport=httpx.MockTransport(upstream))
        with TestClient(app, follow_redirects=False) as client:
            panel = "/panels/owner/camera/"
            response = client.get(panel + "?view=wide")
            assert response.status_code == 200
            assert response.text == "Camera"
            assert requests == [("GET", "/cam/", b"view=wide"), ("GET", "/cam", b"view=front")]

            canonical_query = True
            requests.clear()
            response = client.get(panel)
            assert response.status_code == 200
            assert response.text == "Camera"
            assert requests == [
                ("GET", "/cam/", b""), ("GET", "/cam", b"view=front"), ("GET", "/cam/", b"view=front"),
            ]

            loop = True
            requests.clear()
            assert client.get(panel).status_code == 502
            assert len(requests) == 2

    def test_directory_checks_deployment_and_versions(self):
        config = GatewayConfig(
            fixed_links=[{"owner_id": "pkg", "name": "maps", "source": "package",
                          "title": "Map", "upstream_url": "http://mapping/"}],
        )
        shared_app = create_app(config, Capabilities(None, "test", config))
        with TestClient(shared_app) as client, TestClient(shared_app) as other:
            initial = client.get("/api/v1/links").json()
            assert initial["can_manage"] is True
            admin = {"X-Robonix-Deployment-ID": initial["deployment_id"]}
            client_key = str(uuid4())
            new = {"title": "Manual", "url": "https://example.test/page?mode=edit"}
            assert client.post("/api/v1/links", headers={"Idempotency-Key": client_key}, json=new).status_code == 409
            result = client.post("/api/v1/links", headers={**admin, "Idempotency-Key": client_key}, json=new)
            assert result.status_code == 201
            manual = result.json()
            assert manual["direct_url"] == new["url"]
            assert "panel_path" not in manual and "panel_url" not in manual
            assert client.post("/api/v1/links", headers={**admin, "Idempotency-Key": client_key}, json=new).json() == manual
            managed = initial["links"][0]
            managed_headers = {**admin, "If-Match": '"' + managed["version"] + '"'}
            assert client.patch("/api/v1/links/pkg/maps", headers=managed_headers, json={"enabled": False}).status_code == 200
            assert other.patch("/api/v1/links/pkg/maps", headers=managed_headers, json={"enabled": True}).status_code == 412
            assert client.get("/panels/pkg/maps/").status_code == 404
            assert client.put("/api/v1/links/pkg/maps", headers=admin, json=new).status_code == 405
            manual_path = "/api/v1/links/" + manual["id"]
            assert client.delete(manual_path, headers={**admin, "If-Match": '"' + manual["version"] + '"'}).status_code == 204

    def test_disabling_a_panel_closes_an_open_websocket(self):
        ready = Event()
        def upstream_handler(socket):
            socket.send("ready")
            try:
                socket.recv(timeout=3)
            except (ConnectionClosed, TimeoutError):
                pass

        server = serve(upstream_handler, "127.0.0.1", 0)
        thread = Thread(target=lambda: (ready.set(), server.serve_forever()), daemon=True)
        thread.start()
        try:
            assert ready.wait(2)
            port = server.socket.getsockname()[1]
            with tempfile.TemporaryDirectory() as state:
                cfg = GatewayConfig(
                    fixed_links=[{"owner_id": "pkg", "name": "maps", "title": "Map",
                                  "upstream_url": f"http://127.0.0.1:{port}/"}])
                with TestClient(create_app(cfg, Capabilities(None, "test", cfg))) as client:
                    directory = client.get("/api/v1/links").json()
                    headers = {"X-Robonix-Deployment-ID": directory["deployment_id"],
                               "If-Match": '"' + directory["links"][0]["version"] + '"'}
                    with client.websocket_connect("/panels/pkg/maps/live") as ws:
                        assert ws.receive_text() == "ready"
                        assert client.patch("/api/v1/links/pkg/maps", headers=headers,
                                            json={"enabled": False}).status_code == 200
                        closed = ws.receive()
                        assert (closed["type"], closed["code"]) == ("websocket.close", 4404)
        finally:
            server.shutdown()
            thread.join(timeout=2)

    def test_manual_proxy_accepts_host_port_and_serves_panel_from_root(self):
        with tempfile.TemporaryDirectory() as storage:
            config = GatewayConfig()
            requests = []

            class Body(httpx.AsyncByteStream):
                async def __aiter__(self):
                    yield b'<script src="/app.js"></script>'

            def upstream(request):
                requests.append(request)
                return httpx.Response(200, stream=Body(), headers={"content-type": "text/html"})

            app = create_app(config, Capabilities(None, "test", config),
                             panel_transport=httpx.MockTransport(upstream))
            with TestClient(app, base_url="http://gateway.test:7870") as client:
                directory = client.get("/api/v1/links").json()
                admin = {"X-Robonix-Deployment-ID": directory["deployment_id"],
                         "Idempotency-Key": str(uuid4())}
                result = client.post("/api/v1/links", headers=admin, json={
                    "title": "Scene", "target_url": "127.0.0.1:50107/base/",
                })
                assert result.status_code == 201, result.text
                link = result.json()
                assert link["target_url"] == "http://127.0.0.1:50107/base/"
                assert link["panel_root"] is True
                assert link["panel_path"].endswith("/")
                assert link["status"] == "available"
                root = "/api/v1/panel-root/" + link["id"]
                headers = {"x-robonix-panel-origin": "http://client.test:46369"}
                page = client.get(root + "/", headers=headers)
                assert page.status_code == 200
                assert page.text == '<script src="/app.js"></script>'
                assert requests[-1].url == httpx.URL("http://127.0.0.1:50107/base/")
                result = client.get(root + "/app.js?view=2d", headers=headers)
                assert result.status_code == 200
                assert requests[-1].url.path == "/base/app.js"
                assert requests[-1].url.params["view"] == "2d"

    def test_package_namespaced_link_ids_and_encoded_traversal(self):
        config = GatewayConfig(fixed_links=[{
            "owner_id": "robonix.primitive.lite3.sim.camera",
            "name": "viewer-v2", "title": "Camera",
            "upstream_url": "http://camera/viewer/",
        }])
        app = create_app(config, Capabilities(None, "test", config))
        with TestClient(app) as client:
            links = client.get("/api/v1/links").json()["links"]
            self.assertEqual(links[0]["id"], "robonix.primitive.lite3.sim.camera/viewer-v2")
            panel = "/panels/robonix.primitive.lite3.sim.camera/viewer-v2/"
            self.assertEqual(client.get(panel + "%2e%2e/secret").status_code, 404)
            self.assertEqual(client.get(panel.replace("viewer-v2", "bad..name") + "secret").status_code, 404)


def test_oversized_rewritten_resource_closes_upstream():
    from fastapi import HTTPException
    from client_gateway.links import read_panel_resource
    from types import SimpleNamespace
    import pytest
    closed = []
    async def chunks():
        for _ in range(5):
            yield b"x" * (1024 * 1024)
    async def close():
        closed.append(True)
    async def run():
        with pytest.raises(HTTPException) as error:
            await read_panel_resource(SimpleNamespace(aiter_bytes=chunks, aclose=close))
        assert error.value.status_code == 502
        assert closed == [True]
    asyncio.run(run())


def test_panel_unsafe_methods_require_same_origin_on_both_routes():
    requests = []
    config = GatewayConfig(fixed_links=[{
        "owner_id": "map", "name": "one", "title": "Map", "upstream_url": "http://map:50107/",
    }])
    def upstream(request):
        requests.append(request)
        return httpx.Response(204)

    app = create_app(config, Capabilities(None, "test", config), panel_transport=httpx.MockTransport(upstream))
    routes = [
        ("/panels/map/one/rpc", {}, "http://gateway.test:7870"),
        ("/api/v1/panel-root/map/one/rpc", {"x-robonix-panel-origin": "http://client.test:46369"},
         "http://client.test:46369"),
    ]
    with TestClient(app, base_url="http://gateway.test:7870") as client:
        for path, headers, origin in routes:
            assert client.get(path, headers=headers).status_code == 204
            for method in ("POST", "PUT", "PATCH", "DELETE"):
                count = len(requests)
                assert client.request(method, path, headers={**headers, "origin": "https://hostile.example"}).status_code == 403
                assert client.request(method, path, headers={**headers, "origin": "null", "referer": origin + "/panel"}).status_code == 403
                assert client.request(method, path, headers=headers).status_code == 403
                assert len(requests) == count
                assert client.request(method, path, headers={**headers, "origin": origin}).status_code == 204
                assert client.request(method, path, headers={**headers, "referer": origin + "/panel"}).status_code == 204


def test_whep_delete_accepts_an_already_closed_session_but_keeps_path_validation():
    for status in (404, 410):
        config = GatewayConfig(fixed_links=[{"owner_id": "camera", "name": "front", "title": "Front",
            "kind": "video", "upstream_url": "rtsp://camera/front", "webrtc_url": "http://media/front/whep"}])
        app = create_app(config, Capabilities(None, "test", config),
                         panel_transport=httpx.MockTransport(lambda request: httpx.Response(status)))
        with TestClient(app) as client:
            assert client.delete("/api/v1/media/camera/front/whep?session=%2Ffront%2Fwhep%2Fsession").status_code == 204
            assert client.delete("/api/v1/media/camera/front/whep?session=%2Fother%2Fsession").status_code == 400
            assert client.delete("/api/v1/media/camera/front/whep").status_code == 400


def test_map_panel_timeouts_only_extend_reads_for_slow_posts():
    requests = []

    def upstream(request):
        requests.append(request)
        return httpx.Response(204)

    mapping = "com.robonix.service.mapping/map"
    mapping_x86 = "robonix.service.mapping/map"
    scene = "com.robonix.system.scene/scene"
    config = GatewayConfig(fixed_links=[
        {"owner_id": owner, "name": name, "title": name, "upstream_url": "http://panel/"}
        for owner, name in (mapping.split("/"), mapping_x86.split("/"), scene.split("/"), ("other", "map"))
    ])
    app = create_app(config, Capabilities(None, "test", config), panel_transport=httpx.MockTransport(upstream))
    origin = "http://testserver:47001"
    with TestClient(app, base_url=origin) as client:
        for prefix in ("/api/v1/panel-root/", "/panels/"):
            headers = {"origin": origin}
            if prefix.startswith("/api/"):
                headers["x-robonix-panel-origin"] = origin
            for method, panel, path, read in [
                ("POST", scene, "api/maps/load", 300),
                ("POST", scene, "api/maps/save", 330),
                ("POST", mapping, "api/switch_mode", 150),
                ("POST", mapping, "api/load", 420),
                ("POST", mapping, "api/save", 330),
                ("POST", mapping, "api/reset", 150),
                ("POST", mapping_x86, "api/switch_mode", 150),
                ("POST", mapping_x86, "api/load", 420),
                ("POST", mapping_x86, "api/save", 330),
                ("POST", mapping_x86, "api/reset", 150),
                ("GET", mapping, "api/switch_mode", 5),
                ("POST", mapping, "api/pose_estimate", 5),
                ("POST", "other/map", "api/switch_mode", 5),
                ("GET", scene, "api/state", 5),
            ]:
                url = f"{prefix}{panel}/{path}"
                assert client.request(method, url, headers=headers).status_code == 204
                assert requests[-1].extensions["timeout"] == {
                    "read": read, "connect": 5, "write": 5, "pool": 5,
                }, url


def test_root_panel_preserves_public_authority_path_query_and_link_revocation(tmp_path):
    requests = []

    class Body(httpx.AsyncByteStream):
        async def __aiter__(self):
            yield b'<a href="/api/state">test</a>'

    def upstream(request):
        requests.append(request)
        if request.url.path == "/redirect":
            return httpx.Response(307, headers={"location": "/app?view=2d"}, stream=Body())
        return httpx.Response(200, stream=Body(), headers={
            "content-type": "text/html",
            "content-security-policy": "default-src 'self'; frame-ancestors 'none'",
        })

    config = GatewayConfig(fixed_links=[{
        "owner_id": "map", "name": "one", "title": "Map", "upstream_url": "http://map:50107/",
    }, {
        "owner_id": "map", "name": "two", "title": "Other", "upstream_url": "http://other:50107/ui/",
    }])
    app = create_app(config, Capabilities(None, "test", config), panel_transport=httpx.MockTransport(upstream))
    root = "/api/v1/panel-root/map/one"
    origin = "http://192.0.2.10:47001"
    headers = {"x-robonix-panel-origin": origin}
    with TestClient(app) as client:
        directory = client.get("/api/v1/links").json()
        one, two = directory["links"]
        assert one["panel_root"] is True
        assert "panel_root" not in two
        assert client.get(root + "/").status_code == 400
        assert client.get(root + "/", headers={"x-robonix-panel-origin": origin + "/path"}).status_code == 400
        panel_response = client.get(root + "/", headers=headers)
        assert panel_response.text == '<a href="/api/state">test</a>'
        assert panel_response.headers["content-security-policy"] == "default-src 'self'"
        assert requests[-1].headers["host"] == "192.0.2.10:47001"
        assert requests[-1].headers["x-forwarded-prefix"] == ""
        assert client.get(root + "/redirect", headers=headers, follow_redirects=False).headers["location"] == "/app?view=2d"
        assert client.post(root + "/rpc", headers={**headers, "origin": "http://elsewhere"}).status_code == 403
        assert client.post(root + "/sub%2Fkey?q=a%2Bb&q=2", content=b"message", headers={
            **headers, "origin": origin, "referer": origin + "/rerun?view=2d",
            "content-type": "application/grpc-web+proto", "cookie": "session=studio",
        }).status_code == 200
        upstream_request = requests[-1]
        assert upstream_request.url.raw_path == b"/sub%2Fkey?q=a%2Bb&q=2"
        assert upstream_request.content == b"message"
        assert upstream_request.headers["referer"] == origin + "/rerun?view=2d"
        assert upstream_request.extensions["timeout"]["read"] is None
        assert "cookie" not in upstream_request.headers
        assert client.get("/api/v1/panel-root/map/two/", headers=headers).status_code == 404
        assert "/panels/map/one/api/state" in client.get(one["panel_path"]).text
        assert client.patch("/api/v1/links/map/one", json={"enabled": False}, headers={
            "x-robonix-deployment-id": directory["deployment_id"], "if-match": f'"{one["version"]}"',
        }).status_code == 200
        assert client.get(root + "/", headers=headers).status_code == 404
