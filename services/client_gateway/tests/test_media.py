import asyncio
from time import monotonic, sleep
from types import SimpleNamespace

import httpx
import pytest
from fastapi.testclient import TestClient
from pydantic import ValidationError

from client_gateway import media as media_module
from client_gateway.app import create_app
from client_gateway.capabilities import Capabilities

from client_gateway.config import GatewayConfig
from client_gateway.media import MediaSupervisor


def test_managed_video_paths_distinguish_link_keys():
    links = [
        {"owner_id": owner, "name": name, "title": "Camera", "kind": "video",
         "upstream_url": "rtsp://camera/front"}
        for owner, name in (("a-b", "cam"), ("a_b", "cam"), ("a", "b_cam"), ("a_b", "cam2"))
    ]
    config = GatewayConfig(media_enabled=True, fixed_links=links)
    media = MediaSupervisor(config, config.fixed_links)
    paths = [media.stream_path(link) for link in config.fixed_links]
    assert len(set(paths)) == len(paths)
    assert paths == [media.stream_path(link) for link in config.fixed_links]
    assert [media.webrtc_url(link).rsplit("/", 2)[-2] for link in config.fixed_links] == paths


def test_ffmpeg_stderr_is_drained_without_unbounded_or_public_diagnostics():
    async def run():
        reader = asyncio.StreamReader()
        reader.feed_data(b"private upstream diagnostic " * 100000)
        reader.feed_eof()
        media = MediaSupervisor(GatewayConfig(), [])
        media.publisher_logs["test"] = []
        await media._collect_publisher_log("test", SimpleNamespace(stderr=reader, returncode=1))
        assert len(media.publisher_logs["test"]) <= 20
        assert sum(len(chunk) for chunk in media.publisher_logs["test"]) <= 20 * 4096
        assert reader.at_eof()
        assert "private upstream" not in str(media.status())
    asyncio.run(run())


@pytest.mark.parametrize(("config", "location"), [
    ({"listen_host": "0.0.0.0"}, ("listen_host",)),
    ({"move_limit": {}}, ("move_limit",)),
    ({"controllers": {"base": {"linear_x_max_mps": 1.0, "linear_y_max_mps": 0.0,
                               "angular_z_max_rad_s": 1.0, "unknown": True}}},
     ("controllers", "base", "unknown")),
    ({"move_limits": {"base": {"forward_m": 1.0, "rotate_deg": 1.0, "unknown": True}}},
     ("move_limits", "base", "unknown")),
    ({"field_display": {"contract": {"field": {"unknown": True}}}},
     ("field_display", "contract", "field", "unknown")),
])
def test_gateway_rejects_unknown_config_settings(config, location):
    with pytest.raises(ValidationError) as error:
        GatewayConfig.model_validate(config)
    assert any(item["loc"] == location and item["type"] == "extra_forbidden"
               for item in error.value.errors())


def video_config(**overrides):
    return GatewayConfig(media_enabled=True, fixed_links=[{
        "owner_id": "owner", "name": "camera", "title": "Camera", "kind": "video",
        "upstream_url": "rtsp://camera/front",
    }], **overrides)


@pytest.mark.parametrize(("state", "expected"), [
    ({"ready": True}, True),
    ({"available": True}, True),
    ({"available": False, "online": True}, False),
])
def test_media_path_readiness_across_mediamtx_versions(state, expected):
    async def run():
        config = video_config()
        media = MediaSupervisor(config, config.fixed_links)
        transport = httpx.MockTransport(lambda request: httpx.Response(200, json=state))
        async with httpx.AsyncClient(transport=transport) as client:
            assert await media._path_ready(client, config.fixed_links[0]) is expected

    asyncio.run(run())


def test_gateway_serves_when_media_binary_is_missing(tmp_path, caplog):
    config = video_config(mediamtx_binary=str(tmp_path / "missing-mediamtx"))
    app = create_app(config, Capabilities(None, "test", config))
    with TestClient(app) as client:
        deadline = monotonic() + 3
        while monotonic() < deadline:
            health = client.get("/api/v1/health")
            if health.json()["media"]["errors"]:
                break
            sleep(0.01)
        assert health.status_code == 200
        assert health.json()["media"]["state"] == "unavailable"
        assert health.json()["media"]["errors"] == {"mediamtx": "MediaMTX failed to start"}
        assert client.get("/api/v1/catalog").status_code == 200
        assert client.get("/api/v1/links").json()["links"][0]["status"] == "unavailable"
    assert app.state.media.config_path is None
    assert "MediaMTX failed to start" in caplog.text


@pytest.mark.parametrize("stalled", [False, True], ids=["clean-exit", "stalled"])
def test_managed_video_recovers_after_publisher_failure(monkeypatch, stalled):
    async def run():
        config = video_config()
        app = create_app(config, Capabilities(None, "test", config))
        media = app.state.media
        media.process = SimpleNamespace(returncode=None)
        media.server_ready = True
        link = config.fixed_links[0]
        started = asyncio.Queue()

        async def spawn(_):
            process = SimpleNamespace(returncode=None, stderr=asyncio.StreamReader())
            await started.put(process)
            return process

        async def stop(process):
            process.returncode = 0

        path_ready = asyncio.Event()

        async def ready(*args):
            return path_ready.is_set()

        monkeypatch.setattr(media, "_start_publisher", spawn)
        monkeypatch.setattr(media, "_stop_process", stop)
        monkeypatch.setattr(media, "_path_ready", ready)
        monkeypatch.setattr(media_module, "PUBLISHER_STATUS_INTERVAL_S", 0.01)
        monkeypatch.setattr(media_module, "PUBLISHER_INITIAL_BACKOFF_S", 0.1)
        monkeypatch.setattr(media_module, "PUBLISHER_READY_TIMEOUT_S", 0.4)
        media.publisher_tasks.append(asyncio.create_task(media._supervise_publisher(link)))
        key = "owner/camera"
        try:
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app), base_url="http://test") as client:
                async def wait_for_status(expected):
                    for _ in range(100):
                        response = await client.get("/api/v1/links")
                        if response.json()["links"][0]["status"] == expected:
                            return
                        await asyncio.sleep(0.01)
                    pytest.fail(f"Link did not become {expected}")

                first = await asyncio.wait_for(started.get(), 1)
                await wait_for_status("unavailable")
                if not stalled:
                    path_ready.set()
                    await wait_for_status("available")
                    path_ready.clear()
                    first.returncode = 0
                    await wait_for_status("unavailable")
                await asyncio.wait_for(started.get(), 1)
                assert first.returncode == 0
                expected = "FFmpeg did not publish a ready stream" if stalled else "FFmpeg exited"
                assert media.status()["errors"][key] == expected
                path_ready.set()
                await wait_for_status("available")
                assert key not in media.status()["errors"]
        finally:
            await media.close()
        assert not media.publishers

    asyncio.run(run())


def test_media_and_transforms_close_if_capabilities_shutdown_fails(monkeypatch):
    from threading import Event

    class FailingCapabilities(Capabilities):
        async def run(self, stop):
            await stop.wait()
            raise RuntimeError("capability shutdown failed")

    started = Event()
    events = []
    transforms = SimpleNamespace(start=lambda: None, close=lambda: events.append("transforms"))
    config = video_config()
    app = create_app(config, FailingCapabilities(None, "test", config), transforms=transforms)

    async def start():
        started.set()
        try:
            await asyncio.Event().wait()
        finally:
            events.append("startup cancelled")

    async def close():
        events.append("media")

    monkeypatch.setattr(app.state.media, "start", start)
    monkeypatch.setattr(app.state.media, "close", close)
    with pytest.raises(RuntimeError, match="capability shutdown failed"):
        with TestClient(app):
            assert started.wait(1)
    assert events == ["startup cancelled", "media", "transforms"]
