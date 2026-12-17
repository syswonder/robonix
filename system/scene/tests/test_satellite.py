# SPDX-License-Identifier: MulanPSL-2.0
"""Satellite basemap stitching and its HTTP facade, offline (no tile network)."""
import asyncio
import base64
import io
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from PIL import Image

from scene_service import satellite as satellite_tiles


def _tile_jpeg(color=(90, 110, 100)) -> bytes:
    """A valid 256x256 JPEG standing in for one fetched Esri tile."""
    buffer = io.BytesIO()
    Image.new("RGB", (256, 256), color).save(buffer, format="JPEG")
    return buffer.getvalue()


def _points():
    return [
        dict(x=0.0, y=0.0),
        dict(x=5.0, y=0.0),
        dict(x=5.0, y=3.0),
        dict(x=0.0, y=3.0),
    ]


def test_stitch_places_image_over_metric_bounds(monkeypatch):
    monkeypatch.setattr(satellite_tiles, "_fetch", lambda url: _tile_jpeg())
    origin = dict(latitude=30.0, longitude=120.0)
    result = satellite_tiles.stitch(origin, _points())
    assert round(result["x"], 6) == -10.0
    assert round(result["y_top"], 6) == 13.0
    assert round(result["width"], 6) == 25.0
    assert round(result["height"], 6) == 23.0
    raw = base64.b64decode(result["image"].split(",", 1)[1])
    assert Image.open(io.BytesIO(raw)).size[0] > 0


def test_stitch_requires_origin_and_points():
    with pytest.raises(ValueError):
        satellite_tiles.stitch(None, _points())
    with pytest.raises(ValueError):
        satellite_tiles.stitch(dict(latitude=30.0, longitude=120.0), [])


def test_satellite_endpoint_fetches_once_then_serves_cache(scene, monkeypatch):
    client, backend, binding, annotations, calls = scene
    payload = dict(
        image="data:image/jpeg;base64,AA==",
        x=-10.0,
        y_top=13.0,
        width=25.0,
        height=23.0,
    )
    fetched = []

    def fake_stitch(origin_arg, points):
        fetched.append(origin_arg)
        return dict(payload)

    monkeypatch.setattr(satellite_tiles, "stitch", fake_stitch)
    client.post("/api/maps/load", json=dict(map_id="outside", map_type="outdoor"))
    first = client.get("/api/outdoor/satellite")
    assert first.status_code == 200, first.text
    body = first.json()
    assert body["ok"] is True and body["cached"] is False
    assert body["image"] == payload["image"] and body["x"] == payload["x"]
    assert len(fetched) == 1
    second = client.get("/api/outdoor/satellite")
    assert second.json()["cached"] is True
    assert len(fetched) == 1  # cache hit: no re-stitch


def test_satellite_endpoint_rejects_map_without_points(scene):
    client, backend, binding, annotations, calls = scene
    backend["map"]["network"]["roads"] = []
    client.post("/api/maps/load", json=dict(map_id="outside", map_type="outdoor"))
    result = client.get("/api/outdoor/satellite")
    assert result.status_code == 502
    assert result.json()["ok"] is False


def test_stitch_lowers_zoom_to_fit_budget_and_rejects_oversize_maps(monkeypatch):
    tile = _tile_jpeg()
    fetched = Mock(return_value=tile)
    monkeypatch.setattr(satellite_tiles, "_fetch", fetched)
    origin = dict(latitude=30.0, longitude=120.0)
    image = satellite_tiles.stitch(origin, [dict(x=0, y=0), dict(x=5_000, y=5_000)])
    raw = base64.b64decode(image["image"].split(",", 1)[1])
    with Image.open(io.BytesIO(raw)) as decoded:
        assert max(decoded.size) <= satellite_tiles._MAX_IMAGE_SIDE
    assert 0 < fetched.call_count <= satellite_tiles._MAX_TILES
    assert all("/tile/19/" not in call.args[0] for call in fetched.call_args_list)
    fetched.reset_mock()
    with pytest.raises(ValueError, match="tile budget"):
        satellite_tiles.stitch(origin, [dict(x=0, y=0), dict(x=1_000_000, y=1_000_000)])
    fetched.assert_not_called()


@pytest.mark.parametrize("coordinate", ["20", float("nan"), float("inf"), True])
def test_stitch_rejects_invalid_coordinates_without_fetching(monkeypatch, coordinate):
    fetch = Mock()
    monkeypatch.setattr(satellite_tiles, "_fetch", fetch)
    with pytest.raises(ValueError, match="finite"):
        satellite_tiles.stitch(dict(latitude=30, longitude=120), [dict(x=coordinate, y=0)])
    fetch.assert_not_called()


def test_satellite_cache_is_confined_bounded_and_cleared_on_map_delete(tmp_path, monkeypatch):
    from scene_service import outdoor

    monkeypatch.setattr(outdoor, "_SATELLITE_CACHE_LIMIT", 2)
    payload = dict(image="data:image/jpeg;base64,AA==", x=0, y_top=1, width=1, height=1)
    monkeypatch.setattr(satellite_tiles, "stitch", Mock(return_value=payload))
    meta = SimpleNamespace(base_dir=tmp_path, delete=Mock())
    clients = SimpleNamespace(outdoor=lambda operation: {"ok": True}, standard=Mock(return_value={"ok": True}))
    facade = outdoor.OutdoorScene(clients, {}, None, meta, None, asyncio.Lock(), {})
    snapshot = dict(map_id="survey", network=dict(roads=[dict(points=_points())]))
    facade._satellite_payload({**snapshot, "map_id": "site/survey", "version": "v/1"})
    assert list(tmp_path.iterdir()) == [tmp_path / "satellite"]
    cache = tmp_path / "satellite"
    assert len(list(cache.iterdir())) == 1
    assert all(len(part) == 64 for part in next(cache.iterdir()).stem.split("__"))

    for version in range(3):
        facade._satellite_payload(dict(snapshot, version=version))
    assert len(list(cache.glob("*.json"))) == 2
    other = dict(snapshot, map_id="other", version=1)
    facade._satellite_payload(other)

    result = asyncio.run(facade.delete("survey", {}))
    assert result.status_code == 200
    assert [path.name for path in cache.glob("*.json")] == [
        f'{facade._satellite_key("other")}__{facade._satellite_key(1)}.json'
    ]


def test_parallel_satellite_request_is_rejected_while_stitching(monkeypatch):
    from scene_service.outdoor import OutdoorScene

    started, finish = Event(), Event()
    def stitch(*_):
        started.set()
        assert finish.wait(5)
        return dict(image="data:image/jpeg;base64,AA==", x=0, y_top=1, width=1, height=1)
    monkeypatch.setattr(satellite_tiles, "stitch", stitch)
    snapshot = dict(ok=True, network=dict(roads=[dict(points=_points())]))
    facade = OutdoorScene(SimpleNamespace(outdoor=lambda operation: snapshot),
                          {}, None, None, None, asyncio.Lock(), {})

    async def request_twice():
        first = asyncio.create_task(facade.satellite(None))
        try:
            assert await asyncio.to_thread(started.wait, 5)
            assert (await facade.satellite(None)).status_code == 503
        finally:
            finish.set()
        assert (await first).status_code == 200

    asyncio.run(request_twice())
