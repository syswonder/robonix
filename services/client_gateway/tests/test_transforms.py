import asyncio
import httpx

from client_gateway.app import create_app
from client_gateway.capabilities import Capabilities, CommandError
from client_gateway.config import GatewayConfig
from test_capabilities import FakeAtlas


class FakeTransforms:
    def lookup(self, source, target, sec, nanosec):
        if source == "unknown":
            raise CommandError(503, "Coordinate transform unavailable for the sample time")
        return {"source_frame": source, "target_frame": target,
                "stamp": {"sec": sec, "nanosec": nanosec},
                "translation": {"x": .18, "y": 0., "z": .425},
                "rotation": {"x": 0., "y": 0., "z": 0., "w": 1.}}


def test_transform_endpoint_uses_requested_frame_and_timestamp():
    asyncio.run(check_transform_endpoint())


async def check_transform_endpoint():
    config = GatewayConfig()
    caps = Capabilities(FakeAtlas(), "test", config)
    app = create_app(config, caps, transforms=FakeTransforms())
    async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://gateway") as client:
        params = {"source_frame": "mid360_link", "target_frame": "map", "sec": 42, "nanosec": 7}
        response = await client.get("/api/v1/transforms", params=params)
        assert response.status_code == 200
        assert response.json()["stamp"] == {"sec": 42, "nanosec": 7}
        assert response.json()["translation"]["x"] == .18
        assert (await client.get("/api/v1/transforms", params={**params, "source_frame": "unknown"})).status_code == 503
        assert (await client.get("/api/v1/transforms", params={**params, "source_frame": "../bad"})).status_code == 422
        assert (await client.get("/api/v1/transforms", params={**params, "sec": 0, "nanosec": 0})).status_code == 422
    caps.close()
