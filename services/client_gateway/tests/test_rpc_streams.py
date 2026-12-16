import asyncio
from concurrent.futures import ThreadPoolExecutor
from threading import Event

import httpx

from client_gateway.app import create_app
from client_gateway.capabilities import Capabilities, instance_id
from client_gateway.config import GatewayConfig
from robonix_api.atlas_types import Capability, CapabilityProvider, ContractDescriptor, Kind, LifecycleState, Transport
from test_capabilities import FakeAtlas, FakeChannel


def test_quiet_rpc_does_not_block_default_executor_and_failed_close_keeps_its_slot():
    async def check():
        loop = asyncio.get_running_loop()
        loop.set_default_executor(ThreadPoolExecutor(max_workers=1))
        started, released = asyncio.Event(), Event()
        contract = "test/rpc/frames"
        atlas = FakeAtlas()
        atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="rpc_server_stream")]
        atlas.providers = [CapabilityProvider(
            "camera", Kind.PRIMITIVE, "test", state=LifecycleState.ACTIVE, registration_id="first",
            capabilities=(Capability("camera", Kind.PRIMITIVE, contract, Transport.GRPC),),
        )]

        class QuietChannel(FakeChannel):
            close_attempts = 0

            def call(self, request, *, timeout):
                return iter(self.wait_for_close, None)

            def wait_for_close(self):
                loop.call_soon_threadsafe(started.set)
                assert released.wait(5)

            def close(self, *, timeout):
                self.close_attempts += 1
                if self.close_attempts == 1:
                    raise TimeoutError("retry close")
                released.set()
                super().close(timeout=timeout)

        channel = QuietChannel()
        atlas.connect_channel = lambda **kwargs: channel
        config = GatewayConfig(max_streams=1, read_only_contracts={contract}, discovery_interval_s=60)
        caps = Capabilities(atlas, "test", config)
        caps.refresh()
        app = create_app(config, caps)

        def connect():
            incoming, outgoing = asyncio.Queue(), asyncio.Queue()
            incoming.put_nowait({"type": "websocket.connect"})
            incoming.put_nowait({"type": "websocket.receive", "text": "{}"})
            path = f"/api/v1/rpc/{instance_id('camera', contract)}/stream"
            scope = {"type": "websocket", "path": path, "headers": [], "query_string": b""}
            task = asyncio.create_task(app(scope, incoming.get, outgoing.put))
            return incoming, outgoing, task

        async with app.router.lifespan_context(app):
            incoming, outgoing, first = connect()
            try:
                assert (await asyncio.wait_for(outgoing.get(), 2))["type"] == "websocket.accept"
                await asyncio.wait_for(started.wait(), 2)
                async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app),
                                             base_url="http://gateway") as client:
                    response = await asyncio.wait_for(client.get("/api/v1/joint-limits"), 2)
                    assert response.status_code == 503
                incoming.put_nowait({"type": "websocket.disconnect", "code": 1000})
                await asyncio.wait_for(first, 2)
                assert caps.retired == [channel]

                _, outgoing, second = connect()
                assert (await asyncio.wait_for(outgoing.get(), 2))["type"] == "websocket.accept"
                assert (await asyncio.wait_for(outgoing.get(), 2))["code"] == 1013
                await asyncio.wait_for(second, 2)
                assert channel.close_attempts == 1

                await asyncio.wait_for(asyncio.to_thread(caps.refresh), 2)
                assert channel.closed
                assert caps.retired == []
            finally:
                released.set()
                first.cancel()
                await asyncio.gather(first, return_exceptions=True)

    asyncio.run(check())
