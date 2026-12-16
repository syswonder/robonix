from __future__ import annotations

from dataclasses import dataclass

from client_gateway.capabilities import Capabilities
from client_gateway.config import GatewayConfig
from robonix_api.atlas_types import (
    Capability,
    CapabilityProvider,
    ContractDescriptor,
    Kind,
    LifecycleState,
    Transport,
)


@dataclass
class RecordingChannel:
    calls: list[float | None]

    def subscribe(self, callback):
        pass

    def publish(self, message):
        pass

    def call(self, request, *, timeout=None):
        self.calls.append(timeout)
        return {"ok": True}

    def close(self, *, timeout):
        pass


class Atlas:
    def __init__(self):
        self.channels: list[RecordingChannel] = []
        self.providers = [CapabilityProvider(
            "demo", Kind.SERVICE, "test", state=LifecycleState.ACTIVE,
            registration_id="first",
            capabilities=(
                Capability("demo", Kind.SERVICE, "robonix/system/demo/list_things", Transport.MCP),
                Capability("demo", Kind.SERVICE, "robonix/system/demo/do_thing", Transport.MCP),
            ),
        )]

    def list_contracts(self, prefix, *, timeout=None, raise_on_error=False):
        return [
            ContractDescriptor("robonix/system/demo/list_things", "1", mode="rpc"),
            ContractDescriptor("robonix/system/demo/do_thing", "1", mode="rpc"),
        ]

    def query(self, **kwargs):
        return self.providers

    def connect_channel(self, *, consumer_id, provider_id, contract_id, transport):
        channel = RecordingChannel([])
        self.channels.append(channel)
        return channel


def test_invoke_splits_query_and_action_timeouts():
    atlas = Atlas()
    config = GatewayConfig(query_timeout_s=2.5, action_timeout_s=17.0, read_only_contracts={"robonix/system/demo/list_things"})
    caps = Capabilities(atlas, "test", config)
    caps.refresh()
    catalog = caps.catalog()
    query = catalog["queries"][0]
    assert query["invoke_timeout_s"] == 35.5
    assert "rpcs" not in catalog
    caps.invoke(query["id"], {})
    assert atlas.channels[0].calls == [2.5]
