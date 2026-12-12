from unittest.mock import Mock

import pytest

from client_gateway.capabilities import Capabilities, CommandError, instance_id
from client_gateway.config import GatewayConfig
from robonix_api.atlas_types import ContractDescriptor
from test_capabilities import FakeAtlas, FakeChannel, provider

SNAPSHOT = "robonix/primitive/camera/snapshot"


@pytest.mark.parametrize("suffix", ["status", "cancel"])
def test_companion_excludes_even_a_configured_query(suffix):
    companion = SNAPSHOT + "/" + suffix
    atlas = FakeAtlas()
    atlas.extra_contracts = [ContractDescriptor(cid, "1", mode="rpc") for cid in (SNAPSHOT, companion)]
    atlas.providers = [provider("camera", SNAPSHOT, companion)]
    caps = Capabilities(atlas, "test", GatewayConfig(read_only_contracts={companion}))
    caps.refresh()
    assert caps.catalog()["queries"] == []
    assert len(caps.catalog()["unsupported"]) == 2
    with pytest.raises(CommandError):
        caps.snapshot_query(instance_id("camera", SNAPSHOT))
    assert not atlas.channels


def test_flat_mcp_camera_reply_uses_the_declared_image_envelope():
    from types import SimpleNamespace
    from client_gateway.capabilities import Binding
    from robonix_api.atlas_types import Transport

    class Response:
        def __init__(self, data):
            self.image = SimpleNamespace(data=data)

        @classmethod
        def from_dict(cls, value):
            return cls(value["image"]["data"])

    class CameraChannel(FakeChannel):
        raw_response = {"data": [1, 2, 3]}

        def call(self, request, *, timeout):
            return Response([])

    atlas = FakeAtlas()
    channel = CameraChannel()
    atlas.connect_channel = lambda **kwargs: channel
    caps = Capabilities(atlas, "test", GatewayConfig())
    binding = Binding("camera", ContractDescriptor(SNAPSHOT, "1", mode="rpc"),
                      "first", "query", None, Transport.MCP)
    assert caps._call_query(binding, {}).image.data == [1, 2, 3]
    assert channel.closed
