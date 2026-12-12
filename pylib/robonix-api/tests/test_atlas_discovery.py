# SPDX-License-Identifier: MulanPSL-2.0
from types import SimpleNamespace
from unittest.mock import Mock

import grpc
import pytest

from robonix_api.atlas import _Atlas


@pytest.mark.parametrize(("method", "rpc", "field"), [
    ("query", "Query", "providers"),
    ("list_contracts", "ListContracts", "contracts"),
])
def test_discovery_can_distinguish_rpc_failure_from_empty_result(method, rpc, field):
    atlas = _Atlas()
    atlas._pb = SimpleNamespace(**{f"{rpc}Request": SimpleNamespace})
    atlas._kind_enum = Mock(return_value=0)
    atlas._transport_enum = Mock(return_value=0)
    failure = grpc.RpcError("Atlas unavailable")
    stub = Mock(side_effect=failure)
    atlas._stub = SimpleNamespace(**{rpc: stub})
    discover = getattr(atlas, method)

    assert discover(timeout=0.5) == []
    with pytest.raises(grpc.RpcError) as raised:
        discover(timeout=0.5, raise_on_error=True)
    assert raised.value is failure
    assert stub.call_args.kwargs["timeout"] == 0.5

    stub.side_effect = None
    stub.return_value = SimpleNamespace(**{field: []})
    assert discover(raise_on_error=True) == []
