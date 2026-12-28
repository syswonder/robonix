# SPDX-License-Identifier: MulanPSL-2.0
"""Atlas camera discovery and connection."""
import os
from types import SimpleNamespace

import grpc

from robonix_api import ATLAS


class CameraDirectory:
    """Open short-lived Atlas transports so timed-out observations cannot leak workers."""

    def __init__(self, atlas=ATLAS):
        self._atlas = atlas

    def rpc(self, method, request, timeout=1.0):
        """Close the transport even if Atlas is unreachable or stops answering."""
        import atlas_pb2_grpc
        endpoint = self._atlas._endpoint or os.environ.get("ROBONIX_ATLAS", "127.0.0.1:50051")
        with grpc.insecure_channel(endpoint, options=[("grpc.enable_http_proxy", 0)]) as channel:
            stub = atlas_pb2_grpc.AtlasStub(channel)
            return getattr(stub, method)(request, timeout=timeout)

    def find_capability(self, *, contract_id, transport, provider_id):
        """Filter both provider and capability, since Query returns whole providers."""
        import atlas_pb2 as pb
        response = self.rpc("Query", pb.QueryRequest(
            id=provider_id, contract_id=contract_id, transport=pb.TRANSPORT_ROS2,
        ))
        return [
            SimpleNamespace(provider_id=provider.id, contract_id=cap.contract_id)
            for provider in response.providers if provider.id == provider_id
            for cap in provider.capabilities
            if cap.contract_id == contract_id and cap.transport == pb.TRANSPORT_ROS2
        ]

    def connect_channel(self, *, consumer_id, provider_id, contract_id, transport):
        return self._atlas.connect_channel(
            consumer_id=consumer_id, provider_id=provider_id,
            contract_id=contract_id, transport=transport,
        )
