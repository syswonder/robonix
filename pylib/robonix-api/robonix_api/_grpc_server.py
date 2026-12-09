# SPDX-License-Identifier: MulanPSL-2.0
"""gRPC server shared by a provider's contracts and lifecycle Driver."""
from concurrent.futures import ThreadPoolExecutor
from threading import BoundedSemaphore

import grpc


class _InputStreamLimit(grpc.ServerInterceptor):
    def __init__(self, limit):
        self.slots = BoundedSemaphore(limit)

    def intercept_service(self, continuation, details):
        handler = continuation(details)
        if handler is None or handler.stream_unary is None:
            return handler

        def receive(requests, context):
            if not self.slots.acquire(blocking=False):
                context.abort(grpc.StatusCode.RESOURCE_EXHAUSTED, "All gRPC input stream workers are busy")
            try:
                return handler.stream_unary(requests, context)
            finally:
                self.slots.release()

        return grpc.stream_unary_rpc_method_handler(
            receive, handler.request_deserializer, handler.response_serializer,
        )


def create_provider_server(stream_workers):
    # Even if every input stream stays open, a worker can still run the Driver
    # or return RESOURCE_EXHAUSTED to the next publisher.
    workers = stream_workers + 1
    return grpc.server(
        ThreadPoolExecutor(max_workers=workers),
        maximum_concurrent_rpcs=workers,
        interceptors=(_InputStreamLimit(stream_workers),),
    )
