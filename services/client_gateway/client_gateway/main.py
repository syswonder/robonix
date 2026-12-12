from __future__ import annotations

import argparse
import time
from pathlib import Path
from threading import Thread

import uvicorn

from robonix_api import ATLAS, Err, Ok, Service

from .app import create_app
from .capabilities import Capabilities
from .config import GatewayConfig
from .transforms import Transforms


def server_for(config: GatewayConfig, consumer: str) -> uvicorn.Server:
    app = create_app(config, Capabilities(ATLAS, consumer, config), transforms=Transforms())
    return uvicorn.Server(uvicorn.Config(
        app, host=config.host, port=config.port, workers=1,
        timeout_graceful_shutdown=2, access_log=False, log_config=None,
    ))


def main():
    parser = argparse.ArgumentParser(description="Robonix Client Gateway")
    parser.add_argument("--standalone-config", type=Path, help="Run with JSON config outside rbnx boot")
    args = parser.parse_args()

    import rclpy
    from rclpy.signals import SignalHandlerOptions

    from robonix_api.ros import RosBackend

    # Keep ROS alive until the HTTP lifespan has sent the shutdown stop.
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        run(args)
    finally:
        RosBackend.get().shutdown()
        rclpy.try_shutdown()


def run(args):
    if args.standalone_config:
        config = GatewayConfig.model_validate_json(args.standalone_config.read_text())
        server_for(config, "client_gateway").run()
        return

    service = Service(id="client_gateway", namespace="robonix/service/client_gateway")
    config = GatewayConfig()
    server = None
    thread = None

    @service.on_init
    def initialize(settings):
        nonlocal config
        config = GatewayConfig.model_validate(settings)
        return Ok()

    @service.on_activate
    def activate():
        nonlocal server, thread
        server = server_for(config, service.id)
        thread = Thread(target=server.run, name="client-gateway-http", daemon=True)
        thread.start()
        deadline = time.monotonic() + 5
        while thread.is_alive() and not server.started and time.monotonic() < deadline:
            time.sleep(0.02)
        if not server.started:
            stop()
            return Err("Client Gateway HTTP server failed to start")
        return Ok()

    @service.on_shutdown
    @service.on_deactivate
    def stop():
        nonlocal server, thread
        if server is not None:
            server.should_exit = True
            thread.join()
            server = thread = None
        return Ok()

    service.run()


if __name__ == "__main__":
    main()
