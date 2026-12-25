#!/usr/bin/env python3
from __future__ import annotations

import logging
import os
import signal
import subprocess
import sys
import time
from typing import Any

from robonix_api import ATLAS, Deferred, Ok, Service
from robonix_api.atlas_types import Transport

from grayscale_mcp import SetDisplay_Request, SetDisplay_Response


logging.basicConfig(
    level=logging.INFO,
    format="[grayscale_service] %(levelname)s %(message)s",
)
log = logging.getLogger("grayscale_service")


service = Service(
    id="grayscale_service",
    namespace="robonix/service/grayscale",
)

state: dict[str, Any] = {
    "camera_provider_id": "realsense_camera",
    "window_name": "Robonix Grayscale",
    "input_topic": "",
    "camera_channel": None,
    "viewer_process": None,
}


def stop_viewer_process() -> None:
    process = state.get("viewer_process")

    if process is None:
        return

    if process.poll() is None:
        try:
            os.killpg(
                os.getpgid(process.pid),
                signal.SIGTERM,
            )
            process.wait(timeout=3.0)

        except subprocess.TimeoutExpired:
            os.killpg(
                os.getpgid(process.pid),
                signal.SIGKILL,
            )

        except ProcessLookupError:
            pass

    state["viewer_process"] = None
    log.info("grayscale viewer process stopped")


@service.mcp(
    "robonix/service/grayscale/display",
    description=(
        "Start or stop a continuous real-time grayscale camera display. "
        "Use enable=true to start the live grayscale window. "
        "Use enable=false to close it. "
        "Do not use the camera snapshot capability for live display."
    ),
)
def set_display(req: SetDisplay_Request) -> SetDisplay_Response:
    enable = bool(req.enable)
    input_topic = str(state["input_topic"])

    if not input_topic:
        return SetDisplay_Response(
            success=False,
            enabled=False,
            detail="The RGB camera topic has not been resolved.",
            input_topic="",
        )

    if enable:
        process = state.get("viewer_process")

        if process is not None and process.poll() is None:
            return SetDisplay_Response(
                success=True,
                enabled=True,
                detail="Real-time grayscale display is already running.",
                input_topic=input_topic,
            )

        env = os.environ.copy()
        env.setdefault("DISPLAY", ":0")

        if not env.get("XAUTHORITY"):
            default_xauthority = os.path.expanduser("~/.Xauthority")

            if os.path.exists(default_xauthority):
                env["XAUTHORITY"] = default_xauthority

        viewer_module = "grayscale_service.viewer"

        try:
            process = subprocess.Popen(
                [
                    sys.executable,
                    "-u",
                    "-m",
                    viewer_module,
                    input_topic,
                    state["window_name"],
                ],
                env=env,
                start_new_session=True,
            )

            state["viewer_process"] = process

            time.sleep(0.5)

            if process.poll() is not None:
                state["viewer_process"] = None

                return SetDisplay_Response(
                    success=False,
                    enabled=False,
                    detail=(
                        "The grayscale viewer process exited immediately. "
                        "Check grayscale_service.log."
                    ),
                    input_topic=input_topic,
                )

            log.info(
                "grayscale viewer started pid=%s topic=%s DISPLAY=%s",
                process.pid,
                input_topic,
                env.get("DISPLAY"),
            )

            return SetDisplay_Response(
                success=True,
                enabled=True,
                detail="Real-time grayscale display process started.",
                input_topic=input_topic,
            )

        except Exception as exc:
            log.exception("failed to start grayscale viewer")

            return SetDisplay_Response(
                success=False,
                enabled=False,
                detail=f"Failed to start grayscale viewer: {exc}",
                input_topic=input_topic,
            )

    stop_viewer_process()

    return SetDisplay_Response(
        success=True,
        enabled=False,
        detail="Real-time grayscale display stopped.",
        input_topic=input_topic,
    )


@service.on_init
def on_init(cfg: dict):
    """Parse deployment configuration."""

    camera_provider_id = str(
        cfg.get("camera_provider_id", "realsense_camera")
    ).strip()

    window_name = str(
        cfg.get("window_name", "Robonix Grayscale")
    ).strip()

    if not camera_provider_id:
        camera_provider_id = "realsense_camera"

    if not window_name:
        window_name = "Robonix Grayscale"

    state["camera_provider_id"] = camera_provider_id
    state["window_name"] = window_name

    log.info(
        "init: camera_provider_id=%s window=%s DISPLAY=%s",
        camera_provider_id,
        window_name,
        os.environ.get("DISPLAY", "<unset>"),
    )

    return Ok()


@service.on_activate
def on_activate():
    """
    Resolve the RGB topic. Only the viewer subscribes when requested.
    """

    provider_id = str(state["camera_provider_id"])

    candidates = ATLAS.find_capability(
        contract_id="robonix/primitive/camera/rgb",
        provider_id=provider_id,
        transport=Transport.ROS2,
    )

    if not candidates:
        return Deferred(
            f"waiting for RGB camera primitive provider={provider_id}"
        )

    camera_capability = candidates[0]

    channel = service.connect_capability(
        camera_capability,
        "robonix/primitive/camera/rgb",
        Transport.ROS2,
    )

    state["camera_channel"] = channel
    state["input_topic"] = channel.endpoint

    log.info(
        "connected camera provider=%s topic=%s",
        camera_capability.provider_id,
        channel.endpoint,
    )

    return Ok()


@service.on_deactivate
@service.on_shutdown
def on_deactivate():
    stop_viewer_process()
    channel = state["camera_channel"]
    if channel is not None:
        channel.close()
        state["camera_channel"] = None
    state["input_topic"] = ""
    return Ok()


def main() -> int:
    service.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
