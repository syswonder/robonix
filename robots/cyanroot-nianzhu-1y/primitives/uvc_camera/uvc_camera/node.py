"""Robonix wiring: lifecycle, the camera/rgb topic and the camera/snapshot RPC.

This is the only module that touches ``robonix_api`` and the stubs that
``rbnx codegen`` generates (``camera_pb2``). ``CameraNode`` takes the
primitive and the protobuf module as arguments so tests can pass fakes.

Transports follow the Robonix contracts: camera/rgb is ``topic_out`` and is
served as a ROS 2 topic; camera/snapshot is ``rpc`` and is served over gRPC.
"""

from __future__ import annotations

import array
import importlib
import logging
import os
import threading
import time
from typing import Any, Callable

from .backends import CameraUnavailable, make_backend
from .config import CameraConfig, ConfigError, load_config
from .frames import fill_image
from .manager import CameraManager

log = logging.getLogger(__name__)

PROVIDER_ID = "uvc_camera"
NAMESPACE = "robonix/primitive/camera"
RGB_CONTRACT = "robonix/primitive/camera/rgb"
SNAPSHOT_CONTRACT = "robonix/primitive/camera/snapshot"
SNAPSHOT_PB_MODULE = "camera_pb2"  # from capabilities/lib/camera/srv/GetCameraImage.srv
IDLE_POLL_S = 0.2  # subscriber poll period while nobody is watching
THREAD_JOIN_S = 2.0


def _ros_data(data: bytes) -> array.array:
    # rclpy validates a bytes value element by element; array('B') skips that.
    return array.array("B", data)


class CameraNode:
    def __init__(
        self,
        primitive: Any,
        *,
        backend_factory: Callable[[CameraConfig], Any] = make_backend,
        pb_module: Any = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._prim = primitive
        self._backend_factory = backend_factory
        self._pb = pb_module
        self._clock = clock
        self.cfg: CameraConfig | None = None
        self.manager: CameraManager | None = None
        self._pub: Any = None
        self._active = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # -- lifecycle -------------------------------------------------------

    def init(self, raw_cfg: dict | None) -> str:
        """Parse config and declare the topic. Returns '' or an error text.

        The device is not touched here: it opens on first demand, so a
        missing camera never blocks startup.
        """
        try:
            cfg = load_config(raw_cfg)
        except ConfigError as exc:
            return f"invalid config: {exc}"
        if self.manager is not None:
            self.manager.close()
        self.cfg = cfg
        self.manager = CameraManager(self._backend_factory(cfg), cfg, self._clock)
        if self._pub is None:
            self._pub = self._prim.create_publisher(
                RGB_CONTRACT,
                topic=cfg.topic,
                msg_type="sensor_msgs/Image",
                qos="best_effort",
                description="Live RGB images from a USB (UVC) camera; "
                "the device is open only while this topic has subscribers.",
            )
        if cfg.backend == "v4l2" and not os.path.exists(cfg.device):
            log.warning("device %s not present yet; will open it on demand", cfg.device)
        log.info(
            "configured %s backend=%s %dx%d@%d topic=%s idle_close_s=%.1f",
            cfg.device, cfg.backend, cfg.width, cfg.height, cfg.fps,
            cfg.topic, cfg.idle_close_s,
        )
        return ""

    def activate(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._active.set()
        self._thread = threading.Thread(
            target=self._stream_loop, name="uvc-camera-stream", daemon=True
        )
        self._thread.start()

    def deactivate(self) -> None:
        self._active.clear()
        self._stop.set()
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(THREAD_JOIN_S)
        if self.manager is not None:
            self.manager.close()

    # -- camera/rgb ------------------------------------------------------

    def stream_once(self) -> bool:
        """Publish one frame if the topic has subscribers; True if published."""
        assert self.manager is not None and self.cfg is not None
        frame = self.manager.stream_step(self._pub.get_subscription_count())
        if frame is None:
            return False
        msg = fill_image(self._pub.msg_type(), frame, self.cfg.frame_id, _ros_data)
        self._pub.publish(msg)
        return True

    def _stream_loop(self) -> None:
        assert self.cfg is not None
        period = 1.0 / self.cfg.fps
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                published = self.stream_once()
            except Exception:  # noqa: BLE001 - keep the loop alive, log why
                log.exception("streaming step failed")
                published = False
            wait = period - (time.monotonic() - started) if published else IDLE_POLL_S
            self._stop.wait(max(0.0, wait))

    # -- camera/snapshot -------------------------------------------------

    def snapshot(self, request: Any, context: Any) -> Any:
        """Capture one RGB frame from the USB camera, opening it on demand."""
        if not self._active.is_set() or self.manager is None or self.cfg is None:
            return self._abort(context, "camera primitive is not active")
        try:
            frame = self.manager.snapshot()
        except CameraUnavailable as exc:
            log.warning("snapshot failed: %s", exc)
            return self._abort(context, f"snapshot failed: {exc}")
        reply = self._pb_module().GetCameraImage_Response()
        fill_image(reply.image, frame, self.cfg.frame_id)
        return reply

    def _pb_module(self) -> Any:
        if self._pb is None:
            self._pb = importlib.import_module(SNAPSHOT_PB_MODULE)
        return self._pb

    @staticmethod
    def _abort(context: Any, detail: str) -> Any:
        import grpc  # robonix-api dependency; imported late to keep tests light

        context.abort(grpc.StatusCode.UNAVAILABLE, detail)  # raises


def main() -> None:
    logging.basicConfig(level=logging.INFO)
    from robonix_api import Err, Ok, Primitive

    primitive = Primitive(id=PROVIDER_ID, namespace=NAMESPACE)
    node = CameraNode(primitive)

    @primitive.on_init
    def _init(cfg: dict):
        error = node.init(cfg)
        return Err(error) if error else Ok()

    @primitive.on_activate
    def _activate():
        node.activate()
        return Ok()

    @primitive.on_deactivate
    def _deactivate():
        node.deactivate()
        return Ok()

    @primitive.on_shutdown
    def _shutdown():
        node.deactivate()
        return Ok()

    primitive.grpc(
        SNAPSHOT_CONTRACT,
        description="Capture one RGB image from the USB camera. The camera is "
        "opened for the capture and closed again after the idle timeout.",
    )(node.snapshot)
    primitive.run()
