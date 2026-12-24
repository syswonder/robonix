# SPDX-License-Identifier: MulanPSL-2.0
"""Shared RGB subscriptions resolved through exact Atlas camera providers."""
import asyncio
from dataclasses import dataclass
import logging
import os
from pathlib import Path
import re
import threading
import time
from typing import Any, Callable

RGB_CONTRACT = "robonix/primitive/camera/rgb"
_CAPTURE_TIMEOUT = 5.0
log = logging.getLogger(__name__)


def save_verification_frame(call_id, jpeg, log_dir=None):
    """Persist the exact JPEG sent to the VLM and return its private file path.

    The deployment's Scribe directory keeps the diagnostic beside component
    logs. The sanitized call id cannot escape the frame directory, while a
    nanosecond timestamp prevents calls from overwriting frames across boots.
    """
    root = Path(log_dir or os.environ.get("SCRIBE_LOG_DIR", "rbnx-build/data"))
    frame_dir = root / "vlm_verifier-frames"
    frame_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
    safe_call_id = re.sub(r"[^A-Za-z0-9._-]+", "_", call_id.strip())[:80] or "call"
    path = frame_dir / f"{time.time_ns()}_{safe_call_id}.jpg"
    with path.open("xb") as output:
        os.chmod(path, 0o600)
        output.write(jpeg)
    return path


def resolve_camera(atlas, consumer_id, provider_id):
    """Require exactly one matching ROS RGB capability, with no topic fallback."""
    caps = atlas.find_capability(
        contract_id=RGB_CONTRACT, transport="ros2", provider_id=provider_id,
    )
    caps = [cap for cap in caps if cap.provider_id == provider_id and cap.contract_id == RGB_CONTRACT]
    if len(caps) != 1:
        raise RuntimeError("configured camera RGB capability missing or ambiguous")
    return atlas.connect_channel(
        consumer_id=consumer_id, provider_id=provider_id,
        contract_id=RGB_CONTRACT, transport="ros2",
    )


def encode_jpeg(message):
    """Validate dimensions/stride and encode standard 8-bit ROS images as JPEG."""
    import io
    from PIL import Image
    modes = {"rgb8": ("RGB", "RGB", 3), "bgr8": ("RGB", "BGR", 3),
             "rgba8": ("RGBA", "RGBA", 4), "bgra8": ("RGBA", "BGRA", 4),
             "mono8": ("L", "L", 1)}
    if message.encoding not in modes:
        raise ValueError("unsupported camera image encoding")
    mode, raw_mode, channels = modes[message.encoding]
    if message.width <= 0 or message.height <= 0 or message.step < message.width * channels:
        raise ValueError("camera returned invalid image dimensions or stride")
    if len(message.data) != message.height * message.step:
        raise ValueError("camera returned invalid image data length")
    frame = Image.frombytes(mode, (message.width, message.height), bytes(message.data),
                            "raw", raw_mode, message.step, 1).convert("RGB")
    output = io.BytesIO()
    frame.save(output, format="JPEG", quality=90)
    return output.getvalue()


@dataclass
class _CameraEntry:
    """Resources and latest frame retained for one exact camera provider."""

    channel: Any
    """Owns the subscription for as long as this camera is cached."""
    message: Any = None
    """Latest frame received from this provider."""


class CameraPool:
    """Keep one long-lived subscription per camera provider."""

    def __init__(self, atlas: Callable[[], Any], consumer_id: str):
        self._atlas = atlas
        self._consumer_id = consumer_id
        self._condition = threading.Condition()
        self._entries: dict[str, _CameraEntry] = {}
        self._connecting: set[str] = set()
        self._closed = False

    def _remaining(self, deadline, stop):
        if self._closed:
            raise RuntimeError("camera pool is closed")
        remaining = deadline - time.monotonic()
        if stop.is_set() or remaining <= 0:
            raise TimeoutError("camera observation timed out")
        return remaining

    def _ensure_camera(self, provider_id, deadline, stop):
        """Resolve and subscribe once, closing partial resources on failure."""
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

        with self._condition:
            while provider_id in self._connecting:
                self._condition.wait(timeout=self._remaining(deadline, stop))
            self._remaining(deadline, stop)
            entry = self._entries.get(provider_id)
            if entry is not None:
                return entry
            self._connecting.add(provider_id)

        channel = None
        try:
            channel = resolve_camera(self._atlas(), self._consumer_id, provider_id)
            entry = _CameraEntry(channel=channel)

            def receive(message):
                with self._condition:
                    entry.message = message
                    self._condition.notify_all()

            with self._condition:
                self._remaining(deadline, stop)
            channel.subscribe(
                receive, qos=QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                        durability=DurabilityPolicy.VOLATILE),
            )
            with self._condition:
                self._remaining(deadline, stop)
                self._entries[provider_id] = entry
                return entry
        except Exception:
            if channel is not None:
                try:
                    channel.close()
                except Exception:
                    log.exception("Could not close camera Channel for %s", provider_id)
            raise
        finally:
            with self._condition:
                self._connecting.remove(provider_id)
                self._condition.notify_all()

    def capture_sync(self, provider_id, stop, deadline):
        """Return the cached latest frame, waiting only for the first delivery."""
        entry = self._ensure_camera(provider_id, deadline, stop)
        with self._condition:
            while entry.message is None:
                self._condition.wait(timeout=self._remaining(deadline, stop))
            message = entry.message
        return encode_jpeg(message)

    async def capture(self, provider_id):
        """Read the shared latest-frame cache without blocking the MCP event loop."""
        stop = threading.Event()
        deadline = time.monotonic() + _CAPTURE_TIMEOUT
        try:
            return await asyncio.wait_for(
                asyncio.to_thread(self.capture_sync, provider_id, stop, deadline), _CAPTURE_TIMEOUT,
            )
        finally:
            with self._condition:
                stop.set()
                self._condition.notify_all()

    def close(self):
        """Stop ROS work and release all retained channels at service shutdown."""
        with self._condition:
            if self._closed:
                return
            self._closed = True
            entries = list(self._entries.values())
            self._entries.clear()
            self._condition.notify_all()
        for entry in entries:
            entry.channel.close()
