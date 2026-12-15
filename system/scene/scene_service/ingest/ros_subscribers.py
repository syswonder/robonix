# SPDX-License-Identifier: MulanPSL-2.0
"""Latest messages from Scene's ROS 2 observation channels and TF."""
from __future__ import annotations

import asyncio
import logging
import threading
import time
from dataclasses import dataclass
from typing import Any

from robonix_api import ATLAS, Channel, Transport

log = logging.getLogger(__name__)


@dataclass(frozen=True)
class TopicSpec:
    """Atlas capability selected for one observation kind."""

    kind: str
    contract_id: str
    provider_id: str
    transport: Transport = Transport.ROS2


def _subscription_qos(kind: str, declared: str):
    from robonix_api.ros import RosBackend

    sensors = {"rgb", "depth", "lidar2d", "lidar3d", "intrinsics"}
    grids = {"occupancy_grid", "nav_costmap"}
    latched = grids | {"map_lifecycle", "outdoor_map_lifecycle", "camera_extrinsics"}
    depth = 10
    if kind in {"lidar2d", "lidar3d"}:
        depth = 2
    elif kind in sensors or kind in latched:
        depth = 1

    profile = declared.strip().lower().replace("-", "_")
    if profile == "transient_local" or (profile == "reliable" and kind in grids):
        # Older map providers declare reliable and still publish latched grids.
        profile = "latched"
    elif profile == "sensor_data":
        profile = "best_effort"
    if profile not in {"best_effort", "reliable", "latched"}:
        if profile not in {"", "default"}:
            log.warning("[scene-ros] unsupported Atlas QoS %r for %s", declared, kind)
        if kind in sensors:
            profile = "best_effort"
        elif kind in latched:
            profile = "latched"
        else:
            profile = "reliable"
    qos = RosBackend.qos(profile)
    qos.depth = depth
    return qos


class _LatestSlot:
    """The latest message on one topic, written by rclpy callbacks."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._msg: Any = None
        self._stamp_unix: float = 0.0
        self._count: int = 0

    def write(self, msg: Any) -> None:
        with self._lock:
            self._msg = msg
            self._stamp_unix = time.time()
            self._count += 1

    def read(self) -> tuple[Any, float, int]:
        with self._lock:
            return self._msg, self._stamp_unix, self._count


class SubscribersHub:
    """Own one subscription Channel and latest-message slot per observation."""

    def __init__(self, consumer_id: str) -> None:
        self._consumer_id = consumer_id
        self._subscriptions: dict[str, tuple[Channel, _LatestSlot | None]] = {}
        self._lock = threading.Lock()
        self._stopped = False
        self._tf_buffer: Any = None
        self._tf_listener: Any = None

    async def start(self, specs: list[TopicSpec]) -> None:
        try:
            from robonix_api.ros import RosBackend
            from tf2_ros import Buffer, TransformListener

            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, RosBackend.get().node)
        except ImportError as exc:
            log.warning("[scene-ros] TF listener unavailable: %s", exc)
        for spec in specs:
            await self.add_spec(spec)

    async def add_spec(self, spec: TopicSpec) -> bool:
        if spec.transport != Transport.ROS2:
            return False
        return await asyncio.to_thread(self._subscribe, spec)

    def _subscribe(self, spec: TopicSpec) -> bool:
        with self._lock:
            if self._stopped:
                return False
            existing = self._subscriptions.get(spec.kind)
            if existing is not None and existing[1] is not None:
                return False
            slot = _LatestSlot()
            channel = None
            try:
                if existing is not None:
                    existing[0].close()
                    del self._subscriptions[spec.kind]
                channel = ATLAS.connect_channel(
                    consumer_id=self._consumer_id,
                    provider_id=spec.provider_id,
                    contract_id=spec.contract_id,
                    transport=spec.transport,
                )
                qos = _subscription_qos(spec.kind, channel.params.qos_profile)
                channel.subscribe(slot.write, qos=qos)
            except Exception as exc:
                log.warning("[scene-ros] subscribe %s from %s: %s",
                            spec.contract_id, spec.provider_id, exc)
                if channel is not None:
                    try:
                        channel.close()
                    except Exception:
                        self._subscriptions[spec.kind] = (channel, None)
                        log.exception("[scene-ros] close failed subscription %s", spec.kind)
                return False
            self._subscriptions[spec.kind] = (channel, slot)
            log.info("[scene-ros] subscribed: %s on %s", spec.kind, channel.endpoint)
            return True

    def has_kinds(self) -> set[str]:
        return {kind for kind, (_, slot) in self._subscriptions.copy().items() if slot is not None}

    async def stop(self) -> None:
        await asyncio.to_thread(self._stop)

    def _stop(self) -> None:
        with self._lock:
            self._stopped = True
            errors = []
            if self._tf_listener is not None:
                try:
                    self._tf_listener.unregister()
                except Exception as exc:
                    errors.append(f"TF listener: {exc}")
                else:
                    self._tf_listener = None
                    self._tf_buffer = None
            for kind, (channel, _) in list(self._subscriptions.items()):
                try:
                    channel.close()
                except Exception as exc:
                    errors.append(f"{kind}: {exc}")
                else:
                    del self._subscriptions[kind]
            if errors:
                raise RuntimeError("close Scene subscriptions: " + "; ".join(errors))

    # ── consumer-side accessors ────────────────────────────────────────────
    def latest(self, kind: str) -> tuple[Any, float, int]:
        """(msg, stamp_unix, count); msg is None until the first message arrives."""
        subscription = self._subscriptions.get(kind)
        if subscription is None or subscription[1] is None:
            return None, 0.0, 0
        return subscription[1].read()

    def has(self, kind: str) -> bool:
        subscription = self._subscriptions.get(kind)
        return subscription is not None and subscription[1] is not None

    # ── tf2 accessors ────────────────────────────────────────────────────
    def lookup_transform_4x4(
        self,
        target_frame: str,
        source_frame: str,
        stamp: Any = None,
    ):
        """4x4 transform mapping points from `target_frame` into `source_frame`, or None.

        `stamp` (a message header stamp) asks for the transform at that moment:
        a frame is placed with the pose the robot had when it was captured, not
        the pose it has once detection on it has finished. Outside the buffered
        history the latest transform is used, as before.
        """
        buffer = self._tf_buffer
        if buffer is None:
            return None
        import numpy as np
        from rclpy.duration import Duration
        from rclpy.time import Time
        tf = None
        if stamp is not None:
            try:
                tf = buffer.lookup_transform(
                    source_frame, target_frame,
                    Time.from_msg(stamp),
                    Duration(seconds=0.1),
                )
            except Exception as e:  # noqa: BLE001
                log.debug("[scene-ros] tf2 %s→%s at the frame stamp failed: %s",
                          source_frame, target_frame, e)
        if tf is None:
            try:
                tf = buffer.lookup_transform(
                    source_frame, target_frame,
                    Time(),
                    Duration(seconds=0.1),
                )
            except Exception as e:  # noqa: BLE001
                log.debug("[scene-ros] tf2 4x4 %s→%s failed: %s",
                          source_frame, target_frame, e)
                return None
        t = tf.transform.translation
        q = tf.transform.rotation
        # Quaternion → 3x3 rotation.
        x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
        n = x*x + y*y + z*z + w*w
        if n < 1e-12:
            return None
        s = 2.0 / n
        wx, wy, wz = s*w*x, s*w*y, s*w*z
        xx, xy, xz = s*x*x, s*x*y, s*x*z
        yy, yz, zz = s*y*y, s*y*z, s*z*z
        R = np.array([
            [1.0 - (yy + zz), xy - wz,         xz + wy],
            [xy + wz,         1.0 - (xx + zz), yz - wx],
            [xz - wy,         yz + wx,         1.0 - (xx + yy)],
        ], dtype=np.float64)
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = R
        T[:3, 3] = [float(t.x), float(t.y), float(t.z)]
        return T
