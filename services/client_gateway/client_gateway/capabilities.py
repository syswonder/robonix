from __future__ import annotations

import asyncio
import hashlib
import json
import logging
import math
import time
from concurrent.futures import ThreadPoolExecutor
from uuid import uuid4
from dataclasses import dataclass
from threading import Event, Lock, RLock, Thread
from xml.etree import ElementTree

from PIL import Image

from robonix_api.atlas_types import Channel, ContractDescriptor, GrpcParams, LifecycleState, Ros2Params, Transport

from .classification import (
    SNAPSHOT_IDS, TRANSPORT_PRIORITY as CLASSIFICATION_PRIORITY,
    classify as classify_contract,
)
from .config import GatewayConfig, Limits, MoveLimits
from .controls import Controls, MoveRequest, check_move_response, move_request
from .errors import CommandError
from .rendering import (
    RENDER_KINDS, Sample, SampleView, _jsonable, compressed_image, depth_image, jpeg,
    laser_scan, mapped_view, project_sample, render_options, validate_render_message,
)

log = logging.getLogger(__name__)
# Public SDK connect_channel() uses a shared 30-second preparation deadline.
SDK_CONNECT_TIMEOUT_S = 30
MAX_CHANNELS = 128
RGB = "robonix/primitive/camera/rgb"
ODOM = "robonix/primitive/chassis/odom"
TWIST = "robonix/primitive/chassis/twist_in"
BINARY_KINDS = {"pointcloud", "scan2d", "occupancy_grid", "depth"}
TRANSPORT_PRIORITY = {getattr(Transport, name.upper()): priority
                      for name, priority in CLASSIFICATION_PRIORITY.items()}
BINARY_TYPES = {
    "pointcloud": "sensor_msgs/msg/PointCloud2",
    "scan2d": "sensor_msgs/msg/LaserScan",
    "occupancy_grid": "nav_msgs/msg/OccupancyGrid",
    "depth": "sensor_msgs/msg/Image",
}


def classify(contract: ContractDescriptor, transport: Transport, read_only_contracts=()) -> tuple[str, str, str]:
    return classify_contract(contract.id, contract.mode, contract.io_msg_type, transport.name.lower(), read_only_contracts)


def instance_id(provider_id: str, contract_id: str) -> str:
    return hashlib.sha256(f"{provider_id}\0{contract_id}".encode()).hexdigest()[:32]


@dataclass(frozen=True)
class Binding:
    provider_id: str
    contract: ContractDescriptor
    registration_id: str
    kind: str
    params: Ros2Params | GrpcParams | None
    transport: Transport = Transport.ROS2
    limits: Limits | None = None
    access: str = ""
    reason: str = ""
    steps: MoveLimits | None = None

    @property
    def contract_id(self) -> str:
        return self.contract.id


class Instance:
    def __init__(self, ident: str, binding: Binding, config: GatewayConfig):
        self.id = ident
        self.binding = binding
        self.config = config
        self.channel: Channel | None = None
        decode = compressed_image if binding.contract.io_msg_type == "sensor_msgs/msg/CompressedImage" else jpeg
        self.view = SampleView(binding.kind, decode)
        self.sequence = 0
        self.generation = 0
        self.sample_lock = Lock()
        self.etag_prefix = uuid4().hex
        self.raw_sample = None
        self.render_cache = {}
        self.render_lock = Lock()
        self.decode_error = ""
        self.last_sample = float("-inf")
        self.last_sample_at = float("-inf")
        self.sample_invalid = False
        # Smoothed arrival rate, exposed as sample_rate_hz so clients can see
        # what the provider can actually sustain.
        self.rate_hz = 0.0
        self.reason: str | None = None
        self.active = False
        self.last_access = 0.0
        self.reader: Thread | None = None
        self.reader_stop = Event()
        self.retry_at = 0.0
        self.retry_delay = 1.0

    def start_reader(self):
        if self.reader is not None or self.channel is None:
            return
        self.reader_stop = Event()
        self.reader = Thread(target=self._read_stream, args=(self.channel, self.generation, self.reader_stop), name=f"gateway-{self.id}",
                             daemon=True)
        self.reader.start()

    def stop_reader(self):
        self.reader_stop.set()
        reader, self.reader = self.reader, None
        if reader is not None and reader.is_alive():
            reader.join(timeout=1.0)

    def release_channel(self):
        """Hand the channel to the caller for closing."""
        with self.sample_lock:
            self.generation += 1
            self.last_sample = float("-inf")
            self.rate_hz = 0.0
            channel, self.channel = self.channel, None
        if channel is None:
            return None
        if self.binding.access == "stream_out":
            # The SDK only marks a server stream terminal after a clean end;
            # a cancelled topic stream still owns its Atlas edge. Mark it so
            # channel.close() can release the edge instead of raising.
            execution = getattr(channel, "_execution", None)
            if execution is not None:
                execution.terminal = True
        return channel

    def _read_stream(self, channel, generation, stop):
        """Consume a long-lived gRPC topic_out as a background source."""
        try:
            for message in channel.call({}, timeout=None):
                if stop.is_set():
                    break
                self.on_message(message, generation)
        except Exception as exc:
            if not stop.is_set():
                log.warning("Stream %s ended: %s", self.binding.contract_id, exc)
        finally:
            with self.sample_lock:
                if generation == self.generation:
                    if not stop.is_set():
                        self.reason = "Stream ended"
                    self.retry_at = time.monotonic() + self.retry_delay
                    self.retry_delay = min(self.retry_delay * 2, 30.0)
                    self.reader = None

    def on_message(self, message, generation=None):
        now = time.monotonic()
        kind = self.binding.kind
        with self.sample_lock:
            if generation is not None and (generation != self.generation or not self.active):
                return
            generation = self.generation
            # Accept incoming frames at the highest rate a stream may request;
            # per-stream fps throttling happens in the stream loop.
            interval = (1 / self.config.camera_fps_max if kind == "rgb" else
                        0.05 if kind == "odometry" else 0.1)
            if now - self.last_sample < interval:
                return
            previous = self.last_sample
            self.last_sample = now
            if previous > 0:
                delta = now - previous
                if delta > 0:
                    instant = 1 / delta
                    self.rate_hz = instant if not self.rate_hz else self.rate_hz * 0.9 + instant * 0.1
            self.sequence += 1
            sequence = self.sequence
            self.retry_delay = 1.0
            self.retry_at = 0.0
        try:
            validate_render_message(message, kind)
        except (ValueError, TypeError, AttributeError, KeyError, OSError, OverflowError, Image.DecompressionBombError) as exc:
            with self.sample_lock:
                if generation == self.generation and sequence == self.sequence:
                    self.view.sample = self.raw_sample = None
                    self.last_sample_at = now
                    self.sample_invalid = True
                    self.decode_error = str(exc)
                    self.reason = "Sample could not be decoded"
            return
        with self.sample_lock:
            if generation != self.generation or sequence != self.sequence:
                return
            raw = self.raw_sample = Sample(now, message, sequence=sequence)
        try:
            rendered = project_sample(raw, kind, self.binding.contract)
        except (ValueError, TypeError, AttributeError, KeyError, OverflowError) as exc:
            with self.sample_lock:
                if generation == self.generation and sequence == self.sequence:
                    self.view.sample = None
                    self.last_sample_at = now
                    self.sample_invalid = True
                    self.decode_error = str(exc)
                    self.reason = "Sample could not be decoded"
            return
        with self.sample_lock:
            if generation != self.generation or sequence != self.sequence:
                return
            self.view.sample = rendered
            self.view.error = ""
            self.reason = None
            self.decode_error = ""
            self.last_sample_at = now
            self.sample_invalid = False

    def rendered(self, kind="", mapping=""):
        if not kind and not mapping:
            return self.view
        kind, paths = render_options(kind or self.binding.kind, mapping)
        raw = self.raw_sample
        if raw is None:
            raise CommandError(503, "No sample yet; wait for the source before applying this view")
        key = (kind, json.dumps(paths, sort_keys=True))
        with self.render_lock:
            cached = self.render_cache.get(key)
            if cached is not None and cached[0] is raw:
                return cached[1]
            view = mapped_view(raw, kind, paths, self.binding.contract, self.config.camera_quality)
            with self.sample_lock:
                # Idle expiry or a newer frame can win while a view is rendering.
                if self.raw_sample is raw:
                    if key not in self.render_cache and len(self.render_cache) >= 4:
                        del self.render_cache[next(iter(self.render_cache))]
                    self.render_cache[key] = (raw, view)
            return view

    def status(self, discovery_ok: bool) -> str:
        if self.binding.kind == "unsupported":
            return "unsupported"
        if self.binding.kind in {"twist", "move"} and self.binding.reason:
            return "unavailable"
        if self.binding.kind in {"move", "query", "stream"}:
            return "ready" if discovery_ok else "unavailable"
        if self.binding.access in {"subscribe", "stream_out"} and not self.active:
            return "idle"
        if self.binding.kind == "twist":
            if self.reason:
                return "unavailable"
            return "ready" if discovery_ok else "unavailable"
        if self.channel is None:
            return "unavailable"
        if self.view.sample is not None:
            return "ready"
        return "unavailable" if self.reason or self.view.error else "waiting"

    def public(self, discovery_ok: bool, control=None) -> dict:
        binding = self.binding
        title = binding.provider_id
        if binding.contract_id not in {RGB, ODOM, TWIST}:
            title += " · " + binding.contract_id.rsplit("/", 1)[-1]
        result = dict(id=self.id, provider_id=binding.provider_id, contract_id=binding.contract_id,
                      contract_version=binding.contract.version, title=title,
                      kind=binding.kind, status=self.status(discovery_ok),
                      mode=binding.contract.mode)
        if self.reason or self.view.error:
            result["reason"] = self.reason or self.view.error
        elif binding.reason:
            result["reason"] = binding.reason
        if binding.kind == "unsupported":
            return result
        display_hints = self.config.field_display.get(binding.contract_id, {})
        if binding.kind == "fields" and display_hints:
            result["field_display"] = {
                path: display.model_dump()
                for path, display in display_hints.items()
            }
        if binding.kind in {"twist", "move"}:
            action = "move" if binding.kind == "move" else "command"
            result["command_path"] = f"/api/v1/controllers/{self.id}/{action}"
            result["control_mode"] = binding.kind
            result["registration_id"] = binding.registration_id
            result["control_busy"] = control is not None
            if control and control.reason and (control.bounded or control.controller_id == self.id):
                result["reason"] = control.reason
                result["status"] = "unavailable"
            result["cancel_supported"] = False
            if binding.kind == "twist":
                result["command_ws_path"] = f"/api/v1/controllers/{self.id}/ws"
                result["command_timeout_s"] = self.config.command_timeout_s
            if binding.kind == "twist" and binding.limits:
                result["limits"] = binding.limits.model_dump()
            if binding.kind == "move" and binding.steps:
                result["invoke_timeout_s"] = self.config.action_timeout_s + SDK_CONNECT_TIMEOUT_S + self.config.discovery_timeout_s + 2
                result["steps"] = binding.steps.model_dump()
            return result
        if binding.kind == "query":
            result["invoke_path"] = f"/api/v1/actions/{self.id}/invoke"
            result["action_kind"] = binding.kind
            result["invoke_timeout_s"] = (
                self.config.query_timeout_s
            ) + SDK_CONNECT_TIMEOUT_S + self.config.discovery_timeout_s + 2
            result["read_only"] = True
            result["request_fields"] = [
                {"name": field.name, "type": field.type_name,
                 "array": field.is_array, "primitive": field.is_primitive}
                for field in binding.contract.srv_request_fields
            ]
            if binding.contract_id in SNAPSHOT_IDS:
                result["snapshot_path"] = f"/api/v1/rpc/{self.id}/snapshot"
            return result
        if binding.kind == "stream":
            result["stream_path"] = f"/api/v1/rpc/{self.id}/stream"
            result["stream_mode"] = binding.contract.mode
            result["request_fields"] = [
                {"name": field.name, "type": field.type_name,
                 "array": field.is_array, "primitive": field.is_primitive}
                for field in binding.contract.srv_request_fields
            ]
            return result
        with self.sample_lock:
            sample = self.raw_sample or self.view.sample
            now = time.monotonic()
            seen = math.isfinite(self.last_sample_at)
            result["sample_age_s"] = max(0.0, now - sample.received_at) if sample else None
            result["last_sample_age_s"] = max(0.0, now - self.last_sample_at) if seen else None
            result["sample_state"] = (
                "invalid" if self.sample_invalid or self.view.error else "available" if self.view.sample is not None
                else "expired" if seen else "never_received"
            )
            result["raw_available"] = self.raw_sample is not None
            if binding.kind == "rgb" and self.rate_hz > 0 and sample is not None:
                result["sample_rate_hz"] = round(self.rate_hz, 1)
            if self.decode_error:
                result["decode_error"] = self.decode_error[:200]
        if not self.reason and result["status"] == "waiting" and not seen:
            result["reason"] = "No sample has been received from the provider"
        result["message_type"] = binding.contract.io_msg_type
        result["render_kinds"] = list(RENDER_KINDS)
        result["message_fields"] = [{"name": field.name, "type": field.type_name}
                                    for field in binding.contract.msg_fields]
        result["snapshot_path"] = f"/api/v1/sources/{self.id}/snapshot"
        if binding.kind in BINARY_KINDS:
            result.update(binary_path=f"/api/v1/sources/{self.id}/binary",
                          data_type=BINARY_TYPES[binding.kind])
            if self.view.binary_layout:
                result["binary_layout"] = self.view.binary_layout
        if binding.kind == "rgb":
            result["stream_path"] = f"/api/v1/sources/{self.id}/stream"
        if binding.kind in {"imu", "pose", "odometry", "joints", "fields"}:
            result["ws_path"] = f"/api/v1/sources/{self.id}/ws"
        return result


class Capabilities:
    def __init__(self, atlas, consumer_id: str, config: GatewayConfig):
        self.atlas = atlas
        self.consumer_id = consumer_id
        self.config = config
        self.discovery_ok = False
        self.active_provider_ids: set[str] = set()
        self.on_provider_update = None
        self.instances: dict[str, Instance] = {}
        self.lock = Lock()
        self.connect_lock = RLock()
        self.channel_lock = Lock()
        self.channels: dict[int, Channel] = {}
        self.connecting = 0
        self.closing: set[int] = set()
        self.joint_limits_lock = Lock()
        self.joint_limits_cache = None
        self.retired: list[Channel] = []
        self.controls = Controls()

    def _discover(self) -> tuple[dict[str, Binding], dict[str, str]]:
        timeout = self.config.discovery_timeout_s
        contracts = {c.id: c for c in self.atlas.list_contracts("", timeout=timeout, raise_on_error=True)}
        providers = self.atlas.query(timeout=timeout, raise_on_error=True)
        bindings = {}
        registrations = {}
        for provider in providers:
            if provider.state != LifecycleState.ACTIVE:
                continue
            registrations[provider.id] = provider.registration_id
            ids = {cap.contract_id for cap in provider.capabilities}
            task_contracts = set()
            for cid in ids:
                parent, _, operation = cid.rpartition("/")
                if operation in {"status", "cancel"} and parent in ids:
                    task_contracts.update((parent, cid))
            for cap in provider.capabilities:
                contract = contracts.get(cap.contract_id)
                if contract is None:
                    continue
                if contract.id.endswith("/driver"):
                    continue
                access, kind, reason = classify(contract, cap.transport, self.config.read_only_contracts)
                if kind == "query" and contract.id in task_contracts:
                    access, kind, reason = "unsupported", "unsupported", "Only synchronous read-only queries are supported"
                limits = self.config.controllers.get(provider.id) if kind == "twist" else None
                steps = self.config.move_limits.get(provider.id) if kind == "move" else None
                if (kind == "twist" and limits is None) or (kind == "move" and steps is None):
                    reason = "Controller limits are not configured"
                ident = instance_id(provider.id, cap.contract_id)
                existing = bindings.get(ident)
                if existing is not None:
                    if existing.kind != "unsupported" and kind == "unsupported":
                        continue
                    if existing.kind == "unsupported" and kind != "unsupported":
                        pass
                    elif (TRANSPORT_PRIORITY.get(existing.transport, 9)
                          <= TRANSPORT_PRIORITY.get(cap.transport, 9)):
                        continue
                bindings[ident] = Binding(provider.id, contract, provider.registration_id,
                                          kind, cap.params, cap.transport, limits,
                                          access, reason, steps)
        return bindings, registrations

    def close_channel(self, channel):
        if channel is None:
            return
        key = id(channel)
        with self.channel_lock:
            if key not in self.channels or key in self.closing:
                return
            self.closing.add(key)
            self.retired = [item for item in self.retired if item is not channel]
        try:
            channel.close(timeout=self.config.discovery_timeout_s)
        except Exception:
            log.warning("Could not close channel %s", channel.channel_id, exc_info=True)
            with self.channel_lock:
                self.retired.append(channel)
                self.closing.remove(key)
        else:
            with self.channel_lock:
                self.channels.pop(key)
                self.closing.remove(key)

    def _connect_channel(self, binding: Binding):
        with self.channel_lock:
            if len(self.channels) + self.connecting >= MAX_CHANNELS:
                raise CommandError(503, "Too many open or unclosed channels")
            self.connecting += 1
        try:
            channel = self.atlas.connect_channel(
                consumer_id=self.consumer_id, provider_id=binding.provider_id,
                contract_id=binding.contract_id, transport=binding.transport,
            )
        except BaseException as exc:
            channel = getattr(exc, "channel", None)
            with self.channel_lock:
                self.connecting -= 1
                if channel is not None:
                    self.channels[id(channel)] = channel
                    self.retired.append(channel)
            raise
        with self.channel_lock:
            self.connecting -= 1
            self.channels[id(channel)] = channel
        return channel

    def refresh(self):
        with self.channel_lock:
            retired, self.retired = self.retired, []
        for channel in retired:
            self.close_channel(channel)

        try:
            desired, registrations = self._discover()
            active_provider_ids = set(registrations)
        except Exception as exc:
            with self.lock:
                if self.discovery_ok:
                    log.warning("Atlas discovery unavailable: %s", exc)
                self.discovery_ok = False
            return

        with self.connect_lock:
            with self.lock:
                keep = {key: entry for key, entry in self.instances.items()
                        if self.discovery_ok and desired.get(key) == entry.binding}
                obsolete = [entry for key, entry in self.instances.items() if key not in keep]
                for entry in obsolete:
                    self.controls.stop(entry)
                self.controls.forget_replaced(registrations)
                self.instances = {key: keep.get(key) or Instance(key, binding, self.config)
                                  for key, binding in sorted(desired.items())}
                for entry in self.instances.values():
                    if self.controls.velocity_for(entry):
                        entry.active = True
                self.discovery_ok = True
                self.active_provider_ids = active_provider_ids
                entries = list(self.instances.values())

            if self.on_provider_update:
                self.on_provider_update(active_provider_ids)

            for entry in obsolete:
                channel = entry.release_channel()
                if channel is not None:
                    self.close_channel(channel)
                entry.stop_reader()

            for entry in entries:
                binding = entry.binding
                if binding.kind == "unsupported":
                    continue
                # A reader that exited leaves its channel behind; close it so the
                # next pass can reconnect after the backoff.
                if (binding.access == "stream_out" and entry.channel is not None
                        and entry.reader is None):
                    entry.stop_reader()
                    self.close_channel(entry.release_channel())
                # Sources are lazy: discovered but not opened until a consumer asks.
                if not entry.active:
                    continue
                self._open_entry(entry)

    def _open_entry(self, entry: "Instance") -> None:
        with self.connect_lock:
            with self.lock:
                if self.instances.get(entry.id) is not entry:
                    return
            binding = entry.binding
            if (entry.channel is not None
                    or binding.access in {"call", "server_stream"}):
                return
            if binding.access == "stream_out" and time.monotonic() < entry.retry_at:
                return
            with entry.sample_lock:
                entry.generation += 1
                generation = entry.generation
            channel = None
            try:
                channel = self._connect_channel(binding)
                if binding.access == "subscribe":
                    channel.subscribe(lambda message: entry.on_message(message, generation))
            except Exception as exc:
                with entry.sample_lock:
                    entry.generation += 1
                    entry.view.sample = entry.raw_sample = None
                    entry.last_sample = float("-inf")
                if channel is not None:
                    self.close_channel(channel)
                reason = ("Stream could not be opened"
                          if binding.access == "stream_out"
                          else "ROS 2 message type is unavailable"
                          if isinstance(exc, (ImportError, AttributeError))
                          else "ROS 2 channel could not be opened")
                if entry.reason != reason:
                    log.warning("Cannot open %s on %s: %s", binding.contract_id, binding.provider_id, exc)
                entry.reason = reason
                if binding.access == "stream_out":
                    entry.retry_at = time.monotonic() + entry.retry_delay
                    entry.retry_delay = min(entry.retry_delay * 2, 30.0)
                return
            with entry.sample_lock:
                keep = generation == entry.generation and entry.active
                if keep:
                    entry.channel = channel
                    if entry.reason != "Sample could not be decoded":
                        entry.reason = None
            if not keep:
                self.close_channel(channel)
            elif binding.access == "stream_out":
                entry.start_reader()

    def activate(self, ident: str, touch_only: bool = False):
        """Open a source on demand and remember when it was last used."""
        with self.lock:
            entry = self.instances.get(ident)
            if entry is None:
                return None
            if touch_only or entry.binding.access not in {"subscribe", "stream_out", "publish"}:
                entry.last_access = time.monotonic()
                return entry
            if entry.active and entry.channel is not None:
                entry.last_access = time.monotonic()
                return entry
        with self.connect_lock:
            with self.lock:
                if self.instances.get(ident) is not entry:
                    return None
                entry.last_access = time.monotonic()
                entry.active = True
                need_open = entry.channel is None
            if need_open:
                self._open_entry(entry)
            return entry

    def expire_idle(self) -> None:
        """Release sources nobody has read for `source_idle_ttl_s`."""
        ttl = self.config.source_idle_ttl_s
        now = time.monotonic()
        with self.lock:
            entries = list(self.instances.values())
        for entry in entries:
            with self.connect_lock:
                with self.lock:
                    if not entry.active or entry.binding.access not in {"subscribe", "stream_out"}:
                        continue
                    if entry.last_access and now - entry.last_access <= ttl:
                        continue
                    log.info("idle-expire %s", entry.binding.contract_id)
                    entry.active = False
                channel = entry.release_channel()
                if channel is not None:
                    self.close_channel(channel)
                entry.stop_reader()
                with entry.sample_lock:
                    entry.sample_invalid |= bool(entry.view.error)
                    entry.view.sample = entry.raw_sample = None
                    entry.render_cache.clear()
                    entry.view.encoded = (None, None, None)
                    entry.view.error = ""
                    entry.rate_hz = 0.0
                    entry.reason = None

    def expire_controls(self):
        with self.lock:
            now = time.monotonic()
            for entry in self.instances.values():
                control = self.controls.velocity_for(entry)
                if control and (not self.discovery_ok or now >= control.deadline):
                    self.controls.stop(entry)

    async def monitor_controls(self, stop):
        # Stop commands must check their deadlines even when other I/O is busy.
        loop = asyncio.get_running_loop()
        with ThreadPoolExecutor(max_workers=1, thread_name_prefix="gateway-watchdog") as executor:
            while not stop.is_set():
                await loop.run_in_executor(executor, self.expire_controls)
                try:
                    await asyncio.wait_for(stop.wait(), timeout=0.05)
                except asyncio.TimeoutError:
                    continue

    async def run(self, stop: asyncio.Event):
        controls = asyncio.create_task(self.monitor_controls(stop))
        try:
            while not stop.is_set():
                await asyncio.to_thread(self.refresh)
                try:
                    await asyncio.to_thread(self.expire_idle)
                except Exception:
                    log.exception("idle sweep failed")
                try:
                    await asyncio.wait_for(stop.wait(), timeout=self.config.discovery_interval_s)
                except asyncio.TimeoutError:
                    continue
        finally:
            stop.set()
            await controls
            await asyncio.to_thread(self.close)

    def close(self):
        with self.lock:
            entries, self.instances = self.instances, {}
            self.discovery_ok = False
            for entry in entries.values():
                self.controls.stop(entry)

        with self.channel_lock:
            retired, self.retired = self.retired, []
        for entry in entries.values():
            channel = entry.release_channel()
            if channel is not None:
                self.close_channel(channel)
            entry.stop_reader()
        for channel in retired:
            self.close_channel(channel)

    def joint_limits(self):
        contracts = ("robonix/system/soma/get_yaml", "robonix/system/soma/get_urdf")
        with self.lock:
            bindings = [next((entry.binding for entry in self.instances.values()
                              if entry.binding.contract_id == contract), None) for contract in contracts]
        if not self.discovery_ok or any(binding is None for binding in bindings):
            raise CommandError(503, "Soma joint limits are unavailable")
        key = tuple((binding.provider_id, binding.registration_id) for binding in bindings)
        with self.joint_limits_lock:
            cached = self.joint_limits_cache
            if cached and cached[0] == key and time.monotonic() < cached[1]:
                return cached[2]
            response = None
            try:
                for binding, request in zip(bindings, ({}, None)):
                    if request is None:
                        request = {"robot_id": response.robot_id}
                    channel = self._connect_channel(binding)
                    try:
                        response = channel.call(request, timeout=self.config.query_timeout_s)
                    finally:
                        self.close_channel(channel)
                xml = response.urdf_xml
                if len(xml) > 4 * 1024 * 1024:
                    raise ValueError("URDF exceeds the metadata limit")
                limits = {}
                for joint in ElementTree.fromstring(xml).iter("joint"):
                    limit = joint.find("limit")
                    if joint.get("type") == "fixed" or limit is None or not joint.get("name"):
                        continue
                    try:
                        lower, upper = float(limit.get("lower")), float(limit.get("upper"))
                    except (TypeError, ValueError):
                        continue
                    if math.isfinite(lower) and math.isfinite(upper) and lower <= upper:
                        limits[joint.get("name")] = [lower, upper]
            except Exception as exc:
                raise CommandError(503, "Soma joint limits could not be read") from exc
            result = {"limits": limits}
            self.joint_limits_cache = (key, time.monotonic() + 30, result)
            return result

    def catalog(self) -> dict:
        with self.lock:
            entries = list(self.instances.values())
            ok = self.discovery_ok
            controllers = [entry.public(ok, self.controls.active.get(entry.binding.provider_id))
                           for entry in entries if entry.binding.kind in {"twist", "move"}]
        catalog = {
            "catalog_version": 2,
            "discovery_ok": ok,
            "sources_ws_path": "/api/v1/sources/ws",
            "stream_limits": {
                "fps_default": self.config.camera_fps,
                "fps_max": self.config.camera_fps_max,
                "quality_default": self.config.camera_quality,
                "quality_max": self.config.camera_quality_max,
            },
            "sources": [e.public(ok) for e in entries
                        if e.binding.kind not in {"twist", "move", "query", "stream", "unsupported"}],
            "controllers": controllers,
            "queries": [e.public(ok) for e in entries if e.binding.kind == "query"],
            "streams": [e.public(ok) for e in entries if e.binding.kind == "stream"],
        }
        unsupported = [e.public(ok) for e in entries if e.binding.kind == "unsupported"]
        if unsupported:
            catalog["unsupported"] = unsupported
        return catalog

    def source(self, ident: str) -> Instance | None:
        with self.lock:
            entry = self.instances.get(ident)
            return (entry if entry and entry.binding.kind not in
                    {"twist", "move", "query", "stream", "unsupported"} else None)

    def _validate_twist_command(self, entry: Instance, linear: float, lateral: float, angular: float, registration) -> None:
        if registration is not None and entry.binding.registration_id != registration:
            raise CommandError(409, "Controller registration changed")
        limits = entry.binding.limits
        if limits is None:
            raise CommandError(403, "Controller limits are not configured")
        if (abs(lateral) > limits.linear_y_max_mps or abs(linear) > limits.linear_x_max_mps
                or abs(angular) > limits.angular_z_max_rad_s):
            raise CommandError(422, "Velocity exceeds controller limits")

    def publish(self, ident: str, linear: float, angular: float, owner: str = "", lateral: float = 0.0, *, registration=None):
        if not all(math.isfinite(value) for value in (linear, lateral, angular)):
            raise CommandError(422, "Velocity must be finite")
        for attempt in range(2):
            with self.lock:
                entry = self.instances.get(ident)
                if not entry or entry.binding.kind != "twist":
                    raise CommandError(404, "Unknown controller")
                self._validate_twist_command(entry, linear, lateral, angular, registration)
                if entry.channel is not None:
                    if not self.discovery_ok and (linear or lateral or angular):
                        raise CommandError(503, "Controller is unavailable")
                    entry.last_access = time.monotonic()
                    entry.active = True
                    self.controls.velocity(entry, owner, linear, lateral, angular, self.config.command_timeout_s)
                    return
                if attempt > 0 or not self.discovery_ok:
                    raise CommandError(503, "Controller is unavailable")
            self.activate(ident)

    def move(self, ident: str, forward_m: float, rotate_deg: float, owner: str = "", *, registration=None, request_id=None):
        if not math.isfinite(forward_m) or not math.isfinite(rotate_deg):
            raise CommandError(422, "Move values must be finite")
        with self.lock:
            parameters = (ident, registration, forward_m, rotate_deg)
            if request_id is not None and self.controls.move_retry(owner, request_id, parameters):
                return
            entry = self.instances.get(ident)
            if not entry or entry.binding.kind != "move":
                raise CommandError(404, "Unknown move controller")
            if registration is not None and entry.binding.registration_id != registration:
                raise CommandError(409, "Controller registration changed")
            steps = entry.binding.steps
            if steps is None:
                raise CommandError(403, "Controller limits are not configured")
            if abs(forward_m) > steps.forward_m or abs(rotate_deg) > steps.rotate_deg:
                raise CommandError(422, "Move exceeds the configured bounded step")
            if bool(forward_m) == bool(rotate_deg):
                raise CommandError(422, "Provide exactly one of forward_m or rotate_deg")
            if not self.discovery_ok:
                raise CommandError(503, "Controller is unavailable")
            if sum(op.bounded for op in self.controls.active.values()) >= self.config.max_active_executions:
                raise CommandError(503, "Too many active or unconfirmed moves")
            operation = self.controls.claim(entry, owner, moving=True, bounded=True)
            record = None
            if request_id is not None:
                record = self.controls.move_requests[request_id] = MoveRequest(owner, parameters)
        unconfirmed = False
        error = None
        try:
            channel = self._connect_channel(entry.binding)
            try:
                with self.lock:
                    if (not self.discovery_ok or self.controls.active.get(operation.provider_id) is not operation
                            or self.instances.get(ident) is None or self.instances[ident].binding != entry.binding):
                        raise RuntimeError("Controller changed before the move was submitted")
                request = move_request(forward_m, rotate_deg)
                unconfirmed = True
                response = channel.call(request, timeout=self.config.action_timeout_s)
                check_move_response(response)
                unconfirmed = False
            finally:
                self.close_channel(channel)
        except Exception as exc:
            log.warning("Bounded move failed: %s", exc)
            detail = "Move result is unconfirmed" if unconfirmed else "Move was not submitted"
            error = (503, f"{detail}: {str(exc)[:250]}")
            raise CommandError(*error) from exc
        finally:
            with self.lock:
                if record is not None:
                    record.error = error
                    record.finished = True
                if unconfirmed:
                    operation.reason = "Move result is unconfirmed; retry is blocked until provider replacement"
                else:
                    self.controls.release(operation)

    def invoke(self, ident: str, request: dict):
        if not isinstance(request, dict):
            raise CommandError(422, "Action request must be an object")
        with self.lock:
            entry = self.instances.get(ident)
            if not entry or entry.binding.kind != "query":
                raise CommandError(404, "Unknown query")
            if not self.discovery_ok:
                raise CommandError(503, "Action is unavailable")
            binding = entry.binding
        return _jsonable(self._call_query(binding, request), max_items=512)

    def _call_query(self, binding, request):
        channel = None
        try:
            channel = self._connect_channel(binding)
            # Capabilities can change between catalog discovery and connection.
            result = channel.call(request, timeout=self.config.query_timeout_s)
            if binding.transport == Transport.MCP and binding.contract_id in SNAPSHOT_IDS:
                # Some MCP providers return the sensor message without its service envelope.
                field, data = ("scan", "ranges") if binding.contract_id.endswith("lidar/snapshot") else ("image", "data")
                payload = getattr(result, field, None)
                if payload is not None and len(getattr(payload, data, ())) == 0:
                    raw = channel.raw_response
                    if isinstance(raw, dict) and data in raw and field not in raw:
                        result = type(result).from_dict({field: raw})
            return result
        except CommandError:
            raise
        except Exception as exc:
            log.warning("Query failed: %s", exc)
            raise CommandError(503, f"Query failed: {exc}") from exc
        finally:
            if channel is not None:
                self.close_channel(channel)

    def open_stream(self, ident: str, request: dict):
        if not isinstance(request, dict):
            raise CommandError(422, "Stream request must be an object")
        with self.lock:
            entry = self.instances.get(ident)
            if not entry or entry.binding.kind != "stream":
                raise CommandError(404, "Unknown stream")
            if not self.discovery_ok:
                raise CommandError(503, "Stream is unavailable")
            binding = entry.binding
        if binding.contract.mode != "rpc_server_stream":
            raise CommandError(422, "Only server streams are supported")
        channel = None
        try:
            channel = self._connect_channel(binding)
            # Server streams are long-lived; the websocket owns the lifetime and
            # closes the channel on disconnect, so no whole-stream deadline here.
            # A cancelled stream does not become terminal in the SDK, so mark it
            # to let close() release the Atlas edge.
            execution = getattr(channel, "_execution", None)
            if execution is not None:
                execution.terminal = True
            return channel, iter(channel.call(request, timeout=None))
        except Exception as exc:
            if channel is not None:
                self.close_channel(channel)
            log.warning("Stream open failed: %s", exc)
            raise CommandError(503, "Stream could not be opened") from exc

    @staticmethod
    def jsonable(value):
        return _jsonable(value)

    def snapshot_query(self, ident: str) -> dict:
        with self.lock:
            entry = self.instances.get(ident)
            if (not entry or entry.binding.kind != "query"
                    or entry.binding.contract_id not in SNAPSHOT_IDS):
                raise CommandError(404, "Unknown snapshot query")
            binding = entry.binding
        result = self._call_query(binding, {})
        try:
            if binding.contract_id.endswith("camera/depth_snapshot"):
                validate_render_message(result.image, "depth")
                preview, _, layout = depth_image(result.image)
                return {"media_type": "image/jpeg", "body": preview, "layout": layout}
            if binding.contract_id.endswith("camera/snapshot"):
                validate_render_message(result.image, "rgb")
                return {"media_type": "image/jpeg", "body": jpeg(result.image), "layout": None}
            validate_render_message(result.scan, "scan2d")
            payload, layout = laser_scan(result.scan)
            return {"media_type": "application/octet-stream", "body": payload, "layout": layout}
        except (ValueError, TypeError, AttributeError) as exc:
            raise CommandError(422, "Snapshot could not be decoded") from exc
