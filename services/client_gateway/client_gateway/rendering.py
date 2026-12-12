"""Sample validation, projections and bounded browser representations."""

from __future__ import annotations

import io
import json
import math
import re
import struct
from collections.abc import Sequence
from dataclasses import replace
from itertools import islice
from numbers import Integral, Real
from threading import Lock
from typing import NamedTuple

from PIL import Image
from robonix_api.atlas_types import ContractDescriptor

from .errors import CommandError

RENDER_KINDS = ("fields", "rgb", "depth", "pointcloud", "scan2d", "occupancy_grid",
                "pose", "odometry", "imu", "joints")
FIELD_PATH = re.compile(r"[A-Za-z][A-Za-z0-9_]*(?:\.[A-Za-z][A-Za-z0-9_]*){0,12}")


def render_options(kind: str, mapping: str) -> tuple[str, dict]:
    if kind not in RENDER_KINDS:
        raise CommandError(422, "Unknown render kind")
    if len(mapping) > 4096:
        raise CommandError(422, "Field mapping is too large")
    try:
        paths = json.loads(mapping or "{}")
    except (ValueError, RecursionError) as exc:
        raise CommandError(422, "Field mapping must be a JSON object") from exc
    if not isinstance(paths, dict) or len(paths) > 32:
        raise CommandError(422, "Field mapping must contain at most 32 paths")
    for target, source in paths.items():
        if (not isinstance(source, str) or not FIELD_PATH.fullmatch(source)
                or (target != "$" and not FIELD_PATH.fullmatch(target))):
            raise CommandError(422, "Use dot-separated public field paths in the mapping")
    return kind, paths


MAX_RENDER_BYTES = 64 * 1024 * 1024
MAX_RENDER_PIXELS = 16 * 1024 * 1024


def validate_render_message(message, kind):
    def sequence(value, name, limit=MAX_RENDER_BYTES):
        if isinstance(value, (str, Real)) or not hasattr(value, "__len__"):
            raise ValueError(f"{name} must be an array or binary buffer, not a scalar")
        try:
            size = memoryview(value).nbytes
        except TypeError:
            size = len(value)
        if size > limit:
            raise ValueError(f"{name} exceeds the rendering limit of {limit} bytes/items")

    if kind in {"rgb", "depth", "pointcloud", "occupancy_grid"}:
        sequence(message.data, "data")
    if kind in {"rgb", "depth"}:
        if kind == "rgb" and (hasattr(message, "format")
                or str(getattr(message, "encoding", "")).lower() in {"jpeg", "jpg", "png"}):
            with Image.open(io.BytesIO(bytes(message.data))) as image:
                width, height = image.size
        else:
            width, height = int(message.width), int(message.height)
        if width <= 0 or height <= 0 or width * height > MAX_RENDER_PIXELS:
            raise ValueError("Image dimensions exceed the rendering limit of 16 megapixels")
        if not hasattr(message, "format"):
            encoding = str(getattr(message, "encoding", "")).lower()
            pixels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4,
                      "mono8": 1, "8uc1": 1, "16uc1": 2, "32fc1": 4}
            if encoding in pixels and (int(message.step) < width * pixels[encoding]
                    or len(message.data) < int(message.step) * height):
                raise ValueError("Image dimensions do not match the payload")
    if kind == "pointcloud":
        width, height = int(message.width), int(message.height)
        step, row_step = int(message.point_step), int(message.row_step)
        if (width < 0 or height < 0 or step <= 0 or row_step < width * step
                or row_step * height > MAX_RENDER_BYTES or len(message.data) < row_step * height):
            raise ValueError("Point-cloud dimensions do not match the payload")
        sizes = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}
        if len(message.fields) > 64:
            raise ValueError("Too many point-cloud fields")
        for field in message.fields:
            size = sizes.get(int(field.datatype))
            if (size is None or int(field.count) < 1 or int(field.offset) < 0
                    or int(field.offset) + size * int(field.count) > step):
                raise ValueError("Invalid point-cloud field layout")
    if kind == "occupancy_grid":
        width, height = int(message.info.width), int(message.info.height)
        if width < 0 or height < 0 or width * height > MAX_RENDER_PIXELS or len(message.data) < width * height:
            raise ValueError("Grid dimensions do not match the payload")
    if kind == "scan2d":
        sequence(message.ranges, "ranges", 1_000_000)
        sequence(getattr(message, "intensities", ()), "intensities", 1_000_000)
    if kind == "joints":
        for name in ("name", "position", "velocity", "effort"):
            sequence(getattr(message, name), name, 10_000)


class RenderMessage:
    """Expose mapped fields without copying a message's binary payload."""

    def __init__(self, message, paths, prefix=""):
        self._message = message
        self._paths = paths
        self._prefix = prefix

    def _read(self, path):
        value = self._message
        for name in path.split("."):
            value = value[name] if isinstance(value, dict) else getattr(value, name)
        return value

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        target = self._prefix + name
        if target in self._paths:
            return self._read(self._paths[target])
        if any(path.startswith(target + ".") for path in self._paths):
            return RenderMessage(self._message, self._paths, target + ".")
        root = self._paths.get("$", "")
        return self._read((root + "." if root else "") + target)

    def get_fields_and_field_types(self):
        root = self._read(self._paths["$"]) if "$" in self._paths else self._message
        if self._prefix:
            try:
                root = self._read((self._paths.get("$", "") + "." + self._prefix[:-1]).strip("."))
            except (AttributeError, KeyError):
                root = None
        if hasattr(root, "get_fields_and_field_types"):
            names = list(root.get_fields_and_field_types())
        elif hasattr(root, "DESCRIPTOR"):
            names = [field.name for field in root.DESCRIPTOR.fields]
        elif isinstance(root, dict):
            names = list(root)
        else:
            names = list(vars(root)) if root is not None and hasattr(root, "__dict__") else []
        names += [path[len(self._prefix):].split(".")[0] for path in self._paths
                  if path != "$" and path.startswith(self._prefix)]
        return dict.fromkeys(name for name in names if not name.startswith("_"))


MAX_FIELDS = 64
MAX_DEPTH = 4
MAX_ARRAY_ITEMS = 8
MAX_TEXT_LENGTH = 256


def jpeg(message, quality: int = 80) -> bytes:
    """JPEG bytes for a camera message; quality applies to raw encodings only."""
    encoding = message.encoding.lower()
    if encoding in {"jpeg", "jpg"}:
        return bytes(message.data)
    if encoding in {"16uc1", "32fc1"}:
        import numpy as np
        index, valid, _, _ = depth_indices(message)
        pixels = np.rint(index.astype(np.float32) * (255 / (_DEPTH_LEVELS - 1))).astype(np.uint8)
        pixels[~valid] = 0
        image = Image.fromarray(pixels, mode="L")
        output = io.BytesIO()
        image.save(output, format="JPEG", quality=quality)
        return output.getvalue()
    raw_mode = {"rgb8": "RGB", "bgr8": "BGR", "rgba8": "RGBA",
                "bgra8": "BGRA", "mono8": "L", "8uc1": "L"}.get(encoding)
    if raw_mode is None:
        raise ValueError(f"Unsupported camera encoding: {encoding}")
    mode = {"BGR": "RGB", "BGRA": "RGBA"}.get(raw_mode, raw_mode)
    image = Image.frombytes(mode, (message.width, message.height), bytes(message.data),
                            "raw", raw_mode, message.step, 1)
    output = io.BytesIO()
    image.convert("RGB").save(output, format="JPEG", quality=quality)
    return output.getvalue()


def compressed_image(message, quality: int = 80) -> bytes:
    parts = str(getattr(message, "format", "")).lower().split(";", 1)
    codec = parts[-1].split()
    fmt = codec[0] if codec else ""
    data = bytes(message.data)
    if fmt in {"jpeg", "jpg"}:
        # Already JPEG: pass it through instead of re-encoding at another quality.
        return data
    if fmt == "png":
        image = Image.open(io.BytesIO(data)).convert("RGB")
        output = io.BytesIO()
        image.save(output, format="JPEG", quality=quality)
        return output.getvalue()
    raise ValueError(f"Unsupported compressed image format: {fmt or 'unknown'}")


def laser_scan(message) -> tuple[bytes, dict]:
    ranges = list(getattr(message, "ranges", ()))
    intensities = list(getattr(message, "intensities", ()))
    payload = struct.pack(f"<{len(ranges)}f", *[float(value) for value in ranges]) if ranges else b""
    if intensities:
        payload += struct.pack(f"<{len(intensities)}f", *[float(value) for value in intensities])
    layout = {
        "angle_min": float(message.angle_min),
        "angle_max": float(message.angle_max),
        "angle_increment": float(message.angle_increment),
        "range_min": float(message.range_min),
        "range_max": float(message.range_max),
        "ranges_count": len(ranges),
        "intensities_count": len(intensities),
        "little_endian": True,
    }
    return payload, layout


def occupancy_grid(message) -> tuple[bytes, dict]:
    info = message.info
    raw = message.data
    # rclpy hands over an array('b') whose two's-complement bytes are already
    # the wire format; the per-cell Python pass cost a quarter second per
    # 1024x1024 map. Other transports deliver plain sequences.
    data = raw.tobytes() if hasattr(raw, "tobytes") else bytes((int(value) + 256) % 256 for value in raw)
    layout = {
        "width": int(info.width),
        "height": int(info.height),
        "resolution": float(info.resolution),
        "origin": {
            "position": {axis: float(getattr(info.origin.position, axis)) for axis in "xyz"},
            "orientation": {axis: float(getattr(info.origin.orientation, axis)) for axis in "xyzw"},
        },
        "data_size": len(data),
    }
    return data, layout


def joint_state(message) -> dict:
    return {
        "stamp": {"sec": int(message.header.stamp.sec), "nanosec": int(message.header.stamp.nanosec)},
        "names": list(message.name),
        "positions": [float(value) for value in message.position],
        "velocities": [float(value) for value in message.velocity],
        "efforts": [float(value) for value in message.effort],
    }


def _depth_color(value: float) -> tuple[int, int, int]:
    stops = (
        (0.0, (0, 0, 128)),
        (0.25, (0, 200, 255)),
        (0.5, (0, 220, 80)),
        (0.75, (255, 210, 0)),
        (1.0, (220, 30, 30)),
    )
    for index in range(len(stops) - 1):
        left, right = stops[index], stops[index + 1]
        if left[0] <= value <= right[0]:
            span = right[0] - left[0]
            ratio = 0.0 if span == 0 else (value - left[0]) / span
            return tuple(round(a + (b - a) * ratio) for a, b in zip(left[1], right[1]))
    return stops[-1][1]


_DEPTH_LEVELS = 4096
_DEPTH_PALETTE = bytes(channel for index in range(_DEPTH_LEVELS)
                       for channel in _depth_color(index / (_DEPTH_LEVELS - 1)))


def depth_layout(message):
    layout = {"width": int(message.width), "height": int(message.height),
              "encoding": message.encoding, "step": int(message.step),
              "is_bigendian": bool(message.is_bigendian), "data_size": len(message.data)}
    encoding = message.encoding.lower()
    if encoding in {"16uc1", "32fc1"}:
        layout.update(unit="m", value_scale=.001 if encoding == "16uc1" else 1)
    return layout


def depth_indices(message):
    import numpy as np
    encoding = message.encoding.lower()
    width, height, step = int(message.width), int(message.height), int(message.step)
    item_size = 2 if encoding == "16uc1" else 4
    data = memoryview(message.data)
    if width <= 0 or height <= 0 or step < width * item_size or len(data) < step * height:
        raise ValueError("Invalid or incomplete depth image")
    dtype = np.dtype((">" if message.is_bigendian else "<") + ("u2" if item_size == 2 else "f4"))
    values = np.ndarray((height, width), dtype=dtype, buffer=data, strides=(step, item_size))
    valid = np.isfinite(values) & (values > 0)
    index = np.zeros(values.shape, dtype=np.uint16)
    low, high = 0.0, 1.0
    if valid.any():
        finite = values[valid]
        raw_low, raw_high = float(finite.min()), float(finite.max())
        scale = .001 if encoding == "16uc1" else 1
        low, high = raw_low * scale, raw_high * scale
        normalized = (finite.astype(np.float32) - raw_low) * ((_DEPTH_LEVELS - 1) / max(raw_high - raw_low, 1e-6 / scale))
        index[valid] = np.clip(np.rint(normalized), 0, _DEPTH_LEVELS - 1).astype(np.uint16)
    return index, valid, low, high


def depth_image(message, raw=None) -> tuple[bytes, bytes, dict]:
    layout = depth_layout(message)
    raw = bytes(message.data) if raw is None else raw
    if message.encoding.lower() not in {"16uc1", "32fc1"}:
        return jpeg(message), raw, layout
    index, valid, low, high = depth_indices(message)
    import numpy as np
    pixels = np.frombuffer(_DEPTH_PALETTE, dtype=np.uint8).reshape(-1, 3)[index]
    pixels[~valid] = 0
    image = Image.fromarray(pixels, mode="RGB")
    output = io.BytesIO()
    image.save(output, format="JPEG", quality=80)
    return output.getvalue(), raw, {**layout, "min": low, "max": high}


def imu(message) -> dict:
    def vector(value):
        return {axis: float(getattr(value, axis)) for axis in "xyz"}

    return {
        "stamp": {"sec": int(message.header.stamp.sec), "nanosec": int(message.header.stamp.nanosec)},
        "frame_id": message.header.frame_id,
        "orientation": {axis: float(getattr(message.orientation, axis)) for axis in "xyzw"},
        "angular_velocity": vector(message.angular_velocity),
        "linear_acceleration": vector(message.linear_acceleration),
        "orientation_covariance": [float(value) for value in message.orientation_covariance],
        "angular_velocity_covariance": [float(value) for value in message.angular_velocity_covariance],
        "linear_acceleration_covariance": [float(value) for value in message.linear_acceleration_covariance],
    }


def pose(message) -> dict:
    header = getattr(message, "header", None)
    value = getattr(message, "pose", message)
    covariance = getattr(value, "covariance", ())
    if hasattr(value, "pose"):
        value = value.pose
    return {
        "stamp": ({"sec": int(header.stamp.sec), "nanosec": int(header.stamp.nanosec)}
                  if header is not None else None),
        "frame_id": getattr(header, "frame_id", ""),
        "position": {axis: float(getattr(value.position, axis)) for axis in "xyz"},
        "orientation": {axis: float(getattr(value.orientation, axis)) for axis in "xyzw"},
        "covariance": [float(item) for item in covariance],
    }


def odometry(message) -> dict:
    def vector(value, fields="xyz"):
        return {axis: getattr(value, axis) for axis in fields}

    return {
        "stamp": {"sec": message.header.stamp.sec, "nanosec": message.header.stamp.nanosec},
        "frame_id": message.header.frame_id,
        "child_frame_id": message.child_frame_id,
        "position": vector(message.pose.pose.position),
        "orientation": vector(message.pose.pose.orientation, "xyzw"),
        "linear_velocity": vector(message.twist.twist.linear),
        "angular_velocity": vector(message.twist.twist.angular),
    }


def field_snapshot(message, contract: ContractDescriptor) -> dict:
    fields = {}
    truncated = False

    def visit(path, value, depth):
        nonlocal truncated
        if len(fields) >= MAX_FIELDS:
            truncated = True
            return
        if isinstance(value, str):
            truncated |= len(value) > MAX_TEXT_LENGTH
            fields[path] = value[:MAX_TEXT_LENGTH]
        elif isinstance(value, bool):
            fields[path] = value
        elif isinstance(value, Integral):
            number = int(value)
            # Keep 64-bit ROS integers exact across the JavaScript JSON parser.
            fields[path] = number if abs(number) < 2**53 else str(number)
        elif isinstance(value, Real):
            number = float(value)
            fields[path] = number if math.isfinite(number) else None
        elif depth >= MAX_DEPTH:
            truncated = True
        elif hasattr(value, "get_fields_and_field_types"):
            for name in value.get_fields_and_field_types():
                visit(f"{path}.{name}", getattr(value, name), depth + 1)
                if len(fields) >= MAX_FIELDS:
                    truncated = True
                    break
        elif hasattr(value, "DESCRIPTOR"):
            for field in value.DESCRIPTOR.fields:
                visit(f"{path}.{field.name}", getattr(value, field.name), depth + 1)
                if len(fields) >= MAX_FIELDS:
                    truncated = True
                    break
        elif isinstance(value, (bytes, bytearray)):
            fields[path] = f"<{len(value)} bytes>"
        elif isinstance(value, Sequence) or hasattr(value, "tolist"):
            truncated |= len(value) > MAX_ARRAY_ITEMS
            preview = value[:MAX_ARRAY_ITEMS]
            if hasattr(preview, "tolist"):
                preview = preview.tolist()
            if not len(preview):
                fields[path] = []
            for index, item in enumerate(preview):
                visit(f"{path}[{index}]", item, depth + 1)
        else:
            truncated = True

    names = [field.name for field in contract.msg_fields]
    if not names:
        names = (message.get_fields_and_field_types()
                 if hasattr(message, "get_fields_and_field_types")
                 else [field.name for field in message.DESCRIPTOR.fields])
    for name in names:
        visit(name, getattr(message, name), depth=0)
        if len(fields) >= MAX_FIELDS:
            truncated = True
            break
    return {"fields": fields, "truncated": truncated}


def _jsonable(value, depth: int = 0, max_items: int = MAX_ARRAY_ITEMS):
    """Convert an RPC response into a bounded JSON value for the browser."""
    if depth > MAX_DEPTH:
        return None
    if value is None or isinstance(value, bool):
        return value
    if isinstance(value, Integral):
        number = int(value)
        return number if abs(number) < 2**53 else str(number)
    if isinstance(value, Real):
        number = float(value)
        return number if math.isfinite(number) else None
    if isinstance(value, str):
        return value[:MAX_TEXT_LENGTH]
    if isinstance(value, dict):
        return {str(key): _jsonable(item, depth + 1, max_items)
                for key, item in islice(value.items(), MAX_FIELDS)}
    if isinstance(value, (bytes, bytearray)):
        return f"<{len(value)} bytes>"
    if hasattr(value, "to_dict"):
        return _jsonable(value.to_dict(), depth + 1, max_items)
    if hasattr(value, "get_fields_and_field_types"):
        names = list(value.get_fields_and_field_types())[:MAX_FIELDS]
        return {name: _jsonable(getattr(value, name), depth + 1, max_items) for name in names}
    if hasattr(value, "DESCRIPTOR"):
        from google.protobuf.json_format import MessageToDict
        if value.ByteSize() > 1024 * 1024:
            raise CommandError(503, "RPC response exceeds the JSON preview limit")
        return _jsonable(MessageToDict(value, preserving_proto_field_name=True), depth, max_items)
    if isinstance(value, Sequence) or hasattr(value, "tolist"):
        return [_jsonable(item, depth + 1, max_items) for item in islice(value, max_items)]
    return str(value)[:MAX_TEXT_LENGTH]


class Sample(NamedTuple):
    """One received sample, with its payload and layout kept together."""

    received_at: float
    payload: object
    layout: dict | None = None
    sequence: int = 0


def project_sample(raw: Sample, kind: str, contract: ContractDescriptor) -> Sample:
    message = raw.payload
    layout = None
    if kind == "rgb":
        # Kept raw; camera_frame() encodes it when somebody asks.
        data = message
    elif kind == "depth":
        data = message
        layout = depth_layout(message)
    elif kind == "imu":
        data = imu(message)
    elif kind == "pose":
        data = pose(message)
    elif kind == "odometry":
        data = odometry(message)
    elif kind == "pointcloud":
        data = bytes(message.data)
        layout = {
            "width": int(message.width), "height": int(message.height),
            "point_step": int(message.point_step), "row_step": int(message.row_step),
            "is_bigendian": bool(message.is_bigendian),
            "is_dense": bool(message.is_dense),
            "fields": [{"name": field.name, "offset": int(field.offset),
                        "datatype": int(field.datatype), "count": int(field.count)}
                       for field in message.fields],
            "data_size": len(data),
        }
    elif kind == "scan2d":
        data, layout = laser_scan(message)
    elif kind == "occupancy_grid":
        data, layout = occupancy_grid(message)
    elif kind == "joints":
        data = joint_state(message)
    else:
        data = field_snapshot(message, contract)
    header = getattr(message, "header", None)
    if layout is not None and header is not None:
        stamp = getattr(header, "stamp", None)
        layout = {**layout, "frame_id": getattr(header, "frame_id", ""),
                  "stamp": ({"sec": int(stamp.sec), "nanosec": int(stamp.nanosec)} if stamp else None)}
    return Sample(raw.received_at, data, layout, raw.sequence)


class SampleView:
    """Rendered data and lazy image encoding for one view of a source."""

    def __init__(self, kind, decode):
        self.kind = kind
        self.decode = decode
        self.sample: Sample | None = None
        self.encoded = (None, None, None)
        self.encode_lock = Lock()
        self.error = ""

    @property
    def binary_layout(self):
        sample = self.sample
        if sample is not None and self.kind == "depth" and self.encoded[0] is sample:
            return self.encoded[2][2]
        return sample.layout if sample is not None else None

    def depth_sample(self, sample, *, preview=False):
        with self.encode_lock:
            try:
                bundle = self.encoded[2] if self.encoded[0] is sample else None
                if bundle is None:
                    bundle = (None, bytes(sample.payload.data), sample.layout)
                if preview and bundle[0] is None:
                    image, raw, layout = depth_image(sample.payload, bundle[1])
                    bundle = (image, raw, {**sample.layout, **layout})
            except (ValueError, TypeError, AttributeError, OSError) as exc:
                if self.sample is sample:
                    self.sample = None
                    self.error = "Sample could not be decoded"
                raise CommandError(503, "Depth sample could not be decoded") from exc
            if self.sample is sample:
                self.encoded = (sample, None, bundle)
            return Sample(sample.received_at, bundle, bundle[2], sample.sequence)

    def camera_frame(self, sample, quality: int = 80):
        """JPEG for the latest camera frame, or None when it cannot be decoded.

        The stream asks camera_fps times a second, a thumbnail once; encoding
        on arrival did the work for both and threw most of it away.
        """
        message = sample[1]
        with self.encode_lock:
            if self.encoded[0] is not sample or self.encoded[1] != quality:
                try:
                    encoded = self.decode(message, quality)
                    if self.sample is sample:
                        self.encoded = (sample, quality, encoded)
                    return encoded
                except (ValueError, TypeError, AttributeError):
                    if self.sample is sample:
                        self.error = "Sample could not be decoded"
                        self.sample = None
                    return None
            return self.encoded[2]


def mapped_view(raw, kind, paths, contract, quality):
    message = RenderMessage(raw.payload, paths) if paths else raw.payload
    try:
        for path in paths.values():
            try:
                message._read(path)
            except (AttributeError, KeyError) as exc:
                raise ValueError(f"Mapped source field '{path}' does not exist") from exc
        validate_render_message(message, kind)
        view = SampleView(kind, compressed_image if hasattr(message, "format") else jpeg)
        view.sample = project_sample(raw._replace(payload=message), kind,
                                     replace(contract, msg_fields=()) if paths else contract)
        if kind == "rgb" and view.camera_frame(view.sample, quality) is None:
            raise ValueError("RGB rendering requires a supported image encoding and payload")
        return view
    except (ValueError, TypeError, AttributeError, KeyError, OSError, OverflowError, Image.DecompressionBombError) as exc:
        raise CommandError(422, f"Cannot render as {kind}: {exc}") from exc
