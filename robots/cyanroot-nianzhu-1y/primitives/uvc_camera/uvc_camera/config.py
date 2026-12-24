"""Configuration for the UVC camera primitive.

Every key, its default and its accepted range live in ``RULES`` below; the
rest of the package only reads the parsed ``CameraConfig``. Changing a
default or a bound is a one-line edit to the table.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, fields

log = logging.getLogger(__name__)

BACKENDS = ("v4l2", "fake")

# key: (default, type, minimum or None, help)
RULES: dict[str, tuple[object, type, float | None, str]] = {
    "device": ("/dev/video0", str, None,
               "V4L2 device; prefer /dev/v4l/by-id/... (stable across replugs)"),
    "backend": ("v4l2", str, None, "v4l2 = real camera, fake = test pattern"),
    "width": (640, int, 16, "requested frame width in pixels"),
    "height": (480, int, 16, "requested frame height in pixels"),
    "fps": (15, int, 1, "requested frames per second"),
    "frame_id": ("camera_optical_frame", str, None, "header.frame_id of every image"),
    "topic": ("/uvc_camera/color/image_raw", str, None, "ROS 2 topic for camera/rgb"),
    "idle_close_s": (5.0, float, 0.0,
                     "close the device after this long with no subscriber or snapshot"),
    "reopen_interval_s": (2.0, float, 0.1,
                          "minimum gap between open attempts while streaming"),
    "warmup_frames": (3, int, 0, "frames dropped right after open (auto-exposure settle)"),
}


class ConfigError(ValueError):
    """Raised for a config value of the wrong type or out of range."""


@dataclass(frozen=True)
class CameraConfig:
    device: str
    backend: str
    width: int
    height: int
    fps: int
    frame_id: str
    topic: str
    idle_close_s: float
    reopen_interval_s: float
    warmup_frames: int


def _coerce(key: str, value: object, typ: type) -> object:
    if typ is str:
        if not isinstance(value, str) or not value.strip():
            raise ConfigError(f"{key} must be a non-empty string, got {value!r}")
        return value.strip()
    # bool is an int subclass; a YAML `true` here is a typo, not a number.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{key} must be a number, got {value!r}")
    if typ is int and float(value) != int(value):
        raise ConfigError(f"{key} must be a whole number, got {value!r}")
    return typ(value)


def load_config(raw: dict | None) -> CameraConfig:
    """Parse the Driver(CMD_INIT) config dict; missing keys take defaults."""
    raw = dict(raw or {})
    unknown = sorted(set(raw) - set(RULES))
    if unknown:
        log.warning("ignoring unknown config keys: %s", ", ".join(unknown))
    values: dict[str, object] = {}
    for key, (default, typ, minimum, _help) in RULES.items():
        value = _coerce(key, raw.get(key, default), typ)
        if minimum is not None and value < minimum:  # type: ignore[operator]
            raise ConfigError(f"{key} must be >= {minimum}, got {value!r}")
        values[key] = value
    if values["backend"] not in BACKENDS:
        raise ConfigError(f"backend must be one of {BACKENDS}, got {values['backend']!r}")
    assert set(values) == {f.name for f in fields(CameraConfig)}
    return CameraConfig(**values)  # type: ignore[arg-type]
