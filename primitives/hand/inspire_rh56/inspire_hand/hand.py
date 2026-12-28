# SPDX-License-Identifier: MulanPSL-2.0
"""Inspire Robots RH56 hand: axis model, per-body limits, Modbus I/O.

The hand contract speaks normalized [0,1] values on every axis. This module
owns the mapping between those normalized values and the RH56's raw Modbus
registers, including the per-body calibration hook `axis_angle_ranges`
(raw ANGLE_SET endpoints for normalized 0 and 1, per axis).

Hardware layout (verified against the vendor manual and the local unit):
  * Modbus RTU 115200 8N1, slave id 1 (configurable).
  * Register vectors are 6 shorts in *hardware slot order*:
        slot 0 pinky, 1 ring, 2 middle, 3 index, 4 thumb bend, 5 thumb rotate
  * The hand contract's `info` axis order is the finger-level convention used
    by generic skills (thumb bend, thumb rotate/oppose, index, middle, ring,
    pinky), so `slot` maps each contract axis to its hardware register index.

Per-body limits:
  * `axis_angle_ranges` — per-axis raw ANGLE_SET endpoints for norm 0 and 1,
    handling polarity, travel restriction and left/right calibration.
  * `max_force_g` / `max_speed_raw` — raw register ceilings for the
    normalized torque/speed limit mapping (contract 1.0 -> ceiling).
  * `init_force_g` — conservative force ceiling written to FORCE_SET at init.
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
import logging
import math
import threading
import time

from .modbus import ModbusError, Rh56Modbus

log = logging.getLogger("inspire_hand")

NUM_AXES = 6
RAW_MIN = 0
RAW_MAX = 1000
STATE_MOTION_WINDOW_S = 0.10
STATE_MOTION_EPS_RAW = 0.5

# (name, finger, type, joint_index, hardware slot, default raw_at_0,
#  default raw_at_1, description)
#
# Default raw endpoints come from the RH56 manual (ANGLE_SET: 0 = fully
# flexed, 1000 = fully open; thumb rotation 0..1000 across its physical
# range). They are DEFAULTS ONLY: verify on the physical unit (in particular
# thumb rotation direction) and override `axis_angle_ranges` in the manifest
# config for each body/hand variant.
_AXIS_TABLE = (
    (
        "thumb_bend", "thumb", "bend", 1, 4, 1000, 0,
        "Thumb flexion (bend): 0 = extended, 1 = fully flexed.",
    ),
    (
        "thumb_rotate", "thumb", "oppose", 0, 5, 0, 1000,
        "Thumb opposition/rotation (oppose): 0 = neutral (thumb alongside "
        "palm), 1 = full opposition (rotated across the palm).",
    ),
    (
        "index_bend", "index", "bend", 0, 3, 1000, 0,
        "Index finger flexion (bend): 0 = extended, 1 = fully flexed.",
    ),
    (
        "middle_bend", "middle", "bend", 0, 2, 1000, 0,
        "Middle finger flexion (bend): 0 = extended, 1 = fully flexed.",
    ),
    (
        "ring_bend", "ring", "bend", 0, 1, 1000, 0,
        "Ring finger flexion (bend): 0 = extended, 1 = fully flexed.",
    ),
    (
        "pinky_bend", "pinky", "bend", 0, 0, 1000, 0,
        "Pinky finger flexion (bend): 0 = extended, 1 = fully flexed.",
    ),
)


@dataclass(frozen=True)
class AxisSpec:
    """One control axis of the hand, in contract (`info`) order."""

    name: str
    finger: str
    type: str
    joint_index: int
    description: str
    slot: int
    raw_at_0: int
    raw_at_1: int

    def norm_to_raw(self, value: float) -> int:
        """Map a normalized [0,1] target to an ANGLE_SET raw value."""
        raw = round(self.raw_at_0 + float(value) * (self.raw_at_1 - self.raw_at_0))
        return min(RAW_MAX, max(RAW_MIN, int(raw)))

    def raw_to_norm(self, raw: int) -> float:
        """Map a raw ANGLE_ACT value back to normalized [0,1] (clamped)."""
        span = self.raw_at_1 - self.raw_at_0
        value = (float(raw) - self.raw_at_0) / float(span)
        return min(1.0, max(0.0, value))


def _validate_raw_endpoint(axis: str, label: str, value: object) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(
            f"axis_angle_ranges[{axis!r}].{label}: expected integer "
            f"{RAW_MIN}..{RAW_MAX}, got {value!r}"
        )
    if not RAW_MIN <= value <= RAW_MAX:
        raise ValueError(
            f"axis_angle_ranges[{axis!r}].{label}={value} outside "
            f"[{RAW_MIN}, {RAW_MAX}]"
        )
    return value


def build_axes(
    axis_angle_ranges: Mapping[str, object] | None = None,
) -> dict[str, AxisSpec]:
    """Build the axis table, applying per-body raw endpoint overrides."""
    if axis_angle_ranges is None:
        overrides: Mapping[str, object] = {}
    elif isinstance(axis_angle_ranges, Mapping):
        overrides = axis_angle_ranges
    else:
        raise ValueError(
            "axis_angle_ranges must be a mapping of axis name -> "
            f"[raw_at_0, raw_at_1], got {type(axis_angle_ranges).__name__}"
        )

    known = {row[0] for row in _AXIS_TABLE}
    unknown = sorted(set(overrides) - known)
    if unknown:
        raise ValueError(
            f"axis_angle_ranges: unknown axis name(s) {', '.join(map(repr, unknown))} "
            f"(known: {', '.join(sorted(known))})"
        )

    endpoints: dict[str, tuple[int, int]] = {}
    for name, pair in overrides.items():
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            raise ValueError(
                f"axis_angle_ranges[{name!r}]: expected [raw_at_0, raw_at_1], "
                f"got {pair!r}"
            )
        r0 = _validate_raw_endpoint(name, "raw_at_0", pair[0])
        r1 = _validate_raw_endpoint(name, "raw_at_1", pair[1])
        if r0 == r1:
            raise ValueError(
                f"axis_angle_ranges[{name!r}]: endpoints must differ, got {r0}"
            )
        endpoints[name] = (r0, r1)

    axes: dict[str, AxisSpec] = {}
    for (
        name, finger, ftype, jidx, slot, default_r0, default_r1, description
    ) in _AXIS_TABLE:
        r0, r1 = endpoints.get(name, (default_r0, default_r1))
        axes[name] = AxisSpec(
            name=name,
            finger=finger,
            type=ftype,
            joint_index=jidx,
            description=description,
            slot=slot,
            raw_at_0=r0,
            raw_at_1=r1,
        )
    return axes


# ── config ──────────────────────────────────────────────────────────────────
def _cfg_int(cfg: Mapping[str, object], key: str, default: int, lo: int, hi: int) -> int:
    value = cfg.get(key, default)
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"config {key!r} must be an integer, got {value!r}")
    if not lo <= value <= hi:
        raise ValueError(f"config {key!r}={value} outside [{lo}, {hi}]")
    return value


def _cfg_float(
    cfg: Mapping[str, object], key: str, default: float, lo: float, hi: float
) -> float:
    value = cfg.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"config {key!r} must be a number, got {value!r}")
    value = float(value)
    if not math.isfinite(value) or not lo <= value <= hi:
        raise ValueError(f"config {key!r}={value} outside [{lo}, {hi}]")
    return value


_CONFIG_KEYS = frozenset(
    {
        "port",
        "baudrate",
        "slave_id",
        "read_timeout_s",
        "publish_rate_hz",
        "init_force_g",
        "max_force_g",
        "max_speed_raw",
        "axis_angle_ranges",
    }
)


@dataclass(frozen=True)
class InspireHandConfig:
    """Validated runtime config for one RH56 hand body (see config.spec)."""

    port: str = "/dev/ttyUSB0"
    baudrate: int = 115200
    slave_id: int = 1
    read_timeout_s: float = 0.5
    publish_rate_hz: float = 10.0
    init_force_g: int | None = 100
    max_force_g: int = 1000
    max_speed_raw: int = 1000
    axis_angle_ranges: Mapping[str, tuple[int, int]] = field(default_factory=dict)

    @classmethod
    def from_config(cls, raw: Mapping[str, object] | None) -> "InspireHandConfig":
        if raw is None:
            cfg: Mapping[str, object] = {}
        elif isinstance(raw, Mapping):
            cfg = raw
        else:
            raise ValueError(f"config must be a mapping, got {type(raw).__name__}")

        unknown = sorted(set(cfg) - _CONFIG_KEYS)
        if unknown:
            log.warning("ignoring unknown config key(s): %s", ", ".join(unknown))

        port = cfg.get("port", "/dev/ttyUSB0")
        if not isinstance(port, str) or not port.strip():
            raise ValueError(
                f"config 'port' must be a non-empty string, got {port!r}"
            )

        baudrate = _cfg_int(cfg, "baudrate", 115200, 1, 4_000_000)
        slave_id = _cfg_int(cfg, "slave_id", 1, 1, 247)
        read_timeout_s = _cfg_float(cfg, "read_timeout_s", 0.5, 0.05, 5.0)
        publish_rate_hz = _cfg_float(cfg, "publish_rate_hz", 10.0, 0.1, 100.0)
        max_force_g = _cfg_int(cfg, "max_force_g", 1000, 1, 1000)
        max_speed_raw = _cfg_int(cfg, "max_speed_raw", 1000, 1, 1000)

        init_force_raw = cfg.get("init_force_g", 100)
        if init_force_raw is None:
            init_force_g: int | None = None
        else:
            if isinstance(init_force_raw, bool) or not isinstance(init_force_raw, int):
                raise ValueError(
                    "config 'init_force_g' must be an integer or null, "
                    f"got {init_force_raw!r}"
                )
            if not 0 <= init_force_raw <= max_force_g:
                raise ValueError(
                    f"config 'init_force_g'={init_force_raw} outside "
                    f"[0, max_force_g={max_force_g}]"
                )
            init_force_g = init_force_raw

        axes = build_axes(cfg.get("axis_angle_ranges"))
        axis_angle_ranges = {
            name: (axis.raw_at_0, axis.raw_at_1) for name, axis in axes.items()
        }

        return cls(
            port=port.strip(),
            baudrate=baudrate,
            slave_id=slave_id,
            read_timeout_s=read_timeout_s,
            publish_rate_hz=publish_rate_hz,
            init_force_g=init_force_g,
            max_force_g=max_force_g,
            max_speed_raw=max_speed_raw,
            axis_angle_ranges=axis_angle_ranges,
        )


# ── state cache ─────────────────────────────────────────────────────────────
class StateCache:
    """Latest ANGLE_ACT snapshot shared by the poller and gRPC streams."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._raw: list[int] | None = None
        self._seq = 0

    def publish(self, raw: list[int]) -> None:
        with self._cond:
            self._raw = [int(v) for v in raw]
            self._seq += 1
            self._cond.notify_all()

    def latest(self, timeout: float = 1.0) -> tuple[int, list[int] | None]:
        with self._cond:
            if self._raw is None:
                self._cond.wait(timeout)
            if self._raw is None:
                return self._seq, None
            return self._seq, list(self._raw)

    def wait_next(
        self, after_seq: int, timeout: float
    ) -> tuple[int, list[int] | None]:
        with self._cond:
            if self._seq <= after_seq:
                self._cond.wait_for(
                    lambda: self._seq > after_seq, timeout=timeout
                )
            if self._raw is None:
                return self._seq, None
            return self._seq, list(self._raw)


# ── hand ────────────────────────────────────────────────────────────────────
class InspireRh56Hand:
    """One RH56 hand over Modbus RTU, with normalized contract semantics."""

    def __init__(self, bus: Rh56Modbus, config: InspireHandConfig) -> None:
        self.bus = bus
        self.config = config
        self.axes = build_axes(config.axis_angle_ranges)
        self.finger_pairs: dict[tuple[str, str], tuple[str, ...]] = {}
        pairs: dict[tuple[str, str], list[str]] = {}
        for axis in self.axes.values():
            if axis.finger:
                pairs.setdefault((axis.finger, axis.type), []).append(axis.name)
        self.finger_pairs = {key: tuple(v) for key, v in pairs.items()}

        self._lock = threading.Lock()
        # Last commanded raw ANGLE_SET target per hardware slot (seeded from
        # the current pose at init). "Unlisted axes hold their current target"
        # is implemented by overlaying requests onto this exact raw vector, so
        # axes outside a configured soft range are never nudged back to it.
        self._targets_raw: list[int] = [0] * NUM_AXES
        self._speed_raw: list[int] = [config.max_speed_raw] * NUM_AXES
        self._force_raw: list[int] = [config.max_force_g] * NUM_AXES
        self._last_error: list[int] = [0] * NUM_AXES

        self.state = StateCache()
        self._stop = threading.Event()
        self._poll_thread: threading.Thread | None = None

    # ── lifecycle ───────────────────────────────────────────────────────────
    @classmethod
    def open(cls, config: InspireHandConfig) -> "InspireRh56Hand":
        """Open the serial port, verify the hand answers, seed caches."""
        bus = Rh56Modbus(
            port=config.port,
            baudrate=config.baudrate,
            slave_id=config.slave_id,
            read_timeout_s=config.read_timeout_s,
        )
        try:
            hand = cls(bus, config)
            hand._initialise_hardware()
        except Exception:
            bus.close()
            raise
        return hand

    def _initialise_hardware(self) -> None:
        """Read current registers; apply the conservative init force ceiling.

        Read-only except for the optional FORCE_SET write (no ANGLE_SET write,
        so the hand does not move during init).
        """
        angle_act = self.bus.read_registers(Rh56Modbus.REG_ANGLE_ACT, NUM_AXES)
        force_raw = self.bus.read_registers(Rh56Modbus.REG_FORCE_SET, NUM_AXES)
        speed_raw = self.bus.read_registers(Rh56Modbus.REG_SPEED_SET, NUM_AXES)
        error = self.bus.read_registers(Rh56Modbus.REG_ERROR, NUM_AXES)
        self._last_error = list(error)
        self._speed_raw = list(speed_raw)
        self._force_raw = list(force_raw)
        if any(error):
            log.warning("hand reports non-zero ERROR registers: %s", error)

        if self.config.init_force_g is not None:
            self.bus.write_registers(
                Rh56Modbus.REG_FORCE_SET,
                [self.config.init_force_g] * NUM_AXES,
            )
            self._force_raw = [self.config.init_force_g] * NUM_AXES

        # Seed the raw target vector from the current pose (hardware pose is
        # NOT changed): the first partial command rewrites these as "hold".
        self._targets_raw = list(angle_act)
        self.state.publish(angle_act)

    def start_polling(self) -> None:
        if self._poll_thread is not None:
            return
        self._stop.clear()
        period = 1.0 / self.config.publish_rate_hz

        def _loop() -> None:
            next_t = time.monotonic()
            errors = 0
            while not self._stop.is_set():
                try:
                    raw = self.bus.read_registers(
                        Rh56Modbus.REG_ANGLE_ACT, NUM_AXES
                    )
                    self.state.publish(raw)
                    if errors:
                        log.info(
                            "state poll recovered after %d error(s)", errors
                        )
                        errors = 0
                except Exception as exc:  # noqa: BLE001 — keep streaming
                    errors += 1
                    if errors in (1, 10) or errors % 100 == 0:
                        log.warning(
                            "state poll failed (%d consecutive): %s",
                            errors,
                            exc,
                        )
                next_t += period
                delay = next_t - time.monotonic()
                if delay < 0:
                    next_t = time.monotonic()
                    delay = 0.0
                self._stop.wait(delay)

        self._poll_thread = threading.Thread(
            target=_loop, name="inspire-hand-poll", daemon=True
        )
        self._poll_thread.start()

    def stop_polling(self) -> None:
        thread = self._poll_thread
        if thread is None:
            return
        self._stop.set()
        thread.join(timeout=2.0)
        self._poll_thread = None

    def close(self) -> None:
        """Stop polling and close the serial port. Never moves the hand."""
        self.stop_polling()
        self.bus.close()

    # ── state ───────────────────────────────────────────────────────────────
    def _raw_to_norm(self, raw: list[int]) -> dict[str, float]:
        return {
            axis.name: axis.raw_to_norm(raw[axis.slot])
            for axis in self.axes.values()
        }

    def wait_next_norm(
        self, after_seq: int, timeout: float
    ) -> tuple[int, dict[str, float] | None]:
        seq, raw = self.state.wait_next(after_seq, timeout)
        if raw is None:
            return seq, None
        return seq, self._raw_to_norm(raw)

    @property
    def last_error_raw(self) -> list[int]:
        with self._lock:
            return list(self._last_error)

    def decode_error(self, raw: list[int]) -> list[str]:
        if len(raw) != NUM_AXES:
            raise ValueError(f"error reply has {len(raw)} values, expected {NUM_AXES}")
        faults = []
        for axis in self.axes.values():
            code = int(raw[axis.slot]) & 0xFFFF
            if code != 0:
                faults.append(f"{axis.name}: ERROR register {code} ({code:#06x})")
        return faults

    def read_state(self) -> tuple[dict[str, float], float, bool, list[str]]:
        """Read fresh ANGLE_ACT and ERROR samples and detect motion."""
        sampled_at = time.time()
        first = self.bus.read_registers(Rh56Modbus.REG_ANGLE_ACT, NUM_AXES)
        error = self.bus.read_registers(Rh56Modbus.REG_ERROR, NUM_AXES)
        if len(first) != NUM_AXES or len(error) != NUM_AXES:
            raise ModbusError(
                f"unexpected state reply size: positions={len(first)}, "
                f"errors={len(error)}, expected {NUM_AXES}"
            )
        with self._lock:
            self._last_error = list(error)
        time.sleep(STATE_MOTION_WINDOW_S)
        second = self.bus.read_registers(Rh56Modbus.REG_ANGLE_ACT, NUM_AXES)
        if len(second) != NUM_AXES:
            raise ModbusError(
                f"unexpected state reply size: positions={len(second)}, "
                f"expected {NUM_AXES}"
            )
        moving = any(
            abs(b - a) > STATE_MOTION_EPS_RAW for a, b in zip(first, second)
        )
        return self._raw_to_norm(first), sampled_at, moving, self.decode_error(error)

    # ── commands ────────────────────────────────────────────────────────────
    def move_joint(self, updates: Mapping[str, float]) -> None:
        """Apply normalized targets by axis name; unlisted axes hold target."""
        with self._lock:
            new_raw = list(self._targets_raw)
            for axis in self.axes.values():
                if axis.name in updates:
                    new_raw[axis.slot] = axis.norm_to_raw(updates[axis.name])
            self.bus.write_registers(Rh56Modbus.REG_ANGLE_SET, new_raw)
            self._targets_raw = new_raw

    def _apply_raw_update(
        self,
        attr: str,
        updates: Mapping[str, float],
        ceiling: int,
        register: int,
    ) -> None:
        with self._lock:
            new_raw = list(getattr(self, attr))
            for axis in self.axes.values():
                if axis.name in updates:
                    raw = round(float(updates[axis.name]) * ceiling)
                    new_raw[axis.slot] = min(ceiling, max(0, raw))
            self.bus.write_registers(register, new_raw)
            setattr(self, attr, new_raw)

    def set_speed_limits(self, updates: Mapping[str, float]) -> None:
        self._apply_raw_update(
            "_speed_raw", updates, self.config.max_speed_raw, Rh56Modbus.REG_SPEED_SET
        )

    def set_torque_limits(self, updates: Mapping[str, float]) -> None:
        self._apply_raw_update(
            "_force_raw", updates, self.config.max_force_g, Rh56Modbus.REG_FORCE_SET
        )


__all__ = [
    "AxisSpec",
    "InspireHandConfig",
    "InspireRh56Hand",
    "ModbusError",
    "NUM_AXES",
    "StateCache",
    "build_axes",
]
