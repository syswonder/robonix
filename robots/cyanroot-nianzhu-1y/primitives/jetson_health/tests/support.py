# SPDX-License-Identifier: Apache-2.0
"""Shared test helpers: fixture paths, tmp sysfs builders, Robonix fakes."""
from __future__ import annotations

import sys
import types
from pathlib import Path

from jetson_health.config import load_settings

FIXTURES = Path(__file__).resolve().parent / "fixtures"
ORIN_NANO_SUPER = FIXTURES / "orin_nano_super"


def settings_for(root: Path, **overrides):
    return load_settings({"sysfs_root": str(root), **overrides})[0]


def write_zone(root: Path, index: int, zone_type: str, temp: str | None) -> None:
    zone = root / "sys/class/thermal" / f"thermal_zone{index}"
    zone.mkdir(parents=True, exist_ok=True)
    (zone / "type").write_text(zone_type + "\n")
    if temp is not None:
        (zone / "temp").write_text(temp + "\n")


def write_rail(hwmon: Path, channel: int, label: str, mv: str, ma: str | None) -> None:
    hwmon.mkdir(parents=True, exist_ok=True)
    (hwmon / f"in{channel}_label").write_text(label + "\n")
    (hwmon / f"in{channel}_input").write_text(mv + "\n")
    if ma is not None:
        (hwmon / f"curr{channel}_input").write_text(ma + "\n")


class _Msg:
    """Keyword-only stand-in for a generated protobuf message."""

    def __init__(self, **fields):
        self.__dict__.update(fields)


class FakePrimitive:
    """Records what the provider module registers with robonix_api."""

    def __init__(self, id: str, namespace: str):
        self.id = id
        self.namespace = namespace
        self.handlers: dict = {}
        self.lifecycle: dict = {}

    def grpc(self, contract_id: str, *, description: str = ""):
        def decorator(fn):
            self.handlers[contract_id] = fn
            return fn

        return decorator

    def _hook(self, name):
        def decorator(fn):
            self.lifecycle[name] = fn
            return fn

        return decorator

    def __getattr__(self, name):
        if name.startswith("on_"):
            return self._hook(name)
        raise AttributeError(name)

    def run(self):
        raise AssertionError("run() must not be called in tests")


def install_fakes() -> None:
    """Put fake robonix_api and health_pb2 modules on sys.modules."""
    api = types.ModuleType("robonix_api")
    api.Primitive = FakePrimitive

    class Ok:
        pass

    class Err:
        def __init__(self, message: str):
            self.message = message

    api.Ok, api.Err = Ok, Err
    pb = types.ModuleType("health_pb2")
    for name in ("HealthState", "SensorReading", "GetHealthState_Response"):
        setattr(pb, name, type(name, (_Msg,), {}))
    sys.modules["robonix_api"] = api
    sys.modules["health_pb2"] = pb


class FakeContext:
    """gRPC context that stays active for `frames` checks."""

    def __init__(self, frames: int):
        self.left = frames

    def is_active(self) -> bool:
        self.left -= 1
        return self.left >= 0
