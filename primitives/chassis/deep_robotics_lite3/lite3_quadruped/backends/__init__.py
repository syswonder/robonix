"""Lite3 backend factory."""

from __future__ import annotations

from ..config import RuntimeConfig
from .base import Backend
from .hardware import HardwareBackend
from .simulation import SimulationBackend


def create_backend(config: RuntimeConfig) -> Backend:
    if config.backend == "hardware":
        return HardwareBackend(config)
    if config.backend == "simulation":
        return SimulationBackend(config)
    raise AssertionError(f"unhandled backend: {config.backend}")


__all__ = ["Backend", "create_backend"]
