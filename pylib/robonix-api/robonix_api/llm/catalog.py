# SPDX-License-Identifier: MulanPSL-2.0
"""Model endpoints and features; credentials are named by environment variable."""
from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from .resolve import Requirements

# Wire protocols a consumer in this repository can speak. A model entry names
# exactly one; a consumer requests the one its client implements. Keep this
# list in sync with PROTOCOLS in system/pilot/llm-catalog/src/lib.rs and the shared
# validation cases.
PROTOCOLS = (
    "openai-chat",
    "openai-responses",
    "anthropic-messages",
    "gemini-generate-content",
    "openrouter-decisions",
)
DEFAULT_PROTOCOL = "openai-chat"


@dataclass(frozen=True)
class ModelSpec:
    """One concrete model endpoint a consumer can connect to."""

    id: str
    provider: str
    base_url: str
    model: str
    # None means the endpoint needs no credential (e.g. a local vLLM/Ollama).
    api_key_env: str | None = None
    features: dict[str, bool] = field(default_factory=dict)
    context: int | None = None
    latency_p95_ms: float | None = None
    price_input_per_mtok: float = 0.0
    price_output_per_mtok: float = 0.0
    # Wire protocol; consumers select it through Requirements.protocol.
    protocol: str = DEFAULT_PROTOCOL

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "ModelSpec":
        if not isinstance(data, dict):
            raise ValueError("model must be an object")
        model_id = _required_str(data, "id")
        latency = data.get("latency_p95_ms")
        if latency is not None:
            latency = _non_negative(latency, "latency_p95_ms")
        protocol = (
            _required_str(data, "protocol") if "protocol" in data else DEFAULT_PROTOCOL
        )
        if protocol not in PROTOCOLS:
            raise ValueError(
                f"model.protocol {protocol!r} is not a supported protocol; "
                f"expected one of {', '.join(PROTOCOLS)}"
            )
        spec = cls(
            id=model_id,
            provider=_required_str(data, "provider"),
            base_url=_required_str(data, "base_url").rstrip("/"),
            model=_required_str(data, "model"),
            api_key_env=_api_key_env(data.get("api_key_env")),
            features=_features(data.get("features", {})),
            context=_optional_positive_int(data.get("context"), "context"),
            latency_p95_ms=latency,
            price_input_per_mtok=_non_negative(
                data.get("price_input_per_mtok", 0.0), "price_input_per_mtok"
            ),
            price_output_per_mtok=_non_negative(
                data.get("price_output_per_mtok", 0.0), "price_output_per_mtok"
            ),
            protocol=protocol,
        )
        if not spec.base_url:
            raise ValueError("model.base_url is required")
        return spec

    def supports(self, feature: str) -> bool:
        return bool(self.features.get(feature, False))


@dataclass(frozen=True)
class ModelCatalog:
    models: tuple[ModelSpec, ...]

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "ModelCatalog":
        if not isinstance(data, dict):
            raise ValueError("catalog must be an object")
        raw_models = data.get("models")
        if not isinstance(raw_models, list) or not raw_models:
            raise ValueError("catalog.models must be a non-empty list")
        models = tuple(ModelSpec.from_dict(item) for item in raw_models)
        ids = [model.id for model in models]
        duplicate = next((model_id for model_id in ids if ids.count(model_id) > 1), None)
        if duplicate is not None:
            raise ValueError(f"duplicate model id {duplicate!r}")
        return cls(models=models)

    @classmethod
    def load(cls, path: str | Path) -> "ModelCatalog":
        """Load a catalog from JSON or YAML, chosen by file suffix."""
        catalog_path = Path(path)
        text = catalog_path.read_text(encoding="utf-8")
        if catalog_path.suffix.lower() == ".json":
            data = json.loads(text)
        else:
            # Imported lazily so importing robonix_api.llm does not require
            # PyYAML until a YAML catalog is actually loaded.
            import yaml

            data = yaml.safe_load(text)
        return cls.from_dict(data or {})

    def model(self, model_id: str) -> ModelSpec:
        for model in self.models:
            if model.id == model_id:
                return model
        raise ValueError(f"unknown model {model_id!r}")

    def resolve(self, requirements: "Requirements") -> list[ModelSpec]:
        """Return matching models, best first."""
        # Import locally to avoid a cycle with the resolver's model types.
        from .resolve import _resolve

        return _resolve(self, requirements)


def _required_str(data: dict[str, Any], key: str) -> str:
    value = data.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"model.{key} is required")
    return value.strip()


def _api_key_env(value: Any) -> str | None:
    if value is None:
        return None
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", value):
        raise ValueError("model.api_key_env must be a valid environment variable name")
    return value


def _features(value: Any) -> dict[str, bool]:
    if not isinstance(value, dict):
        raise ValueError("model.features must be an object")
    features: dict[str, bool] = {}
    for name, enabled in value.items():
        if not isinstance(name, str):
            raise ValueError("model.features keys must be strings")
        if not isinstance(enabled, bool):
            # bool("false") is True; reject malformed values instead of
            # silently advertising a feature the model does not have.
            raise ValueError(f"model.features.{name} must be a boolean")
        features[name] = enabled
    return features


def _optional_positive_int(value: Any, key: str) -> int | None:
    if value is None:
        return None
    if type(value) is not int or not 0 < value <= 2**64 - 1:
        raise ValueError(f"model.{key} must be a positive 64-bit integer")
    return value


def _non_negative(value: Any, key: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"model.{key} must be a number")
    try:
        number = float(value)
    except OverflowError:
        raise ValueError(f"model.{key} must be finite") from None
    if not math.isfinite(number) or number < 0:
        raise ValueError(f"model.{key} must be finite and non-negative")
    return number
