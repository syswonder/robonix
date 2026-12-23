# SPDX-License-Identifier: MulanPSL-2.0
"""Feature matching and deployment environment lookup."""
from __future__ import annotations

import os
from dataclasses import dataclass, replace
from functools import lru_cache

from .catalog import DEFAULT_PROTOCOL, PROTOCOLS, ModelCatalog, ModelSpec

# Protocols that accept a chat-shaped request, in preference order. A model
# exposed through several protocols is represented by the earliest one, so a
# provider that publishes the same model as Chat and Responses uses Responses.
# The order is also the final tie-break when two entries rank equally.
CHAT_PROTOCOLS = (
    "openai-responses",
    "openai-chat",
    "anthropic-messages",
    "gemini-generate-content",
)


@dataclass(frozen=True)
class Requirements:
    """Features, wire protocol and request size the caller requires."""

    features: tuple[str, ...] = ()
    input_tokens: int = 0
    max_output_tokens: int = 0
    protocol: str = DEFAULT_PROTOCOL

    @classmethod
    def default(cls) -> "Requirements":
        """Return the same defaults as Rust's `Requirements::default()`."""
        return cls()


def explicit_env_set(*names: str) -> bool:
    """Whether any of *names* is set to a non-blank value.

    Callers pass the variables that anchor explicit configuration, normally
    the endpoint. A blank value (as a launcher may forward) does not count.
    """
    return any((os.environ.get(name) or "").strip() for name in names)


def _resolve(catalog: ModelCatalog, requirements: Requirements) -> list[ModelSpec]:
    wanted_tokens = requirements.input_tokens + requirements.max_output_tokens
    matches = [
        model
        for model in catalog.models
        if all(model.supports(feature) for feature in requirements.features)
        and model.protocol == requirements.protocol
        and (model.context is None or wanted_tokens <= model.context)
    ]
    return sorted(matches, key=_preference)


def _preference(model: ModelSpec) -> tuple[float, float, str]:
    latency = model.latency_p95_ms
    return (
        float("inf") if latency is None else latency,
        model.price_input_per_mtok + model.price_output_per_mtok,
        model.id,
    )


def catalog_from_env() -> ModelCatalog | None:
    """Load the catalog named by ``ROBONIX_LLM_CATALOG``, or ``None``."""
    path = os.environ.get("ROBONIX_LLM_CATALOG", "").strip()
    if not path:
        return None
    return _catalog_for(path)


def resolve_from_env(
    requirements: Requirements,
    *,
    env: str = "ROBONIX_LLM_CATALOG",
) -> ModelSpec | None:
    """Resolve one target from the deployment catalog, or None when disabled.

    Consumers call this while building their configuration.  When ``env`` is
    unset they keep the legacy ``VLM_*``/manifest settings.  A target with no
    ``api_key_env`` needs no credential and stays eligible.  A target whose
    ``api_key_env`` is set but missing from the environment is skipped; if no
    target is usable, the error names the variables to set.

    The catalog is read once per process; restart the consumer to pick up an
    edited catalog.
    """
    path = os.environ.get(env, "").strip()
    if not path:
        return None
    catalog = _catalog_for(path)
    targets = catalog.resolve(requirements)
    if not targets:
        raise RuntimeError(
            f"no model in {path} satisfies {sorted(requirements.features)} "
            f"with protocol {requirements.protocol!r}"
        )
    for target in targets:
        if target.api_key_env is None or api_key_for(target):
            return target
    missing = sorted({target.api_key_env for target in targets if target.api_key_env})
    raise RuntimeError(
        f"no usable model in {path} for {sorted(requirements.features)} "
        f"with protocol {requirements.protocol!r}; "
        f"set one of {', '.join(missing)}"
    )


def _rank_candidates(candidates: list[tuple[int, ModelSpec]]) -> list[ModelSpec]:
    """Keep one target per provider/model/endpoint and rank the groups.

    ``candidates`` pairs each target with its protocol's preference index;
    the lowest index wins within a group. Groups are ranked by latency,
    combined token price, then id, like `resolve`. The base URL is part of the
    key so the same model in two regions stays two ranked alternatives.
    """
    best: dict[tuple[str, str, str], tuple[int, ModelSpec]] = {}
    for index, target in candidates:
        key = (target.provider, target.model, target.base_url)
        current = best.get(key)
        if current is None or index < current[0]:
            best[key] = (index, target)
    return sorted((target for _, target in best.values()), key=_preference)


def resolve_across(
    catalog: ModelCatalog,
    requirements: Requirements,
    protocols: tuple[str, ...] = CHAT_PROTOCOLS,
) -> list[ModelSpec]:
    """Return one target per provider/model/endpoint, best first.

    A model exposed through both Chat and Responses at the same endpoint is
    represented by the protocol that appears earlier in ``protocols``, then
    the remaining models are ordered by latency, combined token price and id.
    Credentials are not considered here; use `resolve_first_usable` when the
    environment decides whether a target is usable.
    """
    candidates = [
        (index, target)
        for index, protocol in enumerate(protocols)
        for target in catalog.resolve(replace(requirements, protocol=protocol))
    ]
    return _rank_candidates(candidates)


def resolve_first_usable(
    requirements: Requirements,
    protocols: tuple[str, ...] = CHAT_PROTOCOLS,
) -> ModelSpec | None:
    """Resolve one usable target across *protocols*.

    A consumer that can speak several chat protocols calls this instead of
    ``resolve_from_env``. Credentials are filtered before grouping, so a
    same-model Chat entry still backs up a Responses entry whose key is
    missing. Within a provider/model/endpoint group the earliest protocol in
    ``protocols`` wins (Responses before Chat); groups are ranked by latency,
    combined token price and id. ``None`` means the catalog is unset. A
    catalog load error propagates immediately.
    """
    catalog = catalog_from_env()
    if catalog is None:
        return None
    candidates: list[tuple[int, ModelSpec]] = []
    missing: set[str] = set()
    matched = 0
    for index, protocol in enumerate(protocols):
        for target in catalog.resolve(replace(requirements, protocol=protocol)):
            matched += 1
            if target.api_key_env is None or api_key_for(target):
                candidates.append((index, target))
            elif target.api_key_env:
                missing.add(target.api_key_env)
    targets = _rank_candidates(candidates)
    if targets:
        return targets[0]
    if matched:
        raise RuntimeError(
            f"no usable model for {sorted(requirements.features)} across "
            f"{', '.join(protocols)}; set one of {', '.join(sorted(missing))}"
        )
    raise RuntimeError(
        f"no model satisfies {sorted(requirements.features)} for protocols "
        f"{', '.join(protocols)}"
    )


def api_key_for(target: ModelSpec) -> str:
    """The key the consumer must send, or an empty string when unset/keyless."""
    if target.api_key_env is None:
        return ""
    return os.environ.get(target.api_key_env, "")


@lru_cache(maxsize=8)
def _catalog_for(path: str) -> ModelCatalog:
    return ModelCatalog.load(path)
