# SPDX-License-Identifier: MulanPSL-2.0
"""Async model client for relation and caption inference.

The endpoint comes from the deployment catalog when one is configured, else
from the historical VLM_* variables. The catalog entry also selects the wire
protocol; explicit VLM_* configuration uses openai-chat."""
from __future__ import annotations

import json
import logging
import os
import re
from typing import Any

from robonix_api.llm import (
    CompletionRequest,
    Image,
    ModelSpec,
    Requirements,
    api_key_for,
    complete,
    explicit_env_set,
    resolve_first_usable,
)

log = logging.getLogger(__name__)


class SceneGraphLLMClient:
    """Chat-completions wrapper that never raises: failures return {}."""

    def __init__(
        self,
        *,
        base_url: str | None = None,
        api_key: str | None = None,
        model: str | None = None,
        timeout: float = 30.0,
        reasoning_effort: str | None = None,
    ) -> None:
        target = None
        # Constructor arguments are explicit, as is a deployment VLM_BASE_URL.
        # Environment keys alone may be ones the catalog launcher forwarded.
        explicit = any(
            (value or "").strip() for value in (base_url, api_key, model)
        ) or explicit_env_set("VLM_BASE_URL")
        if not explicit:
            # The graph client also serves the image-relation and caption
            # paths, so vision is the hard requirement.
            target = resolve_first_usable(Requirements(features=("vision",)))
        self.requires_key = True
        if target is not None:
            self.base_url = target.base_url
            self.api_key = api_key_for(target)
            self.model = target.model
            self.requires_key = target.api_key_env is not None
            self._target = target
            log.info(
                "[scene-graph-llm] catalog target %s model=%s protocol=%s",
                target.id,
                target.model,
                target.protocol,
            )
        else:
            self.base_url = (
                base_url
                or os.environ.get("VLM_BASE_URL")
                or os.environ.get("OPENAI_BASE_URL")
                or ""
            ).strip().rstrip("/")
            self.api_key = (
                api_key
                or os.environ.get("VLM_API_KEY")
                or os.environ.get("OPENAI_API_KEY")
                or ""
            ).strip()
            self.model = (
                model
                or os.environ.get("VLM_MODEL")
                or os.environ.get("OPENAI_MODEL")
                or "gpt-4o-mini"
            ).strip()
            # Explicit VLM_* configuration keeps the historical chat dialect;
            # non-chat protocols are selected through the deployment catalog.
            self._target = ModelSpec(
                id="explicit",
                provider="",
                base_url=self.base_url,
                model=self.model,
            )
        self.timeout = timeout
        # Sent only when set: providers without reasoning reject the field.
        if reasoning_effort is not None:
            self.reasoning_effort = reasoning_effort.strip()
        else:
            self.reasoning_effort = os.environ.get("VLM_REASONING_EFFORT", "").strip()

        if self.requires_key and not self.api_key:
            log.warning(
                "[scene-graph-llm] VLM_API_KEY not set; "
                "relation inference will return 'unknown'"
            )

    @property
    def available(self) -> bool:
        return bool(self.base_url) and (
            bool(self.api_key) or not self.requires_key
        )

    async def chat_json(
        self,
        system_prompt: str,
        user_message: str,
        *,
        timeout: float | None = None,
        images: list[str] | None = None,
        operation: str,
    ) -> dict[str, Any]:
        """One request expecting a JSON object reply; {} on any failure.

        `images` are base64 JPEGs sent as multimodal parts of the user turn.
        `operation` names the request in the LLM metrics record."""
        if not self.available:
            return {}

        request = CompletionRequest(
            system=system_prompt,
            prompt=user_message,
            images=tuple(Image(img, "image/jpeg") for img in images or ()),
            temperature=0.0,
            reasoning_effort=self.reasoning_effort or None,
            timeout=timeout or self.timeout,
        )
        try:
            completion = await complete(
                self._target,
                request,
                consumer="scene",
                operation=operation,
                api_key=self.api_key,
            )
            text = completion.text
        except Exception as e:  # noqa: BLE001
            # The type matters: a read timeout's str() is empty.
            log.warning(
                "[scene-graph-llm] request failed: %s: %s",
                type(e).__name__,
                e,
            )
            return {}

        # Strip markdown fences if the model added them.
        text = re.sub(
            r"^```(?:json)?\s*|\s*```$", "", text.strip(), flags=re.MULTILINE
        )
        try:
            obj = json.loads(text)
        except json.JSONDecodeError:
            log.debug("[scene-graph-llm] non-JSON response: %s", text[:200])
            return {}

        return obj if isinstance(obj, dict) else {}
