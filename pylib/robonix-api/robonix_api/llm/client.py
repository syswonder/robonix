# SPDX-License-Identifier: MulanPSL-2.0
"""Protocol adapters for one-shot model calls.

The catalog decides which endpoint a consumer should use; this module turns a
small, protocol-neutral request into that endpoint's wire shape and reads the
reply back as text. It covers the non-streaming calls used by Scene, the
memory services, the VLM Verifier's ``vlm`` mode and CI scripts. Pilot keeps
its own streaming client because its planner needs tool calls and deltas.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Mapping
from urllib.parse import quote

from . import metrics
from .catalog import ModelSpec
from .resolve import api_key_for

if TYPE_CHECKING:
    import httpx

# Anthropic requires this header; without it the Messages API answers 400.
ANTHROPIC_VERSION = "2023-06-01"
# Messages API requires max_tokens. A robot reply is small, but the limit also
# caps hidden reasoning, so leave room without letting one call run away.
DEFAULT_ANTHROPIC_MAX_TOKENS = 4096

# Keys Gemini's responseSchema does not accept. Passing one makes the whole
# request fail, even though the same schema is valid for OpenAI.
_GEMINI_UNSUPPORTED_SCHEMA_KEYS = frozenset(
    {"$schema", "additionalProperties", "strict", "title", "default", "examples"}
)


@dataclass(frozen=True)
class Text:
    """A text segment in a user turn, used to interleave labels with images."""

    # Text sent verbatim.
    text: str


@dataclass(frozen=True)
class Image:
    """One base64 image attached to a user turn."""

    # Base64 payload without the ``data:`` prefix.
    data: str
    # MIME type the provider uses to decode ``data``.
    media_type: str = "image/jpeg"

    @property
    def data_url(self) -> str:
        """The data URI both OpenAI-shaped protocols accept."""
        return f"data:{self.media_type};base64,{self.data}"


@dataclass(frozen=True)
class CompletionRequest:
    """A protocol-neutral one-shot request: a system prompt, a user prompt
    and optional images, with the response controls the in-tree consumers
    use."""

    # System instructions; sent as a top-level field by every protocol.
    system: str = ""
    # User text.
    prompt: str = ""
    # Images appended to the user turn, in order.
    images: tuple[Image, ...] = ()
    # Ordered text/image parts. When set, overrides ``prompt`` and ``images``;
    # callers use this when labels must stay next to the image they describe.
    parts: tuple[Text | Image, ...] = ()
    # Sampling temperature; ``None`` leaves the provider default.
    temperature: float | None = None
    # Output cap. Anthropic requires a value and substitutes its own default.
    max_output_tokens: int | None = None
    # Ask for a JSON object rather than prose.
    json_object: bool = False
    # Ask for a specific JSON shape. Wins over ``json_object``.
    json_schema: Mapping[str, Any] | None = None
    # Reasoning effort for providers that expose it; ignored elsewhere.
    reasoning_effort: str | None = None
    # Per-request timeout.
    timeout: float = 30.0


@dataclass(frozen=True)
class Completion:
    """The text and provider metadata from one model reply."""

    # Concatenated visible output; reasoning blocks are not included.
    text: str
    # Model name the provider reports, when it reports one.
    model: str | None = None
    # Decoded response body, for callers that need protocol-specific fields.
    raw: Mapping[str, Any] = field(default_factory=dict, repr=False)


class ProtocolError(RuntimeError):
    """The provider refused the request or returned an unreadable body."""

    def __init__(self, protocol: str, status: int | None, detail: str) -> None:
        self.protocol = protocol
        self.status = status
        self.detail = detail
        where = f" with HTTP {status}" if status is not None else ""
        super().__init__(f"{protocol} request failed{where}: {detail}")


@dataclass(frozen=True)
class _Wire:
    """One protocol-specific HTTP request."""

    url: str
    headers: dict[str, str]
    body: dict[str, Any]


def _headers(target: ModelSpec, api_key: str) -> dict[str, str]:
    """Auth headers for *target*; a keyless endpoint gets no auth header."""
    headers = {"Content-Type": "application/json"}
    if not api_key:
        return headers
    if target.protocol == "anthropic-messages":
        headers["x-api-key"] = api_key
        headers["anthropic-version"] = ANTHROPIC_VERSION
    elif target.protocol == "gemini-generate-content":
        headers["x-goog-api-key"] = api_key
    else:
        headers["Authorization"] = f"Bearer {api_key}"
    return headers


def _json_instruction(system: str, schema: Mapping[str, Any] | None) -> str:
    """Anthropic has no response_format; carry the shape in the prompt."""
    if schema is None:
        instruction = "Return only a JSON object."
    else:
        import json

        instruction = (
            "Return only a JSON value matching this schema, with no prose:\n"
            + json.dumps(dict(schema), ensure_ascii=False)
        )
    return f"{system}\n\n{instruction}" if system else instruction


def _gemini_schema(value: Any) -> Any:
    """Drop keys Gemini's responseSchema rejects, recursively."""
    if isinstance(value, dict):
        return {
            key: _gemini_schema(item)
            for key, item in value.items()
            if key not in _GEMINI_UNSUPPORTED_SCHEMA_KEYS
        }
    if isinstance(value, list):
        return [_gemini_schema(item) for item in value]
    return value


def _content_parts(request: CompletionRequest) -> tuple[Text | Image, ...]:
    """Ordered user content; ``parts`` wins over the prompt/image shorthand."""
    if request.parts:
        return request.parts
    parts: list[Text | Image] = []
    if request.prompt:
        parts.append(Text(request.prompt))
    parts.extend(request.images)
    return tuple(parts)


def _openai_chat_wire(target: ModelSpec, api_key: str, request: CompletionRequest) -> _Wire:
    parts = _content_parts(request)
    if any(isinstance(part, Image) for part in parts):
        content: Any = [
            (
                {"type": "text", "text": part.text}
                if isinstance(part, Text)
                else {"type": "image_url", "image_url": {"url": part.data_url}}
            )
            for part in parts
        ]
    else:
        content = "".join(part.text for part in parts if isinstance(part, Text))
    messages: list[dict[str, Any]] = []
    if request.system:
        messages.append({"role": "system", "content": request.system})
    messages.append({"role": "user", "content": content})
    body: dict[str, Any] = {"model": target.model, "messages": messages}
    if request.temperature is not None:
        body["temperature"] = request.temperature
    if request.max_output_tokens is not None:
        body["max_tokens"] = request.max_output_tokens
    if request.reasoning_effort:
        body["reasoning_effort"] = request.reasoning_effort
    if request.json_schema is not None:
        body["response_format"] = {
            "type": "json_schema",
            "json_schema": {
                "name": "response",
                "schema": dict(request.json_schema),
                "strict": False,
            },
        }
    elif request.json_object:
        body["response_format"] = {"type": "json_object"}
    return _Wire(
        f"{target.base_url}/chat/completions",
        _headers(target, api_key),
        body,
    )


def _openai_responses_wire(
    target: ModelSpec, api_key: str, request: CompletionRequest
) -> _Wire:
    content = [
        (
            {"type": "input_text", "text": part.text}
            if isinstance(part, Text)
            else {"type": "input_image", "image_url": part.data_url}
        )
        for part in _content_parts(request)
    ]
    body: dict[str, Any] = {
        "model": target.model,
        "input": [{"role": "user", "content": content}],
        # DeepSeek and OpenRouter are stateless; asking for storage that a
        # provider cannot honor is pointless and OpenRouter warns on it.
        "store": False,
    }
    if request.system:
        body["instructions"] = request.system
    if request.temperature is not None:
        body["temperature"] = request.temperature
    if request.max_output_tokens is not None:
        body["max_output_tokens"] = request.max_output_tokens
    if request.reasoning_effort:
        body["reasoning"] = {"effort": request.reasoning_effort}
    if request.json_schema is not None:
        body["text"] = {
            "format": {
                "type": "json_schema",
                "name": "response",
                "schema": dict(request.json_schema),
                "strict": False,
            }
        }
    elif request.json_object:
        body["text"] = {"format": {"type": "json_object"}}
    return _Wire(
        f"{target.base_url}/responses",
        _headers(target, api_key),
        body,
    )


def _anthropic_wire(target: ModelSpec, api_key: str, request: CompletionRequest) -> _Wire:
    content = [
        (
            {"type": "text", "text": part.text}
            if isinstance(part, Text)
            else {
                "type": "image",
                "source": {
                    "type": "base64",
                    "media_type": part.media_type,
                    "data": part.data,
                },
            }
        )
        for part in _content_parts(request)
    ]
    system = request.system
    if request.json_schema is not None or request.json_object:
        system = _json_instruction(system, request.json_schema)
    body: dict[str, Any] = {
        "model": target.model,
        "max_tokens": request.max_output_tokens or DEFAULT_ANTHROPIC_MAX_TOKENS,
        "messages": [{"role": "user", "content": content}],
    }
    if system:
        body["system"] = system
    if request.temperature is not None:
        body["temperature"] = request.temperature
    return _Wire(
        f"{target.base_url}/messages",
        _headers(target, api_key),
        body,
    )


def _gemini_wire(target: ModelSpec, api_key: str, request: CompletionRequest) -> _Wire:
    parts = [
        (
            {"text": part.text}
            if isinstance(part, Text)
            else {"inlineData": {"mimeType": part.media_type, "data": part.data}}
        )
        for part in _content_parts(request)
    ]
    body: dict[str, Any] = {"contents": [{"role": "user", "parts": parts}]}
    if request.system:
        body["systemInstruction"] = {"parts": [{"text": request.system}]}
    generation: dict[str, Any] = {}
    if request.temperature is not None:
        generation["temperature"] = request.temperature
    if request.max_output_tokens is not None:
        generation["maxOutputTokens"] = request.max_output_tokens
    if request.json_schema is not None:
        generation["responseMimeType"] = "application/json"
        generation["responseSchema"] = _gemini_schema(dict(request.json_schema))
    elif request.json_object:
        generation["responseMimeType"] = "application/json"
    if generation:
        body["generationConfig"] = generation
    model = quote(target.model, safe="")
    return _Wire(
        f"{target.base_url}/models/{model}:generateContent",
        _headers(target, api_key),
        body,
    )


def _openai_chat_read(protocol: str, body: Mapping[str, Any]) -> tuple[str, str | None]:
    try:
        text = body["choices"][0]["message"]["content"]
    except (KeyError, IndexError, TypeError):
        raise ProtocolError(protocol, None, "response has no choices[0].message.content") from None
    if not isinstance(text, str):
        raise ProtocolError(protocol, None, "response content is not text")
    return text, _string_or_none(body.get("model"))


def _openai_responses_read(
    protocol: str, body: Mapping[str, Any]
) -> tuple[str, str | None]:
    if isinstance(body.get("error"), Mapping):
        raise ProtocolError(protocol, None, _error_message(body["error"]))
    texts: list[str] = []
    for item in body.get("output", []):
        if not isinstance(item, Mapping) or item.get("type") != "message":
            continue
        for part in item.get("content", []):
            if isinstance(part, Mapping) and part.get("type") == "output_text":
                text = part.get("text")
                if isinstance(text, str):
                    texts.append(text)
    if not texts and isinstance(body.get("output_text"), str):
        texts.append(body["output_text"])
    if not texts:
        status = body.get("status") or "unknown"
        raise ProtocolError(protocol, None, f"response has no output_text (status={status})")
    return "".join(texts), _string_or_none(body.get("model"))


def _anthropic_read(protocol: str, body: Mapping[str, Any]) -> tuple[str, str | None]:
    if isinstance(body.get("error"), Mapping):
        raise ProtocolError(protocol, None, _error_message(body["error"]))
    texts = [
        block["text"]
        for block in body.get("content", [])
        if isinstance(block, Mapping)
        and block.get("type") == "text"
        and isinstance(block.get("text"), str)
    ]
    if not texts:
        raise ProtocolError(protocol, None, "response has no text content block")
    return "".join(texts), _string_or_none(body.get("model"))


def _gemini_read(protocol: str, body: Mapping[str, Any]) -> tuple[str, str | None]:
    candidates = body.get("candidates")
    if not isinstance(candidates, list) or not candidates:
        feedback = body.get("promptFeedback")
        reason = (
            feedback.get("blockReason")
            if isinstance(feedback, Mapping)
            else None
        )
        raise ProtocolError(protocol, None, f"response has no candidate (blockReason={reason})")
    candidate = candidates[0]
    texts: list[str] = []
    if isinstance(candidate, Mapping):
        content = candidate.get("content")
        parts = content.get("parts") if isinstance(content, Mapping) else None
        for part in parts or []:
            if not isinstance(part, Mapping) or part.get("thought") is True:
                continue
            text = part.get("text")
            if isinstance(text, str):
                texts.append(text)
    if not texts:
        reason = candidate.get("finishReason") if isinstance(candidate, Mapping) else None
        raise ProtocolError(protocol, None, f"response has no text part (finishReason={reason})")
    return "".join(texts), _string_or_none(body.get("modelVersion"))


def _error_message(error: Mapping[str, Any]) -> str:
    message = error.get("message")
    return message if isinstance(message, str) and message else "provider error"


def _string_or_none(value: Any) -> str | None:
    return value if isinstance(value, str) and value else None


def _http_client(timeout: float) -> "httpx.AsyncClient":
    """Create the HTTP client; tests replace this to inject a mock transport.

    ``httpx`` is imported here, not at module scope: CI scripts import the
    catalog from a bare interpreter that may not have the LLM client's
    dependencies installed.
    """
    import httpx

    return httpx.AsyncClient(timeout=timeout, follow_redirects=False)


# Protocol name -> (request builder, response reader). openrouter-decisions is
# intentionally absent: its state/questions shape is not a chat request.
_WIRE_BUILDERS = {
    "openai-chat": _openai_chat_wire,
    "openai-responses": _openai_responses_wire,
    "anthropic-messages": _anthropic_wire,
    "gemini-generate-content": _gemini_wire,
}
_READERS = {
    "openai-chat": _openai_chat_read,
    "openai-responses": _openai_responses_read,
    "anthropic-messages": _anthropic_read,
    "gemini-generate-content": _gemini_read,
}


async def complete(
    target: ModelSpec,
    request: CompletionRequest,
    *,
    consumer: str,
    operation: str,
    api_key: str | None = None,
) -> Completion:
    """Send one request to *target* and return its visible text.

    ``consumer`` and ``operation`` name the usage record written by
    :mod:`robonix_api.llm.metrics`. ``api_key`` overrides the environment
    lookup for consumers whose endpoint is explicit rather than catalog
    resolved. Raises :class:`ProtocolError` for a refused or unreadable reply;
    transport errors propagate from ``httpx``.
    """
    build = _WIRE_BUILDERS.get(target.protocol)
    read = _READERS.get(target.protocol)
    if build is None or read is None:
        raise ProtocolError(
            target.protocol,
            None,
            f"protocol {target.protocol!r} has no one-shot chat adapter",
        )
    wire = build(target, api_key_for(target) if api_key is None else api_key, request)
    with metrics.Call(consumer, operation, target.base_url, target.model) as call:
        async with _http_client(request.timeout) as client:
            response = await client.post(wire.url, headers=wire.headers, json=wire.body)
        call.finish(response)
    if response.status_code >= 400:
        raise ProtocolError(target.protocol, response.status_code, response.text[:500])
    try:
        body = response.json()
    except ValueError:
        raise ProtocolError(
            target.protocol, response.status_code, response.text[:500]
        ) from None
    if not isinstance(body, Mapping):
        raise ProtocolError(target.protocol, response.status_code, "response is not an object")
    text, model = read(target.protocol, body)
    return Completion(text=text, model=model, raw=body)
