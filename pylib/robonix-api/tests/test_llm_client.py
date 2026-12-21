# SPDX-License-Identifier: MulanPSL-2.0
"""Wire-shape tests for the protocol-neutral one-shot client."""
import asyncio
import json
import os
import unittest
from unittest.mock import patch

import httpx

from robonix_api.llm import (
    CompletionRequest,
    Image,
    ModelSpec,
    ProtocolError,
    complete,
)

CHAT = "openai-chat"
RESPONSES = "openai-responses"
ANTHROPIC = "anthropic-messages"
GEMINI = "gemini-generate-content"


def _target(protocol, base_url, *, model="model", key_env="TEST_KEY"):
    return ModelSpec(
        id="test/model",
        provider="test",
        base_url=base_url,
        model=model,
        api_key_env=key_env,
        protocol=protocol,
    )


def _run(target, request, reply, *, key="secret"):
    """Call ``complete`` against a mock transport and return (result, sent request)."""
    sent = {}

    def handler(request):
        sent["url"] = str(request.url)
        sent["headers"] = dict(request.headers)
        sent["body"] = json.loads(request.content)
        return httpx.Response(200, json=reply)

    def client_factory(_timeout):
        return httpx.AsyncClient(transport=httpx.MockTransport(handler))

    with patch.dict(os.environ, {target.api_key_env: key} if target.api_key_env else {}, clear=False), patch(
        "robonix_api.llm.client._http_client", client_factory
    ):
        result = asyncio.run(
            complete(
                target,
                request,
                consumer="test",
                operation="unit",
            )
        )
    return result, sent


class OpenAIChatTests(unittest.TestCase):
    def test_request_uses_chat_completions_shape(self):
        target = _target(CHAT, "https://chat.example/v1")
        request = CompletionRequest(
            system="be brief",
            prompt="hello",
            images=(Image("aGVsbG8=", "image/png"),),
            temperature=0,
            max_output_tokens=64,
            json_object=True,
            reasoning_effort="low",
        )
        result, sent = _run(
            target,
            request,
            {"model": "m", "choices": [{"message": {"content": '{"ok":true}'}}]},
        )
        self.assertEqual(sent["url"], "https://chat.example/v1/chat/completions")
        self.assertEqual(sent["headers"]["authorization"], "Bearer secret")
        body = sent["body"]
        self.assertEqual(body["messages"][0], {"role": "system", "content": "be brief"})
        user = body["messages"][1]["content"]
        self.assertEqual(user[0], {"type": "text", "text": "hello"})
        self.assertEqual(user[1]["image_url"]["url"], "data:image/png;base64,aGVsbG8=")
        self.assertEqual(body["max_tokens"], 64)
        self.assertEqual(body["response_format"], {"type": "json_object"})
        self.assertEqual(body["reasoning_effort"], "low")
        self.assertEqual(result.text, '{"ok":true}')
        self.assertEqual(result.model, "m")

    def test_json_schema_is_wrapped(self):
        target = _target(CHAT, "https://chat.example/v1")
        _, sent = _run(
            target,
            CompletionRequest(prompt="x", json_schema={"type": "object"}),
            {"choices": [{"message": {"content": "{}"}}]},
        )
        self.assertEqual(
            sent["body"]["response_format"]["json_schema"],
            {"name": "response", "schema": {"type": "object"}, "strict": False},
        )


class OpenAIResponsesTests(unittest.TestCase):
    def test_request_uses_responses_shape(self):
        target = _target(RESPONSES, "https://api.deepseek.com")
        request = CompletionRequest(
            system="be brief",
            prompt="hello",
            images=(Image("aGVsbG8=", "image/png"),),
            max_output_tokens=128,
            json_object=True,
            reasoning_effort="high",
        )
        result, sent = _run(
            target,
            request,
            {
                "model": "deepseek-flash",
                "status": "completed",
                "output": [
                    {
                        "type": "message",
                        "content": [{"type": "output_text", "text": '{"ok":true}'}],
                    }
                ],
            },
        )
        self.assertEqual(sent["url"], "https://api.deepseek.com/responses")
        body = sent["body"]
        self.assertEqual(body["instructions"], "be brief")
        self.assertFalse(body["store"])
        user = body["input"][0]
        self.assertEqual(user["role"], "user")
        self.assertEqual(user["content"][0], {"type": "input_text", "text": "hello"})
        self.assertEqual(
            user["content"][1],
            {"type": "input_image", "image_url": "data:image/png;base64,aGVsbG8="},
        )
        self.assertEqual(body["max_output_tokens"], 128)
        self.assertEqual(body["text"], {"format": {"type": "json_object"}})
        self.assertEqual(body["reasoning"], {"effort": "high"})
        self.assertEqual(result.text, '{"ok":true}')
        self.assertEqual(result.model, "deepseek-flash")

    def test_failed_response_is_an_error(self):
        target = _target(RESPONSES, "https://api.deepseek.com")
        with self.assertRaises(ProtocolError):
            _run(
                target,
                CompletionRequest(prompt="x"),
                {"status": "failed", "error": {"message": "boom"}, "output": []},
            )


class AnthropicTests(unittest.TestCase):
    def test_request_uses_messages_shape(self):
        target = _target(ANTHROPIC, "https://api.anthropic.com/v1")
        request = CompletionRequest(
            system="be brief",
            prompt="hello",
            images=(Image("aGVsbG8=", "image/png"),),
            temperature=0,
            json_object=True,
        )
        result, sent = _run(
            target,
            request,
            {
                "model": "claude-opus-5.5",
                "content": [
                    {"type": "thinking", "thinking": "hidden"},
                    {"type": "text", "text": '{"ok":true}'},
                ],
            },
        )
        self.assertEqual(sent["url"], "https://api.anthropic.com/v1/messages")
        self.assertEqual(sent["headers"]["x-api-key"], "secret")
        self.assertEqual(sent["headers"]["anthropic-version"], "2023-06-01")
        body = sent["body"]
        self.assertEqual(body["max_tokens"], 4096)
        self.assertIn("Return only a JSON object", body["system"])
        user = body["messages"][0]["content"]
        self.assertEqual(user[0], {"type": "text", "text": "hello"})
        self.assertEqual(
            user[1],
            {
                "type": "image",
                "source": {
                    "type": "base64",
                    "media_type": "image/png",
                    "data": "aGVsbG8=",
                },
            },
        )
        self.assertEqual(result.text, '{"ok":true}')
        self.assertEqual(result.model, "claude-opus-5.5")


class GeminiTests(unittest.TestCase):
    def test_request_uses_generate_content_shape(self):
        target = _target(
            GEMINI, "https://generativelanguage.googleapis.com/v1beta", model="gemini-3.8-flash"
        )
        request = CompletionRequest(
            system="be brief",
            prompt="hello",
            images=(Image("aGVsbG8=", "image/png"),),
            max_output_tokens=64,
            json_schema={
                "type": "object",
                "$schema": "https://json-schema.org/draft/2020-12/schema",
                "additionalProperties": False,
                "properties": {"ok": {"type": "boolean"}},
            },
        )
        result, sent = _run(
            target,
            request,
            {
                "modelVersion": "gemini-3.8-flash",
                "candidates": [
                    {
                        "content": {
                            "parts": [
                                {"thought": True, "text": "hidden"},
                                {"text": '{"ok":true}'},
                            ]
                        },
                        "finishReason": "STOP",
                    }
                ],
            },
        )
        self.assertEqual(
            sent["url"],
            "https://generativelanguage.googleapis.com/v1beta/models/gemini-3.8-flash:generateContent",
        )
        self.assertEqual(sent["headers"]["x-goog-api-key"], "secret")
        body = sent["body"]
        self.assertEqual(body["systemInstruction"], {"parts": [{"text": "be brief"}]})
        parts = body["contents"][0]["parts"]
        self.assertEqual(parts[0], {"text": "hello"})
        self.assertEqual(parts[1], {"inlineData": {"mimeType": "image/png", "data": "aGVsbG8="}})
        generation = body["generationConfig"]
        self.assertEqual(generation["maxOutputTokens"], 64)
        self.assertEqual(generation["responseMimeType"], "application/json")
        self.assertNotIn("$schema", generation["responseSchema"])
        self.assertNotIn("additionalProperties", generation["responseSchema"])
        self.assertEqual(result.text, '{"ok":true}')
        self.assertEqual(result.model, "gemini-3.8-flash")


class ErrorTests(unittest.TestCase):
    def test_http_error_carries_status_and_body(self):
        target = _target(CHAT, "https://chat.example/v1")

        def handler(_request):
            return httpx.Response(401, text="bad key")

        def client_factory(_timeout):
            return httpx.AsyncClient(transport=httpx.MockTransport(handler))

        with patch.dict(os.environ, {"TEST_KEY": "secret"}, clear=False), patch(
            "robonix_api.llm.client._http_client", client_factory
        ):
            with self.assertRaises(ProtocolError) as ctx:
                asyncio.run(
                    complete(
                        target,
                        CompletionRequest(prompt="x"),
                        consumer="test",
                        operation="unit",
                    )
                )
        self.assertEqual(ctx.exception.status, 401)
        self.assertIn("bad key", str(ctx.exception))

    def test_decisions_has_no_chat_adapter(self):
        target = _target("openrouter-decisions", "https://openrouter.ai/api/alpha")
        with self.assertRaises(ProtocolError) as ctx:
            asyncio.run(
                complete(
                    target,
                    CompletionRequest(prompt="x"),
                    consumer="test",
                    operation="unit",
                )
            )
        self.assertIn("no one-shot chat adapter", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
