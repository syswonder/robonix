# SPDX-License-Identifier: MulanPSL-2.0
import json
import tempfile
import unittest
from pathlib import Path

from robonix_api.llm import ModelCatalog

ROOT = Path(__file__).resolve().parent.parent
LLM = ROOT / "robonix_api" / "llm"
MODEL = {
    "id": "local/test", "provider": "vllm",
    "base_url": "http://127.0.0.1:8000/v1", "model": "test",
}


class ModelCatalogTests(unittest.TestCase):
    def test_shared_validation_cases(self):
        cases = json.loads((LLM / "contract" / "validation_cases.json").read_text())
        model = ModelCatalog.from_dict({"models": [cases["model"]]}).models[0]
        for key, value in cases["normalized"].items():
            self.assertEqual(getattr(model, key), value)
        for overrides in cases["invalid"]:
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                ModelCatalog.from_dict({"models": [{**cases["model"], **overrides}]})
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "models.yaml"
            for field in ("latency_p95_ms", "price_input_per_mtok", "price_output_per_mtok"):
                for value in cases["non_finite"]:
                    payload = json.dumps({"models": [{**cases["model"], field: "NON_FINITE"}]})
                    path.write_text(payload.replace('"NON_FINITE"', value), encoding="utf-8")
                    with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                        ModelCatalog.load(path)

    def test_load_example_yaml(self):
        catalog = ModelCatalog.load(LLM / "catalog.example.yaml")
        self.assertEqual(len(catalog.models), 7)
        deepseek = catalog.model("deepseek/flash")
        self.assertEqual(deepseek.base_url, "https://api.deepseek.com")
        self.assertTrue(deepseek.supports("vision"))
        self.assertFalse(deepseek.supports("json_schema"))
        responses = catalog.model("deepseek/flash-responses")
        self.assertEqual(responses.protocol, "openai-responses")
        self.assertEqual(responses.model, deepseek.model)
        self.assertTrue(responses.supports("json_schema"))
        anthropic = catalog.model("anthropic/claude-opus-5.5")
        self.assertEqual(anthropic.protocol, "anthropic-messages")
        self.assertFalse(anthropic.supports("json_object"))
        gemini = catalog.model("google/gemini-3.8-flash")
        self.assertEqual(gemini.protocol, "gemini-generate-content")
        self.assertTrue(gemini.supports("json_schema"))
        jev = catalog.model("openrouter/jev-1.14")
        self.assertEqual(jev.protocol, "openrouter-decisions")
        self.assertEqual(jev.base_url, "https://openrouter.ai/api/alpha")
        self.assertTrue(jev.supports("vision"))

    def test_rejects_unknown_protocols(self):
        with self.assertRaisesRegex(ValueError, "not a supported protocol"):
            ModelCatalog.from_dict(
                {"models": [{**MODEL, "protocol": "openai-chat-typo"}]}
            )

    def test_load_json(self):
        data = {"models": [{**MODEL, "api_key_env": "VLLM_API_KEY",
                            "features": {"vision": True}, "context": 8192}]}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "catalog.json"
            path.write_text(json.dumps(data), encoding="utf-8")
            catalog = ModelCatalog.load(path)
        self.assertEqual(catalog.models[0].id, "local/test")
        self.assertEqual(catalog.models[0].protocol, "openai-chat")

    def test_api_key_env_is_optional(self):
        catalog = ModelCatalog.from_dict({"models": [{**MODEL, "id": "local/keyless", "model": "local"}]})
        self.assertIsNone(catalog.models[0].api_key_env)

    def test_rejects_invalid_api_key_env(self):
        for name in ("", " KEY ", "1KEY", "KEY,OTHER", "KEY=value", "KEY[0]",
                     "BASH_VERSINFO[$(printf${IFS}UNSAFE>&2)0]"):
            with self.subTest(name=name), self.assertRaises(ValueError):
                ModelCatalog.from_dict({"models": [{**MODEL, "api_key_env": name}]})

    def test_rejects_duplicate_ids(self):
        model = {**MODEL, "id": "same", "model": "same", "api_key_env": "VLLM_API_KEY"}
        with self.assertRaises(ValueError):
            ModelCatalog.from_dict({"models": [model, model]})

    def test_rejects_missing_field(self):
        with self.assertRaises(ValueError):
            ModelCatalog.from_dict(
                {"models": [{"id": "x", "provider": "vllm", "base_url": "http://x"}]}
            )

    def test_rejects_non_boolean_features(self):
        with self.assertRaises(ValueError):
            ModelCatalog.from_dict({"models": [{**MODEL, "features": {"vision": "false"}}]})

    def test_unknown_model_is_an_error(self):
        catalog = ModelCatalog.load(LLM / "catalog.example.yaml")
        with self.assertRaises(ValueError):
            catalog.model("absent")
