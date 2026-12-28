"""Test data shared by several test files."""
from __future__ import annotations

import dataclasses
import types

FAKE_KEY = "test-key-not-real-0000"


# -- robonix_api stand-in ---------------------------------------------------
# The provider only needs Skill, Ok and Err; the real package talks to Atlas.

@dataclasses.dataclass(frozen=True)
class Ok:
    pass


@dataclasses.dataclass(frozen=True)
class Err:
    message: str


class FakeSkill:
    def __init__(self, id: str = "web_search", namespace: str = "") -> None:
        self.id = id
        self.namespace = namespace
        self.tools: dict = {}
        self.declared: list = []
        self.on_init_fn = None
        self.on_activate_fn = None
        self.mcp_endpoint = "http://127.0.0.1:1/mcp/"

    def mcp(self, contract_id: str):
        def deco(fn):
            self.tools[contract_id] = fn
            return fn
        return deco

    def on_init(self, fn):
        self.on_init_fn = fn
        return fn

    def on_activate(self, fn):
        self.on_activate_fn = fn
        return fn

    def declare_mcp(self, contract_id, endpoint, input_schema_json="{}", description=""):
        self.declared.append((contract_id, endpoint, input_schema_json, description))


def robonix_api_stub() -> types.ModuleType:
    mod = types.ModuleType("robonix_api")
    mod.Ok, mod.Err, mod.Skill = Ok, Err, FakeSkill
    return mod


def sample_results() -> dict:
    return {"results": [
        {
            "rerank_score": 2.4,
            "title": "Rain expected tomorrow",
            "url": "https://news.example.com/weather/rain",
            "snippet": "Showers move in overnight. Details at https://news.example.com/x",
            "summary": "Longer text for models.",
            "content": "",
            "site_name": "Example News",
            "site_icon": "https://news.example.com/favicon.ico",
            "date": "2026-06-01T20:00:00+00:00",
            "authority": 3,
        },
        {
            "title": "Second item www.example.org/page",
            "url": "https://www.example.org/page",
            "snippet": "Plain snippet.",
            "site_name": None,
            "date": None,
        },
    ]}
