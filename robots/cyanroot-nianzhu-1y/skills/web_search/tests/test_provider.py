"""Provider wiring: the switch decides declaration, async calls run side by side."""
from __future__ import annotations

import asyncio
import dataclasses
import json
import time

import pytest

from support import Err, FakeSkill, Ok
from support import FAKE_KEY, sample_results
from web_search_skill import provider
from web_search_skill.core import FAIL_TEXT
from web_search_skill.text import GUARD_LINE


@dataclasses.dataclass
class Req:
    query: str = ""

    @classmethod
    def json_schema(cls) -> dict:
        return {"type": "object", "properties": {"query": {"type": "string"}}, "required": ["query"]}


@dataclasses.dataclass
class Resp:
    success: bool = False
    text: str = ""


def wired(env=None) -> FakeSkill:
    skill = FakeSkill()
    provider.attach(skill, Req, Resp, env=env if env is not None else {})
    return skill


def call(skill: FakeSkill, query: str) -> Resp:
    return asyncio.run(skill.tools[provider.CONTRACT](Req(query)))


def test_tool_is_bound_to_the_contract_with_typed_annotations():
    skill = wired()
    fn = skill.tools[provider.CONTRACT]
    assert asyncio.iscoroutinefunction(fn)
    assert fn.__annotations__ == {"req": Req, "return": Resp}
    assert fn.__doc__ == provider.DESCRIPTION
    assert provider.CONTRACT.rsplit("/", 1)[-1] == "search"


def test_disabled_by_default_declares_nothing_and_still_inits():
    skill = wired()
    assert skill.on_init_fn({}) == Ok()
    assert skill.on_activate_fn() == Ok()
    assert skill.declared == []
    assert call(skill, "q") == Resp(success=False, text=FAIL_TEXT)


def test_disabled_explicitly_declares_nothing():
    skill = wired()
    assert skill.on_init_fn({"enabled": False, "backend": "fake"}) == Ok()
    assert skill.declared == []


def test_enabled_declares_once_with_schema_and_description():
    skill = wired()
    assert skill.on_init_fn({"enabled": True, "backend": "fake"}) == Ok()
    assert len(skill.declared) == 1
    contract, endpoint, schema, description = skill.declared[0]
    assert contract == provider.CONTRACT
    assert endpoint == skill.mcp_endpoint
    assert json.loads(schema) == Req.json_schema()
    assert description == provider.DESCRIPTION
    reply = call(skill, "weather")
    assert reply.success is True and reply.text.startswith(GUARD_LINE)


def test_enabled_without_key_declares_and_fails_with_one_sentence():
    skill = wired(env={})
    assert skill.on_init_fn({"enabled": True}) == Ok()
    assert len(skill.declared) == 1
    assert call(skill, "q") == Resp(success=False, text=FAIL_TEXT)


@pytest.mark.parametrize("cfg", [
    {"enabled": "yes"},
    {"unknown_key": 1},
    {"daily_cap": 0},
    {"timeout_s": 120},
    {"timezone": "Mars/Base"},
    {"backend": "other"},
    {"endpoint": "http://api.example.com/search"},
])
def test_bad_config_is_an_init_error_and_declares_nothing(cfg):
    skill = wired()
    result = skill.on_init_fn(cfg)
    assert isinstance(result, Err)
    assert skill.declared == []


def test_two_calls_do_not_queue_behind_each_other(server):
    server.reply_json(sample_results())
    server.delay_s = 0.6
    skill = wired(env={"DEEPSEEK_API_KEY": FAKE_KEY})
    assert skill.on_init_fn({"enabled": True, "endpoint": server.url}) == Ok()
    tool = skill.tools[provider.CONTRACT]

    async def both():
        return await asyncio.gather(tool(Req("a")), tool(Req("b")))

    started = time.monotonic()
    replies = asyncio.run(both())
    elapsed = time.monotonic() - started
    assert [r.success for r in replies] == [True, True]
    assert len(server.hits) == 2
    assert elapsed < 1.1  # one at a time would take at least 1.2 s


def test_event_loop_stays_free_during_a_search(server):
    server.reply_json(sample_results())
    server.delay_s = 0.5
    skill = wired(env={"DEEPSEEK_API_KEY": FAKE_KEY})
    skill.on_init_fn({"enabled": True, "endpoint": server.url})
    ticks = []

    async def ticker():
        for _ in range(4):
            ticks.append(time.monotonic())
            await asyncio.sleep(0.05)

    async def run():
        await asyncio.gather(skill.tools[provider.CONTRACT](Req("a")), ticker())

    asyncio.run(run())
    assert len(ticks) == 4
    assert ticks[-1] - ticks[0] < 0.4


def test_description_tells_the_model_when_and_how():
    d = provider.DESCRIPTION.lower()
    for phrase in ("news", "recent events", "weather", "check a claim",
                   "answer well from memory", "medication", "health",
                   "only keywords", "names of people",
                   "do not call it again", "do not make up an answer"):
        assert phrase in d, phrase
    assert d.isascii()


def test_main_refuses_to_start_when_the_declare_hook_is_missing(monkeypatch):
    # The stub Skill has no _declare_mcp_handlers, like a robonix-api that
    # renamed it: starting would declare the tool even while disabled.
    import sys
    import types
    generated = types.ModuleType("web_search_mcp")
    generated.Search_Request, generated.Search_Response = Req, Resp
    monkeypatch.setitem(sys.modules, "web_search_mcp", generated)
    with pytest.raises(SystemExit, match="refusing to start"):
        provider.main()
