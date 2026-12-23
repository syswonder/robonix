"""Search flow: overall deadline (DNS included), daily cap, one failure sentence, log line."""
from __future__ import annotations

import datetime as dt
import logging
import socket
import threading
import time

import pytest

from support import FAKE_KEY, sample_results
from web_search_skill.backend import DeepSeekBackend, make_backend
from web_search_skill.config import Config
from web_search_skill.core import FAIL_TEXT, DailyCap, WebSearch, call_with_deadline
from web_search_skill.text import GUARD_LINE


def service(url: str, now=time.time, **overrides) -> WebSearch:
    cfg = Config({"enabled": True, "endpoint": url, **overrides})
    return WebSearch(cfg, make_backend(cfg, {"DEEPSEEK_API_KEY": FAKE_KEY}), now)


class Clock:
    def __init__(self, iso: str) -> None:
        self.t = dt.datetime.fromisoformat(iso).timestamp()

    def __call__(self) -> float:
        return self.t

    def set(self, iso: str) -> None:
        self.t = dt.datetime.fromisoformat(iso).timestamp()


# -- success ------------------------------------------------------------------

def test_success_returns_guarded_text(server):
    server.reply_json(sample_results())
    ok, text = service(server.url).search("  rain   tomorrow ")
    assert ok is True
    assert text.split("\n")[0] == GUARD_LINE
    assert len(text) <= 600
    assert '"query": "rain tomorrow"' in server.hits[0]["body"].decode()


def test_empty_results_are_a_success(server):
    server.reply_json({"results": []})
    ok, text = service(server.url).search("q")
    assert ok is True and text.startswith(GUARD_LINE)


# -- deadline -----------------------------------------------------------------

def test_dns_stuck_still_answers_on_time(monkeypatch):
    release = threading.Event()
    calls = []

    def stuck_getaddrinfo(*args, **kwargs):
        calls.append(args[0])
        release.wait(30)
        raise socket.gaierror("released by test")

    monkeypatch.setattr(socket, "getaddrinfo", stuck_getaddrinfo)
    ws = service("https://search.example.invalid/v1/tools/search", timeout_s=0.5)
    started = time.monotonic()
    try:
        result = ws.search("q")
        elapsed = time.monotonic() - started
    finally:
        release.set()
    assert result == (False, FAIL_TEXT)
    assert calls == ["search.example.invalid"]
    assert 0.5 <= elapsed < 0.9


def test_slow_server_answers_on_time(server):
    server.reply_json(sample_results())
    server.delay_s = 2.0
    started = time.monotonic()
    assert service(server.url, timeout_s=0.5).search("q") == (False, FAIL_TEXT)
    assert time.monotonic() - started < 0.9


def test_call_with_deadline_passes_value_and_error():
    assert call_with_deadline(lambda q: [q], "x", 1.0) == ["x"]
    with pytest.raises(KeyError):
        call_with_deadline(lambda q: {}[q], "x", 1.0)


# -- daily cap ----------------------------------------------------------------

def test_cap_counts_sent_requests(server):
    server.reply_json(sample_results())
    clock = Clock("2026-11-17T10:00:00+00:00")
    ws = service(server.url, now=clock, daily_cap=2)
    assert ws.search("a")[0] is True
    assert ws.search("b")[0] is True
    assert ws.search("c") == (False, FAIL_TEXT)
    assert len(server.hits) == 2


def test_cap_resets_at_midnight_in_configured_zone(server):
    server.reply_json(sample_results())
    # 15:59:59 UTC = 23:59:59 in Asia/Shanghai; 16:00:01 UTC is the next day there.
    clock = Clock("2026-11-17T15:59:59+00:00")
    ws = service(server.url, now=clock, daily_cap=1, timezone="Asia/Shanghai")
    assert ws.search("a")[0] is True
    assert ws.search("b") == (False, FAIL_TEXT)
    clock.set("2026-11-17T16:00:01+00:00")
    assert ws.search("c")[0] is True
    assert ws.search("d") == (False, FAIL_TEXT)
    assert len(server.hits) == 2


def test_cap_does_not_reset_before_midnight_in_zone():
    clock = Clock("2026-11-17T15:59:59+00:00")
    cap = DailyCap(1, dt.timezone.utc, clock)
    assert cap.take() is True
    clock.set("2026-11-17T16:00:01+00:00")  # still 2026-11-17 in UTC
    assert cap.take() is False
    clock.set("2026-11-18T00:00:00+00:00")
    assert cap.take() is True


def test_rejected_before_sending_does_not_use_the_cap(server):
    server.reply_json(sample_results())
    ws = service(server.url, daily_cap=1)
    assert ws.search("   ") == (False, FAIL_TEXT)
    assert server.hits == []
    assert ws.search("q")[0] is True


def test_cap_is_thread_safe():
    cap = DailyCap(50, dt.timezone.utc)
    taken = []
    threads = [threading.Thread(target=lambda: taken.append(cap.take())) for _ in range(200)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert taken.count(True) == 50


# -- every failure: one sentence -------------------------------------------------

class Boom:
    def search(self, query):
        raise RuntimeError("bug")


def _closed_url(make_server) -> str:
    s = make_server()
    s.close()
    return s.url


def failure_cases(make_server):
    cases = {}
    slow = make_server()
    slow.delay_s = 2.0
    cases["timeout"] = service(slow.url, timeout_s=0.5)
    cases["offline"] = service(_closed_url(make_server))
    err = make_server()
    err.reply_json({"error": {}}, status=500)
    cases["http 500"] = service(err.url)
    moved = make_server()
    moved.status, moved.body, moved.headers = 302, b"", {"Location": "http://127.0.0.1:9/"}
    cases["redirect"] = service(moved.url)
    junk = make_server()
    junk.body = b"<html>"
    cases["unreadable"] = service(junk.url)
    capped = make_server()
    capped.reply_json(sample_results())
    ws = service(capped.url, daily_cap=1)
    ws.search("use up the cap")
    cases["over cap"] = ws
    cfg = Config({"enabled": True})
    cases["no key"] = WebSearch(cfg, None)
    cases["backend bug"] = WebSearch(cfg, Boom())
    return cases


def test_every_failure_gives_the_same_sentence(make_server, caplog):
    caplog.set_level(logging.INFO, logger="web_search_skill")
    results = {name: ws.search("q") for name, ws in failure_cases(make_server).items()}
    assert set(results.values()) == {(False, FAIL_TEXT)}, results
    assert FAKE_KEY not in caplog.text


# -- log line --------------------------------------------------------------------

def test_one_log_line_per_call_with_query_time_and_outcome(server, caplog):
    caplog.set_level(logging.INFO, logger="web_search_skill")
    server.reply_json(sample_results())
    ws = service(server.url)
    ws.search("rain tomorrow")
    WebSearch(Config({"enabled": True}), None).search("snow")
    lines = [r.getMessage() for r in caplog.records if r.name == "web_search_skill"]
    assert len(lines) == 2
    assert lines[0].startswith("search ok=1 ms=") and "query='rain tomorrow'" in lines[0]
    assert lines[1].startswith("search ok=0 ms=") and "why=no api key in $DEEPSEEK_API_KEY" in lines[1]
    assert FAKE_KEY not in caplog.text


def test_backend_object_does_not_expose_key_in_repr():
    assert FAKE_KEY not in repr(DeepSeekBackend("https://h.example/", FAKE_KEY, 5, 1.0))
