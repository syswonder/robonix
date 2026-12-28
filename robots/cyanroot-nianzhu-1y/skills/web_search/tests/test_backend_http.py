"""DeepSeek backend against a loopback fake: request shape, redirects, errors."""
from __future__ import annotations

import json

import pytest

from support import FAKE_KEY, sample_results
from web_search_skill.backend import BackendError, DeepSeekBackend, make_backend
from web_search_skill.config import Config


def backend(url: str) -> DeepSeekBackend:
    return DeepSeekBackend(url, FAKE_KEY, 5, 2.0)


def test_request_shape_and_parse(server):
    server.reply_json(sample_results())
    results = backend(server.url).search("rain tomorrow")
    assert [r["title"] for r in results] == ["Rain expected tomorrow", "Second item www.example.org/page"]
    (hit,) = server.hits
    assert hit["method"] == "POST"
    assert hit["headers"]["Authorization"] == f"Bearer {FAKE_KEY}"
    assert json.loads(hit["body"]) == {"query": "rain tomorrow", "count": 5, "need_content": False}


@pytest.mark.parametrize("code", [301, 302, 303, 307, 308])
def test_redirect_not_followed_and_key_stays_on_first_host(make_server, code):
    first, second = make_server(), make_server()
    second.reply_json(sample_results())
    first.status = code
    first.body = b""
    first.headers = {"Location": second.url}
    with pytest.raises(BackendError, match=f"http {code}"):
        backend(first.url).search("q")
    assert len(first.hits) == 1
    assert second.hits == []


def test_environment_proxy_is_ignored(make_server, monkeypatch):
    target, proxy = make_server(), make_server()
    target.reply_json(sample_results())
    for name in ("HTTP_PROXY", "http_proxy", "HTTPS_PROXY", "https_proxy", "ALL_PROXY", "all_proxy"):
        monkeypatch.setenv(name, proxy.url.rsplit("/v1", 1)[0])
    for name in ("NO_PROXY", "no_proxy"):
        monkeypatch.delenv(name, raising=False)
    backend(target.url).search("q")
    assert len(target.hits) == 1
    assert proxy.hits == []


@pytest.mark.parametrize("code", [400, 401, 402, 429, 500, 504])
def test_non_200_raises(server, code):
    server.reply_json({"error": {"message": "x"}}, status=code)
    with pytest.raises(BackendError, match=f"http {code}"):
        backend(server.url).search("q")


def test_2xx_other_than_200_raises(server):
    server.reply_json(sample_results(), status=201)
    with pytest.raises(BackendError, match="http 201"):
        backend(server.url).search("q")


@pytest.mark.parametrize("body", [b"not json", b"[]", b'{"data": []}', b'{"results": {}}'])
def test_unreadable_body_raises(server, body):
    server.body = body
    with pytest.raises(BackendError, match="unreadable"):
        backend(server.url).search("q")


def test_non_dict_items_dropped(server):
    server.reply_json({"results": ["x", 3, {"title": "kept"}]})
    assert backend(server.url).search("q") == [{"title": "kept"}]


def test_connection_refused_raises(make_server):
    s = make_server()
    url = s.url
    s.close()
    with pytest.raises(BackendError, match="network"):
        backend(url).search("q")


def test_error_text_never_carries_the_key(server):
    server.reply_json({"error": {"message": FAKE_KEY}}, status=401)
    with pytest.raises(BackendError) as info:
        backend(server.url).search("q")
    assert FAKE_KEY not in str(info.value)


def test_make_backend_needs_key():
    cfg = Config({"enabled": True})
    assert make_backend(cfg, {}) is None
    assert make_backend(cfg, {"DEEPSEEK_API_KEY": "  "}) is None
    assert isinstance(make_backend(cfg, {"DEEPSEEK_API_KEY": FAKE_KEY}), DeepSeekBackend)
    custom = Config({"api_key_env": "MY_SEARCH_KEY"})
    assert make_backend(custom, {"MY_SEARCH_KEY": FAKE_KEY}) is not None


def test_fake_backend_needs_no_key():
    results = make_backend(Config({"backend": "fake"}), {}).search("q")
    assert results and results[0]["title"].startswith("Example result")


def test_guard_refuses_off_host_connections():
    # Proves the autouse no_internet fixture is active for every test.
    with pytest.raises(BackendError, match="network"):
        backend("https://api.deepseek.com/v1/tools/search").search("q")
