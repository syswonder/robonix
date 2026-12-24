"""Search backends. A backend turns a query into a list of result dicts.

Every failure raises ``BackendError``; its message goes to the log only and
never contains the API key.
"""
from __future__ import annotations

import json
import urllib.error
import urllib.request
from typing import Mapping, Protocol

from .config import Config

MAX_BODY_BYTES = 1_000_000


class BackendError(Exception):
    pass


class Backend(Protocol):
    def search(self, query: str) -> list[dict]: ...


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    # Returning None turns every 3xx into an HTTPError: the key is only ever
    # sent to the configured host, never to a redirect target.
    def redirect_request(self, *args, **kwargs):  # noqa: ANN002, ANN003
        return None


# No proxy handler from the environment either: the request goes straight
# to the configured host.
_OPENER = urllib.request.build_opener(_NoRedirect(), urllib.request.ProxyHandler({}))


class DeepSeekBackend:
    """DeepSeek Search API: POST {query, count, need_content} -> {results: [...]}."""

    def __init__(self, endpoint: str, api_key: str, count: int, timeout_s: float) -> None:
        self._endpoint = endpoint
        self._key = api_key
        self._count = count
        self._timeout_s = timeout_s

    def search(self, query: str) -> list[dict]:
        body = json.dumps({"query": query, "count": self._count, "need_content": False})
        req = urllib.request.Request(
            self._endpoint,
            data=body.encode("utf-8"),
            method="POST",
            headers={
                "Authorization": f"Bearer {self._key}",
                "Content-Type": "application/json",
            },
        )
        try:
            # The socket timeout bounds connect and read; DNS is bounded by
            # the caller's overall deadline.
            with _OPENER.open(req, timeout=self._timeout_s) as resp:
                status, raw = resp.status, resp.read(MAX_BODY_BYTES + 1)
        except urllib.error.HTTPError as e:
            raise BackendError(f"http {e.code}") from None
        except Exception as e:  # noqa: BLE001 - network errors of every kind
            raise BackendError(f"network {type(e).__name__}") from None
        if status != 200:
            raise BackendError(f"http {status}")
        if len(raw) > MAX_BODY_BYTES:
            raise BackendError("response too large")
        try:
            data = json.loads(raw)
        except ValueError:
            raise BackendError("unreadable response") from None
        results = data.get("results") if isinstance(data, dict) else None
        if not isinstance(results, list):
            raise BackendError("unreadable response")
        return [r for r in results if isinstance(r, dict)]


class FakeBackend:
    """Canned results without network, for bench runs that have no key."""

    def search(self, query: str) -> list[dict]:
        return [{
            "title": f"Example result for {query}",
            "url": "https://example.invalid/result",
            "site_name": "Example",
            "date": "2026-01-01T00:00:00+00:00",
            "snippet": "Canned result from the fake backend.",
        }]


def make_backend(cfg: Config, env: Mapping[str, str]) -> Backend | None:
    """None means "no API key": every search then fails with the one sentence."""
    if cfg.backend == "fake":
        return FakeBackend()
    key = env.get(cfg.api_key_env, "").strip()
    if not key:
        return None
    return DeepSeekBackend(cfg.endpoint, key, cfg.result_count, cfg.timeout_s)
