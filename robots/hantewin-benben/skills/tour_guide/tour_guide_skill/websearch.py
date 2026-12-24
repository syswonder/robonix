# SPDX-License-Identifier: MIT
"""Web search implementation — merged from the websearch skill into tour_guide's search tool.

When visitors ask questions beyond the narration during a tour, the model calls `search(query)` to look up material online.
This module only handles search requests and result formatting; the MCP handler is in main.py, and the search backend /
result count / timeout are written by configure() called from on_init.

The default search backend is Baidu (better Chinese relevance; can switch to bing); changing backend is a config change, not a code change.
Baidu's desktop `/s` for server IPs shows a "security verification" captcha page; the mobile search page
`m.baidu.com/from=844b/s` reliably returns results. Therefore the Baidu backend uses the mobile page and extracts
title/snippet/link from embedded JSON arrays (citationList, etc.) or SSR result cards.
"""
import html as _html
import json
import logging
import re

import httpx

log = logging.getLogger("tour_guide.websearch")

# Defaults match the websearch skill; all can be overridden in config.
_state = {
    "backend": "baidu",
    "max_results": 5,
    "timeout_s": 10.0,
}

_UA = (
    "Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 "
    "(KHTML, like Gecko) Chrome/120.0.0.0 Safari/537.36"
)

_HEADERS = {
    "User-Agent": _UA,
    "Accept-Language": "zh-CN,zh;q=0.9,en;q=0.8",
}

# Baidu's mobile page is more lenient toward crawlers/risk control; with an iPhone UA it returns the search result page with embedded JSON.
_MOBILE_UA = (
    "Mozilla/5.0 (iPhone; CPU iPhone OS 17_0 like Mac OS X) "
    "AppleWebKit/605.1.15 (KHTML, like Gecko) Version/17.0 "
    "Mobile/15E148 Safari/604.1"
)

_BAIDU_HEADERS = {
    "User-Agent": _MOBILE_UA,
    "Accept-Language": "zh-CN,zh;q=0.9",
    "Referer": "https://m.baidu.com/",
}

# Results may appear in these JSON arrays; their field names differ slightly.
_RESULT_ARRAY_RE = re.compile(
    r'"(?:citationList|referenceList|items|displayItems|sourceItems)"\s*:\s*\['
)

# Shared connection pool: reuse TCP/TLS connections, avoiding DNS resolution + handshake on every search
# (on this machine, first resolution of bing/baidu domains takes seconds; with reuse, a single request drops to sub-second).
_client: "httpx.Client | None" = None


def _get_client() -> httpx.Client:
    """Lazily create a shared httpx.Client; created only once per process."""
    global _client
    if _client is None or _client.is_closed:
        _client = httpx.Client(headers=_HEADERS, follow_redirects=True)
    return _client


def close() -> None:
    """Close the shared connection pool (called by on_shutdown)."""
    global _client
    if _client is not None and not _client.is_closed:
        _client.close()
    _client = None


def _clean(s: str) -> str:
    """Strip tags, decode HTML entities, collapse whitespace."""
    if not s:
        return ""
    s = re.sub(r"<[^>]+>", "", s)
    s = _html.unescape(s)
    s = re.sub(r"\s+", " ", s)
    return s.strip()


def _bing_search(query: str, max_results: int, timeout_s: float) -> list[dict]:
    """Return top Bing organic results as [{title, url, snippet}]."""
    resp = _get_client().get(
        "https://www.bing.com/search",
        params={
            "q": query,
            "count": str(min(max_results * 2, 30)),
            "mkt": "zh-CN",
            "setlang": "zh-hans",
        },
        timeout=timeout_s,
    )
    resp.raise_for_status()
    html_doc = resp.text
    results = []
    seen = set()
    for block in re.findall(r'<li class="b_algo".*?</li>', html_doc, re.S):
        m = re.search(r'<h2[^>]*>\s*<a[^>]+href="([^"]+)"[^>]*>(.*?)</a>', block, re.S)
        if not m:
            continue
        url = _html.unescape(m.group(1)).strip()
        title = _clean(m.group(2))
        s = re.search(r'<p[^>]*>(.*?)</p>', block, re.S)
        snippet = _clean(s.group(1)) if s else ""
        if not title or not url:
            continue
        if url in seen:
            continue
        seen.add(url)
        results.append({"title": title, "url": url, "snippet": snippet})
        if len(results) >= max_results:
            break
    return results


def _collect_texts(obj, out: list) -> None:
    """Collect all "text" fields from nested JSON (the snippet body lives there)."""
    if isinstance(obj, dict):
        for k, v in obj.items():
            if k == "text" and isinstance(v, str):
                out.append(v)
            else:
                _collect_texts(v, out)
    elif isinstance(obj, list):
        for v in obj:
            _collect_texts(v, out)


def _extract_json_results(doc: str, out: list, seen: set, limit: int) -> None:
    """Extract results from embedded JSON arrays in the page, appending them to out in order of appearance."""
    dec = json.JSONDecoder()
    for m in _RESULT_ARRAY_RE.finditer(doc):
        start = doc.find("[", m.start())
        try:
            items, _ = dec.raw_decode(doc[start:])
        except ValueError:
            continue
        if not isinstance(items, list):
            continue
        for it in items:
            if not isinstance(it, dict):
                continue
            title = _clean(it.get("title") or it.get("text") or "")
            snippet = _clean(it.get("abstract") or it.get("introduction") or "")
            url = it.get("url") or ""
            if not url and isinstance(it.get("linkInfo"), dict):
                url = it["linkInfo"].get("url") or ""
            url = _html.unescape(str(url)).strip()
            # Filter out noise items like feedback buttons and related searches that have neither a link nor a snippet.
            if not title or (not url and not snippet) or title in seen:
                continue
            seen.add(title)
            out.append({"title": title, "url": url, "snippet": snippet})
            if len(out) >= limit:
                return


def _extract_html_results(doc: str, out: list, seen: set, limit: int) -> None:
    """Extract results from SSR result cards on the mobile page (for pages without embedded JSON arrays).

    Each card has `<div data-module="title">`; the title is in an s-text comment, the snippet is embedded in the
    text field of the s-data JSON, and the link is the last dataUrl among the attributes before the card.
    """
    dec = json.JSONDecoder()
    for m in re.finditer(r'<div data-module="title"', doc):
        i = m.start()
        pre = doc[max(0, i - 5000):i]
        # Another card's attributes may precede this card; take the dataUrl closest to the title.
        url_m = re.findall(r'dataUrl&quot;:&quot;(.*?)&quot;', pre, re.S)
        url = _html.unescape(url_m[-1]).strip() if url_m else ""

        post = doc[i:i + 6000]
        title_m = re.search(r'<!--s-text-->(.*?)<!--/s-text-->', post, re.S)
        if not title_m:
            title_m = re.search(r'<h3[^>]*>(.*?)</h3>', post, re.S)
        title = _clean(title_m.group(1)) if title_m else ""

        snippet = ""
        sd = re.search(r'<!--s-data:', post)
        if sd:
            start = post.find("{", sd.end() - 1)
            try:
                obj, _ = dec.raw_decode(post[start:])
                texts = []
                _collect_texts(obj, texts)
                texts = [_clean(t) for t in texts if t and len(_clean(t)) > 10]
                snippet = max(texts, key=len) if texts else ""
            except ValueError:
                pass

        if not title or (not url and not snippet) or title in seen:
            continue
        seen.add(title)
        out.append({"title": title, "url": url, "snippet": snippet})
        if len(out) >= limit:
            return


def _extract_baidu_results(html_doc: str, max_results: int) -> list[dict]:
    """Extract [{title, url, snippet}] from the Baidu mobile page.

    Baidu returns two kinds of pages:
    - AI summary page: results are in embedded JSON arrays (citationList / referenceList / items ...)
    - ordinary results page: results are SSR HTML cards
    Parse both, preferring JSON and filling in with HTML, deduplicating by title.
    """
    results: list[dict] = []
    seen = set()

    variants = [html_doc]
    if '\\"' in html_doc:   # Some results are inside JS strings; unescape and scan again
        variants.append(html_doc.replace('\\"', '"'))
    for doc in variants:
        _extract_json_results(doc, results, seen, max_results)
        if len(results) >= max_results:
            return results

    _extract_html_results(html_doc, results, seen, max_results)
    return results


def _baidu_search(query: str, max_results: int, timeout_s: float) -> list[dict]:
    """Return top Baidu results as [{title, url, snippet}].

    Uses the mobile search page: the desktop `/s` shows a captcha for server IPs, while the mobile page reliably returns
    results with embedded JSON that can be parsed structurally.
    """
    resp = _get_client().get(
        "https://m.baidu.com/from=844b/s",
        params={"word": query},
        headers=_BAIDU_HEADERS,
        timeout=timeout_s,
    )
    resp.raise_for_status()
    html_doc = resp.text

    # When blocked by risk control, the page returned is the "Baidu security verification" page: report search failure instead of pretending "no results".
    if "wappass.baidu.com" in str(resp.url) or "\u767e\u5ea6\u5b89\u5168\u9a8c\u8bc1" in html_doc[:3000]:
        raise RuntimeError("baidu security verification")

    return _extract_baidu_results(html_doc, max_results)


def backend() -> str:
    """Current search backend (for logging)."""
    return _state["backend"]


def do_search(query: str) -> list[dict]:
    """Search with the configured backend, returning [{title, url, snippet}]."""
    if _state["backend"] == "baidu":
        return _baidu_search(query, _state["max_results"], _state["timeout_s"])
    return _bing_search(query, _state["max_results"], _state["timeout_s"])


def format_results(results: list[dict]) -> str:
    """Format search results as a numbered list for the model."""
    if not results:
        return "(no results found; try a more specific official full name or split the keywords and retry)"
    lines = []
    for i, r in enumerate(results, 1):
        url = r["url"] or "(no direct link)"
        if r["snippet"]:
            lines.append(f"{i}. {r['title']}\n   {url}\n   {r['snippet']}")
        else:
            lines.append(f"{i}. {r['title']}\n   {url}")
    return "\n\n".join(lines)


def configure(cfg: dict) -> None:
    """Parse backend / max_results / timeout_s from `config`; keep defaults for invalid values."""
    max_results = cfg.get("max_results")
    if isinstance(max_results, int) and 1 <= max_results <= 20:
        _state["max_results"] = max_results
    timeout_s = cfg.get("timeout_s")
    if isinstance(timeout_s, (int, float)) and timeout_s > 0:
        _state["timeout_s"] = float(timeout_s)
    backend = str(cfg.get("backend") or "baidu").strip().lower()
    if backend in ("baidu", "bing"):
        _state["backend"] = backend
    else:
        log.warning("unknown backend %r — falling back to baidu", backend)
    log.info(
        "websearch ok: backend=%s max_results=%d timeout=%.1fs",
        _state["backend"],
        _state["max_results"],
        _state["timeout_s"],
    )
