# SPDX-License-Identifier: MIT
"""联网搜索实现 — 从 websearch 技能并入 tour_guide 的 search 工具.

导览过程中游客问到讲解词以外的问题时, 模型调用 `search(query)` 联网查资料.
本模块只负责搜索请求和结果格式化; MCP handler 在 main.py, 搜索后端 /
返回条数 / 超时由 on_init 调 configure() 写入.

搜索后端默认百度(中文相关性更好; 可切 bing), 换后端改配置不改代码.
百度对服务器 IP 的桌面端 `/s` 会弹"安全验证"验证码页; 移动端搜索页
`m.baidu.com/from=844b/s` 则能稳定返回结果. 因此百度后端走移动页, 结果从
页面内嵌 JSON 数组(citationList 等)或 SSR 结果卡片里提取 标题/摘要/链接.
"""
import html as _html
import json
import logging
import re

import httpx

log = logging.getLogger("tour_guide.websearch")

# 默认值与 websearch 技能保持一致; 均可在 config 里覆盖.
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

# 百度移动端页面对爬虫/风控更宽松, 用 iPhone UA 拿到的就是内嵌 JSON 的搜索结果页.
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

# 结果可能出现在这些 JSON 数组里, 各自的字段名略有不同.
_RESULT_ARRAY_RE = re.compile(
    r'"(?:citationList|referenceList|items|displayItems|sourceItems)"\s*:\s*\['
)

# 共享连接池: 复用 TCP/TLS 连接, 免掉每次搜索重新 DNS 解析 + 握手
# (这台机器上首次解析 bing/baidu 域名要数秒, 复用后单次请求降到亚秒级).
_client: "httpx.Client | None" = None


def _get_client() -> httpx.Client:
    """惰性创建一个共享的 httpx.Client; 进程内只建一次."""
    global _client
    if _client is None or _client.is_closed:
        _client = httpx.Client(headers=_HEADERS, follow_redirects=True)
    return _client


def close() -> None:
    """关闭共享连接池(供 on_shutdown 调用)."""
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
    """从嵌套 JSON 里收集所有 "text" 字段(摘要正文就在里面)."""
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
    """从页面内嵌 JSON 数组里提取结果, 结果按出现顺序追加进 out."""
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
            # 过滤反馈按钮、相关搜索等没有链接也没有摘要的噪音项.
            if not title or (not url and not snippet) or title in seen:
                continue
            seen.add(title)
            out.append({"title": title, "url": url, "snippet": snippet})
            if len(out) >= limit:
                return


def _extract_html_results(doc: str, out: list, seen: set, limit: int) -> None:
    """从移动页的 SSR 结果卡片提取结果(没有内嵌 JSON 数组的页面用).

    每张卡片有 `<div data-module="title">`, 标题在 s-text 注释里, 摘要内嵌在
    s-data JSON 的 text 字段, 链接是卡片前面的属性里最后一个 dataUrl.
    """
    dec = json.JSONDecoder()
    for m in re.finditer(r'<div data-module="title"', doc):
        i = m.start()
        pre = doc[max(0, i - 5000):i]
        # 一张卡片前面可能有别的卡片的属性, 取离标题最近的那个 dataUrl.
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
    """从百度移动页提取 [{title, url, snippet}].

    百度会返回两种页面:
    - AI 摘要页: 结果在内嵌 JSON 数组里 (citationList / referenceList / items …)
    - 普通结果页: 结果是 SSR 的 HTML 卡片
    两种都解析, JSON 优先, HTML 补齐, 按标题去重.
    """
    results: list[dict] = []
    seen = set()

    variants = [html_doc]
    if '\\"' in html_doc:   # 部分结果在 JS 字符串里, 反转义后再扫一遍
        variants.append(html_doc.replace('\\"', '"'))
    for doc in variants:
        _extract_json_results(doc, results, seen, max_results)
        if len(results) >= max_results:
            return results

    _extract_html_results(html_doc, results, seen, max_results)
    return results


def _baidu_search(query: str, max_results: int, timeout_s: float) -> list[dict]:
    """Return top Baidu results as [{title, url, snippet}].

    走移动端搜索页: 桌面端 `/s` 对服务器 IP 会弹验证码, 移动页则稳定返回
    内嵌 JSON 的结果, 直接结构化解析即可.
    """
    resp = _get_client().get(
        "https://m.baidu.com/from=844b/s",
        params={"word": query},
        headers=_BAIDU_HEADERS,
        timeout=timeout_s,
    )
    resp.raise_for_status()
    html_doc = resp.text

    # 被风控拦到时返回的是"百度安全验证"页: 报搜索失败, 而不是假装"没搜到".
    if "wappass.baidu.com" in str(resp.url) or "百度安全验证" in html_doc[:3000]:
        raise RuntimeError("baidu security verification")

    return _extract_baidu_results(html_doc, max_results)


def backend() -> str:
    """当前搜索后端(用于日志)."""
    return _state["backend"]


def do_search(query: str) -> list[dict]:
    """按配置的后端搜索, 返回 [{title, url, snippet}]."""
    if _state["backend"] == "baidu":
        return _baidu_search(query, _state["max_results"], _state["timeout_s"])
    return _bing_search(query, _state["max_results"], _state["timeout_s"])


def format_results(results: list[dict]) -> str:
    """把搜索结果排成给模型看的编号列表."""
    if not results:
        return "(没有搜到结果; 建议用更具体的官方全称或拆分关键词重试)"
    lines = []
    for i, r in enumerate(results, 1):
        url = r["url"] or "(无直链)"
        if r["snippet"]:
            lines.append(f"{i}. {r['title']}\n   {url}\n   {r['snippet']}")
        else:
            lines.append(f"{i}. {r['title']}\n   {url}")
    return "\n\n".join(lines)


def configure(cfg: dict) -> None:
    """解析 `config` 里的 backend / max_results / timeout_s; 非法值保持默认."""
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
