# SPDX-License-Identifier: MIT
"""本地知识库检索实现 — 从 base/kb_aiit 并入 tour_guide 的 kb_search 工具.

知识库是浙江省北大信息技术高等研究院(北大信研院)官网内容的 RAG 分块,
随技能打包在 `data/chunks.jsonl`; 检索引擎是 rag.py 里的 BM25 (中文二元组
分词), 不需要大模型也不需要网络.

本模块只负责加载分块、检索并整理返回内容; MCP handler 在 main.py.
分块路径 / 返回条数 / 置信度阈值由 on_init 调 configure() 写入.
"""
import logging
import threading
from pathlib import Path

from . import rag

log = logging.getLogger("tour_guide.kb")

_state = {
    "rules": {
        "chunks_path": str(rag.DEFAULT_CHUNKS),
        "top_k": 5,
        "confidence_threshold": rag.DEFAULT_CONFIDENCE_THRESHOLD,
    },
    "docs": None,
    "bm25": None,
    "error": None,
    "_lock": threading.Lock(),
}


def configure(cfg: dict) -> None:
    """解析 `config` 里的本地知识库配置; 非法值保持默认."""
    rules = _state["rules"]

    chunks_path = cfg.get("kb_chunks_path")
    if isinstance(chunks_path, str) and chunks_path.strip():
        p = Path(chunks_path.strip())
        if not p.is_absolute():
            # start.sh 在包根目录启动; 相对路径按包根解析, 不依赖当前 cwd.
            p = (rag.ROOT.parent / p).resolve()
        rules["chunks_path"] = str(p)

    top_k = cfg.get("kb_top_k")
    if isinstance(top_k, int) and 1 <= top_k <= 10:
        rules["top_k"] = top_k

    threshold = cfg.get("kb_confidence_threshold")
    if isinstance(threshold, (int, float)) and 0.0 <= threshold <= 1.0:
        rules["confidence_threshold"] = float(threshold)

    log.info(
        "kb ok: chunks=%s top_k=%d threshold=%.2f",
        rules["chunks_path"],
        rules["top_k"],
        rules["confidence_threshold"],
    )


def _ensure_loaded() -> None:
    """首次查询时加载分块并建 BM25 索引(只建一次)."""
    if _state["bm25"] is not None:
        return
    with _state["_lock"]:
        if _state["bm25"] is not None:
            return
        path = _state["rules"]["chunks_path"]
        try:
            docs = rag.load_chunks(path)
            if not docs:
                raise ValueError("knowledge base is empty")
            _state["docs"] = docs
            _state["bm25"] = rag.BM25(docs)
            _state["error"] = None
            log.info("kb loaded: %d chunks from %s", len(docs), path)
        except Exception as e:
            _state["error"] = f"{type(e).__name__}: {e}"
            log.warning("kb load failed (%s): %s", path, e)


def _format_hits(hits: list) -> str:
    """把检索到的分块排成给模型看的编号列表(来源 + 原文片段)."""
    if not hits:
        return "(本地知识库没有找到相关内容)"
    blocks = []
    for i, (d, _score) in enumerate(hits, 1):
        meta = []
        if d.get("date"):
            meta.append(str(d["date"])[:10])
        if d.get("category"):
            meta.append(str(d["category"]))
        if d.get("title"):
            meta.append(str(d["title"]))
        header = f"[{i}] " + " | ".join(meta)
        text = " ".join(str(d.get("text") or "").split())
        if len(text) > 800:
            text = text[:800] + "…"
        url = d.get("url") or ""
        block = header + "\n" + text
        if url:
            block += "\n   来源: " + str(url)
        blocks.append(block)
    return "\n\n".join(blocks)


def query(question: str) -> tuple[float, str]:
    """本地检索: 返回 (置信度 0~1, 查询到的内容文本)."""
    _ensure_loaded()
    if _state["bm25"] is None:
        return 0.0, f"(本地知识库不可用: {_state['error'] or '未加载'})"

    hits, confidence, detail = _state["bm25"].retrieve(
        question, top_k=_state["rules"]["top_k"]
    )
    log.info(
        "kb query %r -> confidence=%.3f (coverage=%s score_ratio=%s) hits=%d",
        question,
        confidence,
        detail.get("coverage"),
        detail.get("score_ratio"),
        len(hits),
    )
    return float(confidence), _format_hits(hits)


def threshold() -> float:
    """当前低置信度阈值(用于日志/说明)."""
    return _state["rules"]["confidence_threshold"]


def close() -> None:
    """释放索引(供 on_shutdown 调用)."""
    _state["docs"] = None
    _state["bm25"] = None
    _state["error"] = None
