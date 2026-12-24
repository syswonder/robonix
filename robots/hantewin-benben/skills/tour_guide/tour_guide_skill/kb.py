# SPDX-License-Identifier: MIT
"""Local knowledge base retrieval implementation — merged from base/kb_aiit into tour_guide's kb_search tool.

The knowledge base consists of RAG chunks of the Zhejiang Peking University Information Technology Institute's official website content,
packaged with the skill in `data/chunks.jsonl`; the retrieval engine is BM25 in rag.py (Chinese bigram
tokenization), requiring neither a large language model nor network access.

This module only loads chunks, retrieves, and formats the returned content; the MCP handler is in main.py.
The chunk path / result count / confidence threshold are written by configure() called from on_init.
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
    """Parse local knowledge base config from `config`; keep defaults for invalid values."""
    rules = _state["rules"]

    chunks_path = cfg.get("kb_chunks_path")
    if isinstance(chunks_path, str) and chunks_path.strip():
        p = Path(chunks_path.strip())
        if not p.is_absolute():
            # start.sh launches from the package root; resolve relative paths against the package root, independent of cwd.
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
    """Load chunks and build the BM25 index on first query (created only once)."""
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
    """Format retrieved chunks as a numbered list for the model (source + original snippets)."""
    if not hits:
        return "(no relevant content found in the local knowledge base)"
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
            block += "\n   Source: " + str(url)
        blocks.append(block)
    return "\n\n".join(blocks)


def query(question: str) -> tuple[float, str]:
    """Local retrieval: returns (confidence 0~1, retrieved content text)."""
    _ensure_loaded()
    if _state["bm25"] is None:
        return 0.0, f"(local knowledge base unavailable: {_state['error'] or 'not loaded'})"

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
    """Current low-confidence threshold (for logs/documentation)."""
    return _state["rules"]["confidence_threshold"]


def close() -> None:
    """Release the index (called by on_shutdown)."""
    _state["docs"] = None
    _state["bm25"] = None
    _state["error"] = None
