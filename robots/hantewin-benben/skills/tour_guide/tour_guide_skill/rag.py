#!/usr/bin/env python3
"""Lightweight RAG question answering over the kb_aiit knowledge base (stdlib only).

Retrieval: BM25 over Chinese character bigrams / English word tokens.
Generation: optionally calls an Anthropic-compatible Messages API; without a key
or with --no-llm it returns extractive answers.

Usage:
  python3 rag.py "Who is the institute's chief scientist?"
  python3 rag.py "What awards has Academician Gao Wen won?" --show-context
  python3 rag.py --interactive
  python3 rag.py "..." --no-llm
"""
import argparse
import json
import math
import os
import re
import sys
import urllib.error
import urllib.request
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent
DEFAULT_CHUNKS = ROOT / "data" / "chunks.sample.jsonl"

ASCII_RE = re.compile(r"[a-z0-9]+")
CJK_RUN_RE = re.compile(r"[\u4e00-\u9fff]+")
DEFAULT_CONFIDENCE_THRESHOLD = 0.45


def tokenize(text):
    """Split English letters/digits by word; split Chinese into adjacent bigrams within each contiguous CJK run.

    Bigrams are not joined across punctuation/space/digit boundaries, avoiding noisy
    terms formed by joining characters separated by a space.
    """
    text = (text or "").lower()
    tokens = ASCII_RE.findall(text)
    for run in CJK_RUN_RE.findall(text):
        if len(run) == 1:
            tokens.append(run)
        else:
            tokens.extend(run[i] + run[i + 1] for i in range(len(run) - 1))
    return tokens


QUESTION_WORDS_RE = re.compile(
    r"(\u8bf7\u95ee|\u5e2e\u6211|\u60f3\u4e86\u89e3|\u544a\u8bc9\u6211|\u4ecb\u7ecd\u4e00\u4e0b|\u4ecb\u7ecd|\u4e00\u4e0b|\u4f60\u597d|\u60a8\u597d|"
    r"\u6709\u591a\u5c11\u4e2a|\u6709\u591a\u5c11\u9879|\u6709\u591a\u5c11|\u6709\u591a\u5c11\u5bb6|\u591a\u5c11\u4e2a|\u6709\u51e0\u9879|\u51e0\u4e2a|\u51e0\u9879|"
    r"\u6709\u54ea\u4e00\u4e9b|\u6709\u54ea\u4e9b|\u54ea\u4e00\u4e9b|\u54ea\u4e9b|\u4ec0\u4e48\u6837|\u4ec0\u4e48\u65f6\u5019|\u662f\u4ec0\u4e48\u65f6\u5019|\u4f55\u65f6|"
    r"\u83b7\u5f97\u8fc7|\u8363\u83b7\u8fc7|\u5f97\u8fc7|\u62ff\u8fc7|"
    r"\u4ec0\u4e48\u662f|\u662f\u4ec0\u4e48|\u4ec0\u4e48|\u600e\u4e48\u6837|\u600e\u4e48|\u5982\u4f55|\u4e3a\u4ec0\u4e48|\u4e3a\u4f55|\u662f\u5426|\u662f\u4e0d\u662f|\u80fd\u5426|"
    r"\u5728\u54ea\u91cc|\u5728\u54ea\u513f|\u5728\u54ea|\u54ea\u91cc|\u54ea\u513f|\u662f\u8c01|\u591a\u5c11)"
)
TRAILING_PARTICLES_RE = re.compile(r"[\u7684\u4e86\u5417\u5462\u5440\u554a\u5427]")


def clean_query(query):
    """Strip question words and modal particles, keeping entity keywords (e.g. "how many patents" -> "patents")."""
    q = QUESTION_WORDS_RE.sub(" ", query or "")
    q = TRAILING_PARTICLES_RE.sub(" ", q)
    q = re.sub(r"[\uff1f?\u3002\uff01!\uff0c,\u3001\uff1b;\uff1a:\s]+", " ", q).strip()
    return q


COUNT_RE = re.compile(r"(?:\d+(?:\.\d+)?|\u591a|\u6570\u5341|\u6570\u767e|\u767e\u4f59|\u51e0)\s*(?:\u4f59|\u591a)?\s*(?:\u9879|\u4ef6|\u4e2a|\u5bb6|\u79cd|\u7cfb\u5217|\u7bc7|\u4eba)")


def _near_count(text, term, window=80):
    """Whether a "number + measure word" quantity expression appears near term."""
    if not text or not term:
        return False
    for m in re.finditer(re.escape(term), text):
        seg = text[max(0, m.start() - window): m.end() + window]
        if COUNT_RE.search(seg):
            return True
    return False


class BM25:
    def __init__(self, docs, k1=1.5, b=0.75):
        self.docs = docs
        self.tfs = []
        self.lengths = []
        self.df = Counter()
        for d in docs:
            toks = tokenize(d["text"])
            tf = Counter(toks)
            self.tfs.append(tf)
            self.lengths.append(len(toks))
            for t in tf:
                self.df[t] += 1
        self.n = len(docs)
        self.avgdl = sum(self.lengths) / max(1, self.n)
        self.k1, self.b = k1, b

    def idf(self, term):
        df = self.df.get(term, 0)
        return math.log(1 + (self.n - df + 0.5) / (df + 0.5))

    def search(self, query, top_k=5):
        cleaned = clean_query(query)
        q_toks = set(tokenize(cleaned))
        if not q_toks:
            return []
        is_count_q = bool(re.search(r"\u591a\u5c11|\u51e0[\u4e2a\u9879\u4ef6\u5bb6\u4f4d]|\u6570\u91cf|\u603b\u6570|\u5171\u8ba1|\u7d2f\u8ba1", query or ""))
        key_terms = [w for w in cleaned.split() if len(w) >= 2] or ([cleaned] if cleaned else [])
        scores = []
        for i, tf in enumerate(self.tfs):
            s = 0.0
            dl = self.lengths[i]
            for t in q_toks:
                f = tf.get(t, 0)
                if not f:
                    continue
                denom = f + self.k1 * (1 - self.b + self.b * dl / self.avgdl)
                s += self.idf(t) * f * (self.k1 + 1) / denom
            if s > 0:
                # Curated document pages rank above news items, avoiding same-topic news drowning out official introductions
                if self.docs[i].get("source") == "doc":
                    s *= 1.35
                if is_count_q:
                    # Quantity questions: prefer chunks containing "number + measure word" near a keyword
                    text = self.docs[i].get("text", "")
                    for term in key_terms:
                        if _near_count(text, term):
                            s *= 1.6
                            break
                scores.append((s, i))
        scores.sort(reverse=True)
        # Keep at most 2 chunks per document to ensure result diversity
        picked, seen, per_doc = [], set(), Counter()

        def take(s, i):
            if i in seen or len(picked) >= top_k:
                return
            key = self.docs[i].get("doc_id") or i
            if per_doc[key] >= 2:
                return
            seen.add(i)
            per_doc[key] += 1
            picked.append((self.docs[i], s))

        # Place the most relevant curated document chunk first (official intro pages before news)
        doc_hits = [(s, i) for s, i in scores if self.docs[i].get("source") == "doc"]
        for s, i in doc_hits[:1]:
            take(s, i)
        for s, i in scores:
            if len(picked) >= top_k:
                break
            take(s, i)
        return picked

    def retrieve(self, query, top_k=5):
        """Retrieve and compute a 0~1 confidence score.

        Confidence has two components:
        - coverage: IDF-weighted fraction of query keywords covered by the best chunk;
        - score_ratio: best BM25 score relative to the theoretical maximum.
        """
        cleaned = clean_query(query)
        q_toks = set(tokenize(cleaned))
        hits = self.search(query, top_k=top_k)
        if not hits or not q_toks:
            return hits, 0.0, {"coverage": 0.0, "score_ratio": 0.0}
        idf_sum = sum(min(self.idf(t), 3.0) for t in q_toks) or 1.0
        # Only inspect the top-ranked chunk to avoid later accidental hits inflating confidence
        dt = set(tokenize(hits[0][0].get("text", "")))
        best_cov = sum(min(self.idf(t), 3.0) for t in q_toks if t in dt) / idf_sum
        top_score = max(s for _d, s in hits)
        score_ratio = min(1.0, top_score / (idf_sum * (self.k1 + 1)))
        confidence = round(max(0.0, min(1.0, 0.6 * best_cov + 0.4 * score_ratio)), 3)
        return hits, confidence, {
            "coverage": round(best_cov, 3),
            "score_ratio": round(score_ratio, 3),
            "top_score": round(top_score, 3),
        }


def load_chunks(path):
    docs = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                docs.append(json.loads(line))
    return docs


def build_context(hits):
    blocks = []
    for idx, (d, _score) in enumerate(hits, 1):
        meta = []
        if d.get("date"):
            meta.append(d["date"][:10])
        if d.get("category"):
            meta.append(d["category"])
        if d.get("title"):
            meta.append(d["title"])
        header = f"[{idx}] " + " | ".join(meta)
        blocks.append(header + "\n" + d["text"].strip())
    return "\n\n".join(blocks)


def extractive_answer(hits):
    """Fallback when no LLM is available: return the most relevant snippets (truncated) with sources."""
    if not hits:
        return "No relevant content was found in the knowledge base."
    lines = ["(Large language model not enabled; the following are original snippets retrieved from the knowledge base)", ""]
    for idx, (d, _s) in enumerate(hits, 1):
        text = re.sub(r"\s+", " ", d["text"].strip())
        title = d.get("title") or ""
        date = (d.get("date") or "")[:10]
        lines.append(f"[{idx}] {title} {date}".strip())
        lines.append(text[:500] + ("..." if len(text) > 500 else ""))
        lines.append("")
    return "\n".join(lines).strip()


def call_anthropic(question, context):
    api_key = os.environ.get("ANTHROPIC_API_KEY")
    if not api_key:
        return None
    base = os.environ.get("ANTHROPIC_BASE_URL", "https://api.anthropic.com").rstrip("/")
    model = os.environ.get("ANTHROPIC_MODEL", "claude-sonnet-5")
    url = base + "/v1/messages"
    system = (
        "You are the Q&A assistant for the official website knowledge base of "
        "Zhejiang Peking University Information Technology Institute. "
        "Answer strictly based on the provided materials, answer concisely in Chinese, "
        "and mark citation numbers such as [1], [2] at the end of relevant sentences. "
        "If the materials are insufficient to answer, clearly state "
        "\"No relevant information found in the knowledge base\" and do not fabricate."
    )
    user = f"Materials:\n{context}\n\nQuestion: {question}"
    payload = {
        "model": model,
        "max_tokens": 1024,
        "system": system,
        "messages": [{"role": "user", "content": user}],
    }
    req = urllib.request.Request(
        url,
        data=json.dumps(payload).encode("utf-8"),
        headers={
            "content-type": "application/json",
            "x-api-key": api_key,
            "anthropic-version": "2023-06-01",
        },
    )
    with urllib.request.urlopen(req, timeout=60) as resp:
        data = json.loads(resp.read().decode("utf-8"))
    parts = [b.get("text", "") for b in data.get("content", []) if b.get("type") == "text"]
    return "".join(parts).strip()


def ask(question, bm25, top_k=5, use_llm=True,
        threshold=DEFAULT_CONFIDENCE_THRESHOLD):
    """Run one complete Q&A and return structured results (reused by CLI / HTTP service)."""
    hits, confidence, conf_detail = bm25.retrieve(question, top_k=top_k)
    low_confidence = confidence < threshold
    context = build_context(hits)
    ans = None
    notice = None
    if use_llm:
        try:
            ans = call_anthropic(question, context)
            if ans is None:
                notice = "ANTHROPIC_API_KEY is not configured; using extractive answers"
        except Exception as e:
            notice = f"LLM call failed; falling back to extractive answers: {e}"
    if not ans:
        ans = extractive_answer(hits)
    sources = []
    for d, score in hits:
        sources.append({
            "title": d.get("title") or d.get("doc_id"),
            "date": d.get("date") or "",
            "category": d.get("category") or "",
            "url": d.get("url") or "",
            "score": round(score, 3),
        })
    result = {
        "question": question,
        "answer": ans,
        "sources": sources,
        "confidence": confidence,
        "confidence_threshold": threshold,
        "low_confidence": low_confidence,
        "suggest_web_search": low_confidence,
        "confidence_detail": conf_detail,
    }
    if notice:
        result["notice"] = notice
    return result, context


def answer(question, bm25, top_k=5, use_llm=True, show_context=False,
           threshold=DEFAULT_CONFIDENCE_THRESHOLD):
    result, context = ask(question, bm25, top_k=top_k, use_llm=use_llm,
                          threshold=threshold)
    out = [result["answer"], ""]
    conf_line = f"Confidence: {result['confidence']:.3f} (threshold {threshold:.2f})"
    if result["low_confidence"]:
        conf_line += " [low confidence, suggest web search]"
    out.append(conf_line)
    if result.get("notice"):
        out.append(f"Notice: {result['notice']}")
    out += ["", "References:"]
    for idx, s in enumerate(result["sources"], 1):
        src = s.get("url") or ""
        title = s.get("title") or ""
        date = (s.get("date") or "")[:10]
        out.append(f"[{idx}] {title} {date} {src}".strip())
    if show_context:
        out += ["", "Retrieved context:", context]
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description="kb_aiit lightweight RAG Q&A")
    ap.add_argument("question", nargs="*", help="Question")
    ap.add_argument("--chunks", default=str(DEFAULT_CHUNKS), help="Path to the chunks JSONL file")
    ap.add_argument("-k", "--top-k", type=int, default=5)
    ap.add_argument("--no-llm", action="store_true", help="Retrieve only and return original snippets")
    ap.add_argument("--show-context", action="store_true")
    ap.add_argument("--interactive", action="store_true", help="Interactive Q&A")
    ap.add_argument("--threshold", type=float, default=DEFAULT_CONFIDENCE_THRESHOLD,
                    help="Low-confidence threshold; below it, suggest web search")
    args = ap.parse_args()

    docs = load_chunks(args.chunks)
    bm25 = BM25(docs)
    use_llm = not args.no_llm

    if args.interactive:
        print(f"Knowledge base loaded with {len(docs)} chunks. Enter a question, or quit to exit.")
        while True:
            try:
                q = input("\nAsk> ").strip()
            except (EOFError, KeyboardInterrupt):
                break
            if not q:
                continue
            if q.lower() in {"quit", "exit", "q"}:
                break
            print(answer(q, bm25, args.top_k, use_llm, args.show_context,
                         args.threshold))
        return

    q = " ".join(args.question).strip()
    if not q:
        ap.error("Please provide a question, or use --interactive")
    print(answer(q, bm25, args.top_k, use_llm, args.show_context, args.threshold))


if __name__ == "__main__":
    main()
