#!/usr/bin/env python3
"""基于 kb_aiit 知识库的轻量 RAG 问答（纯标准库实现）。

检索：BM25 + 中文字符二元组 / 英文单词分词。
生成：可选调用 Anthropic 兼容 Messages API；未配置或 --no-llm 时返回抽取式答案。

用法：
  python3 rag.py "研究院的首席科学家有哪些？"
  python3 rag.py "高文院士获得过什么奖？" --show-context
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
DEFAULT_CHUNKS = ROOT / "data" / "chunks.jsonl"

ASCII_RE = re.compile(r"[a-z0-9]+")
CJK_RUN_RE = re.compile(r"[一-鿿]+")
DEFAULT_CONFIDENCE_THRESHOLD = 0.45


def tokenize(text):
    """英文数字按词切分；中文按连续汉字段内的相邻二元组切分。

    不跨标点/空格/数字边界拼接二元组，避免“得 奖”生成“得奖”这类噪声词。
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
    r"(请问|帮我|想了解|告诉我|介绍一下|介绍|一下|你好|您好|"
    r"有多少个|有多少项|有多少|有多少家|多少个|有几项|几个|几项|"
    r"有哪一些|有哪些|哪一些|哪些|什么样|什么时候|是什么时候|何时|"
    r"获得过|荣获过|得过|拿过|"
    r"什么是|是什么|什么|怎么样|怎么|如何|为什么|为何|是否|是不是|能否|"
    r"在哪里|在哪儿|在哪|哪里|哪儿|是谁|多少)"
)
TRAILING_PARTICLES_RE = re.compile(r"[的了吗呢呀啊吧]")


def clean_query(query):
    """去掉疑问词与语气助词，保留实体关键词（如“有多少专利” -> “专利”）。"""
    q = QUESTION_WORDS_RE.sub(" ", query or "")
    q = TRAILING_PARTICLES_RE.sub(" ", q)
    q = re.sub(r"[？?。！!，,、；;：:\s]+", " ", q).strip()
    return q


COUNT_RE = re.compile(r"(?:\d+(?:\.\d+)?|多|数十|数百|百余|几)\s*(?:余|多)?\s*(?:项|件|个|家|种|系列|篇|人)")


def _near_count(text, term, window=80):
    """term 附近是否出现“数字+量词”的数量表达。"""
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
        is_count_q = bool(re.search(r"多少|几[个项件家位]|数量|总数|共计|累计", query or ""))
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
                # 精选文档页优先于新闻资讯，避免同主题新闻淹没官方介绍
                if self.docs[i].get("source") == "doc":
                    s *= 1.35
                if is_count_q:
                    # 数量类问题：优先包含“数字+量词”且靠近关键词的分块
                    text = self.docs[i].get("text", "")
                    for term in key_terms:
                        if _near_count(text, term):
                            s *= 1.6
                            break
                scores.append((s, i))
        scores.sort(reverse=True)
        # 同一文档最多保留 2 个分块，保证结果多样性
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

        # 先放最相关的精选文档分块（官方介绍页优先于新闻）
        doc_hits = [(s, i) for s, i in scores if self.docs[i].get("source") == "doc"]
        for s, i in doc_hits[:1]:
            take(s, i)
        for s, i in scores:
            if len(picked) >= top_k:
                break
            take(s, i)
        return picked

    def retrieve(self, query, top_k=5):
        """检索并计算 0~1 的置信度。

        置信度由两部分组成：
        - coverage：查询关键词（按 IDF 加权）在最佳分块中的覆盖率；
        - score_ratio：最佳 BM25 得分相对理论满分的比值。
        """
        cleaned = clean_query(query)
        q_toks = set(tokenize(cleaned))
        hits = self.search(query, top_k=top_k)
        if not hits or not q_toks:
            return hits, 0.0, {"coverage": 0.0, "score_ratio": 0.0}
        idf_sum = sum(min(self.idf(t), 3.0) for t in q_toks) or 1.0
        # 仅看排名第一的分块，避免靠后的偶然命中抬高置信度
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
    """无 LLM 时的兜底：返回最相关片段（截断）与出处。"""
    if not hits:
        return "知识库中没有找到相关内容。"
    lines = ["（未启用大模型，以下为知识库检索到的原文片段）", ""]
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
        "你是浙江省北大信息技术高等研究院（北大信研院）官网知识库的问答助手。"
        "请严格依据提供的资料回答，用中文简洁作答，并在相关句末标注引用编号如 [1]、[2]。"
        "如果资料不足以回答，请明确说明“知识库中未找到相关信息”，不要编造。"
    )
    user = f"资料：\n{context}\n\n问题：{question}"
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
    """执行一次完整问答，返回结构化结果（供 CLI / HTTP 服务复用）。"""
    hits, confidence, conf_detail = bm25.retrieve(question, top_k=top_k)
    low_confidence = confidence < threshold
    context = build_context(hits)
    ans = None
    notice = None
    if use_llm:
        try:
            ans = call_anthropic(question, context)
            if ans is None:
                notice = "未配置 ANTHROPIC_API_KEY，已使用抽取式回答"
        except Exception as e:
            notice = f"LLM 调用失败，已降级为抽取式回答: {e}"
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
    conf_line = f"置信度：{result['confidence']:.3f}（阈值 {threshold:.2f}）"
    if result["low_confidence"]:
        conf_line += " [低置信度，建议联网搜索]"
    out.append(conf_line)
    if result.get("notice"):
        out.append(f"提示：{result['notice']}")
    out += ["", "参考来源："]
    for idx, s in enumerate(result["sources"], 1):
        src = s.get("url") or ""
        title = s.get("title") or ""
        date = (s.get("date") or "")[:10]
        out.append(f"[{idx}] {title} {date} {src}".strip())
    if show_context:
        out += ["", "检索上下文：", context]
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description="kb_aiit 轻量 RAG 问答")
    ap.add_argument("question", nargs="*", help="问题")
    ap.add_argument("--chunks", default=str(DEFAULT_CHUNKS), help="分块 JSONL 路径")
    ap.add_argument("-k", "--top-k", type=int, default=5)
    ap.add_argument("--no-llm", action="store_true", help="只做检索并返回原文片段")
    ap.add_argument("--show-context", action="store_true")
    ap.add_argument("--interactive", action="store_true", help="交互式问答")
    ap.add_argument("--threshold", type=float, default=DEFAULT_CONFIDENCE_THRESHOLD,
                    help="低置信度阈值，低于该值标记建议联网搜索")
    args = ap.parse_args()

    docs = load_chunks(args.chunks)
    bm25 = BM25(docs)
    use_llm = not args.no_llm

    if args.interactive:
        print(f"知识库已加载 {len(docs)} 个分块。输入问题，quit 退出。")
        while True:
            try:
                q = input("\n问> ").strip()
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
        ap.error("请提供问题，或使用 --interactive")
    print(answer(q, bm25, args.top_k, use_llm, args.show_context, args.threshold))


if __name__ == "__main__":
    main()
